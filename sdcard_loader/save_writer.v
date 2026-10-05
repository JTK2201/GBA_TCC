// =============================================================================
//  save_writer.v
//  Commits the emulated cartridge save (Cart RAM in SDRAM) to the microSD
//  save region that rom_loader restored it from. Card layout and header
//  format are described in rom_loader.v.
//
//  When: `save_change` (a toggle from cart_flash) marks the save dirty; a
//  commit starts once no change has been seen for QUIET_CYCLES, or on a rising
//  edge of `commit_req` (a board switch; commits even when clean).
//
//  What: the raw .sav image -- SRAM as byte pairs from each halfword, flash as
//  one byte per {tag, data} halfword, translated through cart_flash's
//  generation counter (tag == gen ? data : 0xFF) -- is written with CMD25 into
//  the data sectors of the slot not holding the newest save; then that slot's
//  header (with seq + 1 and the data sum) with CMD24. Header last means a cut
//  mid-write leaves the previous save as the newest valid one.
//
//  Consistency: the game keeps running during a dump. A save change seen
//  while the data is being read marks the snapshot torn; its header is not
//  written, the save stays dirty, and the next quiet period retries.
//
//  SDRAM access: one halfword read at a time through the shared host port, in
//  idle slots only. `mem_want` is raised one edge before a read may start and
//  blocks new prefetch fills; the read starts on an edge with no foreground
//  request and no fill on the port (`port_free`), owns the port (`mem_own`)
//  until `mem_busy` falls, and a foreground request arriving meanwhile waits
//  on the parent's busy_fg, as for a prefetch fill. A started beat is never
//  withdrawn.
//
//  Starvation: code looping in Game Pak ROM without prefetch keeps a
//  foreground request on the port every cycle. After STARVE edges the writer
//  takes the port by force, in two steps. `mem_claim` (one edge, on an edge
//  where `force_ok`: no beat in flight, no DMA, no fill) holds the port idle,
//  so the access that completed at that edge is sampled by the CPU before
//  any new beat can start (the wrapper re-latches size/lane/sign at a beat
//  start, which would reformat that read's data); a new foreground request
//  waits on busy_fg. The next edge starts the writer's beat. A foreground
//  access that had not been accepted yet simply runs again afterwards.
//
//  Errors: any card error (or a write the loader's guard refuses) sets
//  `error` and stops further commits until reset; the game is unaffected.
//
//  Clock: `clk` = clock_n, like rom_loader and the SDRAM host port.
// =============================================================================

`timescale 1ns / 1ps

module save_writer #(
    parameter [27:0] CART_BASE    = 28'hE000000,
    parameter [31:0] SLOT_STRIDE  = 32'd257,
    parameter [31:0] QUIET_CYCLES = 32'd17_000_000,    // ~1 s at 17 MHz
    parameter [7:0]  STARVE       = 8'd64              // edges before a forced take
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        enable,          // loader_done && save_en
    input  wire        save_flash1m,
    input  wire        save_flash512,   // neither: 32 KiB SRAM
    input  wire [31:0] save_lba,
    input  wire        start_slot,      // from rom_loader, loaded while !enable
    input  wire [31:0] start_seq,
    input  wire [31:0] rom_sum,
    input  wire        save_change,     // toggle (cart_flash, CPU clock)
    input  wire        commit_req,      // manual commit, asynchronous level

    // Card write port (rom_loader sw_*)
    output reg         sw_start,
    output reg  [31:0] sw_lba,
    output reg  [8:0]  sw_blocks,
    input  wire        sw_done,
    input  wire        sw_error,
    input  wire        sw_in_ready,
    output wire        sw_in_valid,
    output wire [7:0]  sw_in_byte,

    // SDRAM host port share
    output reg         mem_want,
    input  wire        port_free,
    input  wire        force_ok,        // port idle or its beat completing; no DMA, no fill
    output reg         mem_claim,       // hold the port idle for one edge (forced take)
    output reg         mem_own,
    output wire [27:0] mem_addr,
    input  wire        mem_busy,
    input  wire [15:0] mem_data,

    // cart_flash generation counters
    output wire [4:0]  gen_sel,
    input  wire [7:0]  gen_in,

    output reg         dirty,
    output wire        writing,
    output reg         error,
    output reg  [15:0] commits
);

localparam [2:0] W_IDLE = 3'd0, W_DGO = 3'd1, W_DATA = 3'd2,
                 W_HGO  = 3'd3, W_HDR = 3'd4;

wire        flash    = save_flash1m || save_flash512;
wire [31:0] sv_type  = save_flash1m ? 32'd3 : save_flash512 ? 32'd2 : 32'd1;
wire [31:0] sv_size  = save_flash1m ? 32'h20000 : save_flash512 ? 32'h10000 : 32'h8000;
// Halfwords read from Cart RAM: one per byte for flash, one per pair for SRAM.
wire [17:0] total_hw = flash ? sv_size[17:0] : sv_size[18:1];

reg  [2:0]  state;
reg         slot;
reg  [31:0] seq;
reg         torn;
reg  [31:0] quiet;
reg  [2:0]  chg_sync;
reg  [2:0]  req_sync;
reg         manual;

// Byte FIFO between SDRAM reads and the card.
reg  [7:0]  fifo [0:3];
reg  [1:0]  wp, rp;
reg  [2:0]  count;
reg  [17:0] rd_hw;          // next halfword index to read
reg  [16:0] beat_idx;       // halfword index of the read on the port
reg  [1:0]  mstate;         // 0 idle, 1 want (wait for a free port), 2 beat, 3 claim
reg  [7:0]  starve;

reg  [31:0] sum;
reg  [7:0]  sum_lo;
reg         sum_have;
reg  [8:0]  hdr_idx;

wire chg     = chg_sync[2] ^ chg_sync[1];
wire trigger = enable && !error && state == W_IDLE && mstate == 2'd0 &&
               ((dirty && quiet == QUIET_CYCLES) || manual);

assign writing  = (state != W_IDLE);
assign mem_addr = CART_BASE + {10'd0, beat_idx, 1'b0};
assign gen_sel  = beat_idx[16:12];

wire [191:0] hdr = {rom_sum, sum, seq, sv_size, sv_type, 32'h56534247};  // "GBSV"
wire [7:0]   hdr_byte = (hdr_idx < 9'd24) ? hdr[{hdr_idx[4:0], 3'b000} +: 8] : 8'h00;

assign sw_in_valid = (state == W_HDR) || (state == W_DATA && count != 3'd0);
assign sw_in_byte  = (state == W_HDR) ? hdr_byte : fifo[rp];

wire consume   = sw_in_ready && sw_in_valid && state == W_DATA;
wire beat_done = mstate == 2'd2 && !mem_busy;
wire [7:0] tbyte = (mem_data[15:8] == gen_in) ? mem_data[7:0] : 8'hFF;
wire [2:0] count_next = count - {2'd0, consume} +
                        (beat_done ? (flash ? 3'd1 : 3'd2) : 3'd0);

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state     <= W_IDLE;
        slot      <= 1'b0;
        seq       <= 32'd1;
        torn      <= 1'b0;
        dirty     <= 1'b0;
        quiet     <= 32'd0;
        chg_sync  <= 3'd0;
        req_sync  <= 3'd0;
        manual    <= 1'b0;
        error     <= 1'b0;
        commits   <= 16'd0;
        sw_start  <= 1'b0;
        sw_lba    <= 32'd0;
        sw_blocks <= 9'd0;
        wp        <= 2'd0;
        rp        <= 2'd0;
        count     <= 3'd0;
        rd_hw     <= 18'd0;
        beat_idx  <= 17'd0;
        mstate    <= 2'd0;
        mem_want  <= 1'b0;
        mem_claim <= 1'b0;
        starve    <= 8'd0;
        mem_own   <= 1'b0;
        sum       <= 32'd0;
        sum_lo    <= 8'd0;
        sum_have  <= 1'b0;
        hdr_idx   <= 9'd0;
    end else begin
        sw_start <= 1'b0;
        chg_sync <= {chg_sync[1:0], save_change};
        req_sync <= {req_sync[1:0], commit_req};
        if (req_sync[2:1] == 2'b01) manual <= 1'b1;

        if (!enable) begin
            slot <= start_slot;
            seq  <= start_seq;
        end
        if (dirty && quiet != QUIET_CYCLES) quiet <= quiet + 32'd1;

        // -------------------------------------------------- commit sequence
        case (state)
        W_IDLE: if (trigger) begin
            dirty    <= 1'b0;
            manual   <= 1'b0;
            torn     <= 1'b0;
            wp       <= 2'd0;
            rp       <= 2'd0;
            rd_hw    <= 18'd0;
            sum      <= 32'd0;
            sum_have <= 1'b0;
            state    <= W_DGO;
        end

        W_DGO: begin
            sw_start  <= 1'b1;
            sw_lba    <= save_lba + (slot ? SLOT_STRIDE : 32'd0) + 32'd1;
            sw_blocks <= sv_size[17:9];
            state     <= W_DATA;
        end

        W_DATA: begin
            if (consume) begin
                rp       <= rp + 2'd1;
                sum_have <= !sum_have;
                if (!sum_have) sum_lo <= fifo[rp];
                else           sum    <= sum + {16'd0, fifo[rp], sum_lo};
            end
            if (sw_done) begin
                if (torn) state <= W_IDLE;          // retry after the next quiet period
                else      state <= W_HGO;
            end
        end

        W_HGO: begin
            sw_start  <= 1'b1;
            sw_lba    <= save_lba + (slot ? SLOT_STRIDE : 32'd0);
            sw_blocks <= 9'd1;
            hdr_idx   <= 9'd0;
            state     <= W_HDR;
        end

        W_HDR: begin
            if (sw_in_ready) hdr_idx <= hdr_idx + 9'd1;
            if (sw_done) begin
                slot    <= !slot;
                seq     <= seq + 32'd1;
                commits <= commits + 16'd1;
                state   <= W_IDLE;
            end
        end

        default: state <= W_IDLE;
        endcase

        // A card error ends the commit (a refused start leaves the loader's
        // port idle, so it must never be waited on).
        if (sw_error && state != W_IDLE) begin
            error <= 1'b1;
            state <= W_IDLE;
        end

        // ---------------------------------------------- SDRAM halfword reads
        count <= trigger ? 3'd0 : count_next;
        case (mstate)
        2'd0: if (state == W_DATA && rd_hw != total_hw && count <= 3'd2) begin
            mem_want <= 1'b1;
            beat_idx <= rd_hw[16:0];
            rd_hw    <= rd_hw + 18'd1;
            starve   <= 8'd0;
            mstate   <= 2'd1;
        end
        // mem_want has been visible for an edge, so no new fill started here.
        2'd1: if (port_free) begin
            mem_own <= 1'b1;
            mstate  <= 2'd2;
        end else if (starve != STARVE) begin
            starve <= starve + 8'd1;
        end else if (force_ok) begin
            mem_claim <= 1'b1;
            mstate    <= 2'd3;
        end
        2'd3: begin
            mem_claim <= 1'b0;
            mem_own   <= 1'b1;
            mstate    <= 2'd2;
        end
        // Sampled from the edge after the start, like a prefetch fill.
        2'd2: if (!mem_busy) begin
            mem_own  <= 1'b0;
            mem_want <= 1'b0;
            mstate   <= 2'd0;
            if (flash) begin
                fifo[wp] <= tbyte;
                wp       <= wp + 2'd1;
            end else begin
                fifo[wp]        <= mem_data[7:0];
                fifo[wp + 2'd1] <= mem_data[15:8];
                wp              <= wp + 2'd2;
            end
        end
        endcase

        // A change after the trigger edge: dirty again, and a snapshot in
        // progress is torn. Last, so it wins over the trigger's clear.
        if (chg) begin
            dirty <= 1'b1;
            quiet <= 32'd0;
            if (trigger || state == W_DGO || state == W_DATA) torn <= 1'b1;
        end
    end
end

endmodule
