// =============================================================================
//  save_writer.v
//  Commits Cart RAM (in SDRAM) back to the card's save region. clk = clock_n.
//
//  When: QUIET_CYCLES after the last save_change toggle, or a commit_req edge.
//  What: raw .sav (SRAM byte pairs; flash bytes via tag == gen ? data : 0xFF)
//  with CMD25 into the slot NOT holding the newest save, then its header
//  (seq+1, data sum) with CMD24: header last = power-cut safe. A change seen
//  during the data phase marks the snapshot torn: no header, retry later.
//  SDRAM: one halfword at a time in idle slots (mem_want blocks new prefetch
//  fills one edge ahead; mem_own until mem_busy falls; never withdrawn).
//  Starved after STARVE edges: one forced idle edge (mem_claim, only when
//  force_ok) so the just-completed access is sampled before a new beat start
//  re-latches the wrapper's size/lane/sign, then the writer's beat.
//  Errors stop further commits until reset; the game is unaffected.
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
    input  wire        start_slot,      // from rom_loader, loaded until one edge past enable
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
// enable one edge late: rom_loader publishes start_slot/start_seq on the same
// edge as loader_done, so they are loaded while en_q is low (one edge past
// enable) and no commit can start before that.
reg         en_q;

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
wire trigger = en_q && !error && state == W_IDLE && mstate == 2'd0 &&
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
        en_q      <= 1'b0;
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

        en_q <= enable;
        if (!en_q) begin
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
