// =============================================================================
//  pak_prefetch.v
//  Game Pak opcode prefetch for the SDRAM-backed Game Pak (WAITCNT bit 14).
//
//  Timing follows NanoBoyAdvance's prefetch unit (bus/timing.cc), one `clk`
//  (inverse CPU clock) edge per CPU cycle:
//    * An opcode fetch from ROM that misses stops the unit; when that access
//      completes the unit restarts at the next opcode (count 0) and fetches
//      opcodes back to back, each taking one sequential access time
//      (duty = 1+S for Thumb halfwords, 2*(1+S) for ARM words), until the
//      buffer holds 8 halfwords.
//    * Filling continues on every cycle, including buffer hits, internal
//      cycles, and accesses to other regions. A ROM data access, a DMA ROM
//      access, or an opcode miss stops it.
//    * A fetch of the buffer head is served in one cycle (no wait states); a
//      fetch of the opcode being fetched waits for the rest of that fetch.
//  NanoBoyAdvance's one-cycle stop penalty is not modelled.
//
//  Data comes from SDRAM through the shared host port: a read-ahead engine
//  reads the halfwords of the 8-halfword window starting at the head, one
//  beat at a time, whenever the port has no foreground request (`port_free`)
//  and `fill_allow` is set. A fill beat that has started is never abandoned;
//  the parent stalls a foreground SDRAM request until it completes. A served
//  access whose data has not arrived yet waits for it, so timing can only err
//  on the slow side. Fill data from a stream that was stopped is discarded.
//
//  `serve` marks the current Game Pak access as handled here: the parent must
//  not send it to SDRAM and takes `ready`/`rdata` from this module. The
//  decision is latched per bus beat (`request_toggle` distinguishes repeats).
// =============================================================================

`timescale 1ns / 1ps

module pak_prefetch (
    input  wire        clk,
    input  wire        nrst,
    input  wire [15:0] waitcnt,

    input  wire [27:0] addr,
    input  wire        rden,          // Game Pak ROM read (selected master)
    input  wire        wren,          // Game Pak ROM write
    input  wire [1:0]  size,          // 01 = halfword, 10 = word
    input  wire        opcode_fetch,  // CPU opcode fetch (not DMA)
    input  wire        request_toggle,
    input  wire        serve_allow,   // address may be served (not open bus)
    input  wire        bus_done,      // the CPU access completes at this edge

    output wire        serve,
    output wire        ready,
    output wire [31:0] rdata,

    input  wire        fill_allow,    // data fills permitted (not EWRAM code)
    input  wire        port_free,     // no foreground SDRAM request
    output reg         fill_own,      // the SDRAM port presents a fill beat
    output wire [27:0] fill_addr,
    output wire        fill_word,
    input  wire        fill_done,     // that beat completes at this edge
    input  wire [31:0] fill_data
);

localparam [3:0] CAPACITY = 4'd8;     // halfwords

// -------------------------------------------------------------- beat detect
wire        access  = rden || wren;
wire [33:0] request = {request_toggle, addr, size, opcode_fetch, rden, wren};
reg  [33:0] request_q = 34'd0;
wire        new_beat = access && (request != request_q);
always @(posedge clk or negedge nrst)
    if (!nrst) request_q <= 34'd0;
    else       request_q <= request;

// ------------------------------------------------------------ unit state
reg        pf_active = 1'b0;
reg        pf_word = 1'b0;            // ARM stream: 32-bit opcodes
reg [2:0]  pf_region = 3'b100;
reg [23:0] pf_head = 24'd0;           // halfword address of the next opcode
reg [23:0] pf_fetch = 24'd0;          // opcode being fetched / next to fetch
reg [3:0]  pf_count = 4'd0;           // buffered halfwords
reg [4:0]  pf_countdown = 5'd0;       // cycles left in the current fetch; 0 = none

wire [23:0] haddr = addr[24:1];
wire [3:0]  unit  = pf_word ? 4'd2 : 4'd1;

function [4:0] duty_of;
    input [2:0]  region;
    input        word;
    input [15:0] w;
    reg   [4:0]  s;
    begin
        case (region)
            3'b101:  s = w[7]  ? 5'd1 : 5'd4;
            3'b110:  s = w[10] ? 5'd1 : 5'd8;
            default: s = w[4]  ? 5'd1 : 5'd2;
        endcase
        duty_of = word ? {s[3:0], 1'b0} + 5'd2 : s + 5'd1;
    end
endfunction
wire [4:0] duty = duty_of(pf_region, pf_word, waitcnt);

// ------------------------------------------------------------ data buffer
reg [15:0] buf_data [0:7];
reg [7:0]  buf_valid = 8'd0;
reg [23:0] fill_ptr = 24'd0;          // next halfword the engine requests
reg [23:0] fill_addr_r = 24'd0;
reg        fill_stale = 1'b0;

wire [2:0]  slot0 = haddr[2:0];
wire [2:0]  slot1 = haddr[2:0] + 3'd1;
wire        byp0  = fill_own && fill_done && !fill_stale &&
                    (fill_addr_r == haddr);
wire        byp1  = fill_own && fill_done && !fill_stale &&
                    (pf_word ? (fill_addr_r == haddr) : (fill_addr_r == haddr + 24'd1));
// The bypass only lets `ready` count a fill completing at this edge; that
// edge also writes the fill into buf_data, and the CPU samples `rdata` on the
// following CPU edge, so the data is always read from the buffer (no
// combinational path from the SDRAM completion to the data bus).
wire [15:0] half0 = buf_data[slot0];
wire [15:0] half1 = buf_data[slot1];
wire        have0 = buf_valid[slot0] || byp0;
wire        have1 = buf_valid[slot1] || byp1;
wire        data_ok = have0 && (!pf_word || have1);

// ------------------------------------------------------ serve decision
wire stream_match = opcode_fetch && rden && pf_active && waitcnt[14] &&
                    serve_allow && (addr[27:25] == pf_region) &&
                    ((size == 2'b10) == pf_word);
wire head_hit  = stream_match && (haddr == pf_head) && (pf_count >= unit);
wire in_flight = stream_match && (haddr == pf_fetch) && (pf_count == 4'd0) &&
                 (pf_countdown != 5'd0);

reg  serve_r = 1'b0;
reg  consumed_r = 1'b0;
wire serve_c = head_hit || in_flight;
assign serve = access && (new_beat ? serve_c : serve_r);

wire completing = pf_active && (pf_countdown == 5'd1);
// The requested opcode is (or becomes, at this edge) the counted head.
wire model_ok = (haddr == pf_head) &&
                ((pf_count >= unit) || (completing && pf_count == 4'd0 &&
                                        pf_fetch == pf_head));
// consumed_r belongs to the previous beat until the new beat's first edge.
wire consumed = consumed_r && !new_beat;
assign ready = !serve || consumed || (model_ok && data_ok);
assign rdata = pf_word ? {half1, half0} : {16'd0, half0};

wire consume = serve && !consumed && model_ok && data_ok && bus_done;

// ------------------------------------------------------- stop / restart
wire rom_other = new_beat && !serve_c;          // miss, data or DMA access
reg        miss_pending = 1'b0;
reg [23:0] miss_next = 24'd0;
reg [2:0]  miss_region = 3'b100;
reg        miss_word = 1'b0;
wire       restart = miss_pending && !new_beat && bus_done;

wire [3:0] count_after = pf_count + (completing ? unit : 4'd0)
                                  - (consume ? unit : 4'd0);
wire [23:0] fetch_after = completing ? pf_fetch + {20'd0, unit} : pf_fetch;
wire        room_after = (count_after + unit) <= CAPACITY;

// Engine window: request halfwords in [head_after, head_after + 8). Both
// comparisons use registers only and `consume` (late: it follows the SDRAM
// completion through `ready`) enters at the final OR, keeping the adders off
// that half-SDRAM-cycle path. A consume implies its halfwords were requested
// (fill_ptr >= pf_head + unit), so room_consumed equals the head_after form.
wire [23:0] head_after = consume ? pf_head + {20'd0, unit} : pf_head;
wire [23:0] window_used = fill_ptr - pf_head;
wire        room_now = (window_used + {20'd0, unit}) <= {20'd0, CAPACITY};
wire        room_consumed = window_used <= {20'd0, CAPACITY};
wire        window_room = room_now || (consume && room_consumed);

integer i;
always @(posedge clk or negedge nrst) begin
    if (!nrst) begin
        pf_active    <= 1'b0;
        pf_count     <= 4'd0;
        pf_countdown <= 5'd0;
        serve_r      <= 1'b0;
        consumed_r   <= 1'b0;
        miss_pending <= 1'b0;
        buf_valid    <= 8'd0;
        fill_own     <= 1'b0;
        fill_stale   <= 1'b0;
    end else begin
        // ---- per-beat latch
        if (new_beat) begin
            serve_r    <= serve_c;
            consumed_r <= 1'b0;
        end
        if (consume)
            consumed_r <= 1'b1;

        // ---- miss tracking: restart after the missed opcode completes
        if (new_beat)
            miss_pending <= opcode_fetch && rden && !serve_c && waitcnt[14];
        else if (restart)
            miss_pending <= 1'b0;
        if (new_beat) begin
            miss_next   <= haddr + ((size == 2'b10) ? 24'd2 : 24'd1);
            miss_region <= addr[27:25];
            miss_word   <= (size == 2'b10);
        end

        // ---- unit timing
        if (!waitcnt[14] || rom_other) begin
            pf_active    <= 1'b0;
            pf_count     <= 4'd0;
            pf_countdown <= 5'd0;
            buf_valid    <= 8'd0;
        end else if (restart) begin
            pf_active    <= 1'b1;
            pf_word      <= miss_word;
            pf_region    <= miss_region;
            pf_head      <= miss_next;
            pf_fetch     <= miss_next;
            pf_count     <= 4'd0;
            pf_countdown <= duty_of(miss_region, miss_word, waitcnt);
            buf_valid    <= 8'd0;
        end else if (pf_active) begin
            pf_count <= count_after;
            pf_fetch <= fetch_after;
            pf_head  <= head_after;
            if (pf_countdown > 5'd1)
                pf_countdown <= pf_countdown - 5'd1;
            else
                pf_countdown <= room_after ? duty : 5'd0;
        end

        // ---- read-ahead engine
        if (fill_own && fill_done) begin
            if (!fill_stale && pf_active && !rom_other && !restart) begin
                buf_data[fill_addr_r[2:0]] <= fill_data[15:0];
                buf_valid[fill_addr_r[2:0]] <= 1'b1;
                if (pf_word) begin
                    buf_data[fill_addr_r[2:0] + 3'd1] <= fill_data[31:16];
                    buf_valid[fill_addr_r[2:0] + 3'd1] <= 1'b1;
                end
            end
            fill_stale <= 1'b0;
        end else if (fill_own && (rom_other || restart || !waitcnt[14])) begin
            fill_stale <= 1'b1;
        end

        // Consumed slots are freed after any fill write above, so a fill whose
        // halfword is consumed through the bypass on its completing edge does
        // not leave a stale valid slot behind.
        if (consume && pf_active && !rom_other && !restart) begin
            buf_valid[slot0] <= 1'b0;
            if (pf_word) buf_valid[slot1] <= 1'b0;
        end

        if (restart)
            fill_ptr <= miss_next;

        // A beat that has started stays on the port until it completes; the
        // next one may follow on the completing edge.
        // With a 2-cycle duty (Thumb, S=1) the restart edge issues the first
        // beat itself: the missed opcode's foreground beat completes there (no
        // fill can be on the port while a foreground request waits), and a
        // beat takes two CPU cycles, as long as that countdown, so waiting one
        // more edge made the next opcode one cycle late after every miss.
        // Longer duties have that cycle of slack; there the port stays free
        // for a data access right after the miss (mGBA Timing ROM loads).
        if (!fill_own || fill_done) begin
            if (restart && waitcnt[14] && fill_allow &&
                duty_of(miss_region, miss_word, waitcnt) == 5'd2) begin
                fill_own    <= 1'b1;
                fill_addr_r <= miss_next;
                fill_ptr    <= miss_next + (miss_word ? 24'd2 : 24'd1);
            end else if (pf_active && !rom_other && !restart && waitcnt[14] &&
                fill_allow && port_free && window_room &&
                !(fill_own && fill_stale)) begin
                fill_own    <= 1'b1;
                fill_addr_r <= fill_ptr;
                fill_ptr    <= fill_ptr + {20'd0, unit};
            end else begin
                fill_own <= 1'b0;
            end
        end
    end
end

assign fill_addr = {pf_region, fill_addr_r, 1'b0};
assign fill_word = pf_word;

endmodule
