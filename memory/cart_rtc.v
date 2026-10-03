// =============================================================================
//  cart_rtc.v
//  Game Pak GPIO port (0x080000C4-0x080000C9) with a Seiko S-3511A real-time
//  clock behind it, as on Pokemon Ruby/Sapphire/Emerald carts.
//
//  GPIO registers (cart address, any ROM wait-state mirror):
//    C4  data       [3:0] pin levels: 0 = SCK, 1 = SIO, 2 = CS, 3 unused
//    C6  direction  [3:0] 1 = GBA drives the pin
//    C8  control    [0]   1 = registers readable; 0 = reads return ROM data
//  Stores to C4..C9 are captured here; the access itself still runs through
//  the normal Game Pak path (SDRAM handshake and WAITCNT timing unchanged).
//  Loads are overridden only while control[0] = 1 (`rd_hit`).
//
//  Pins seen by the RTC: a pin the GBA drives takes the data latch; an
//  undriven pin reads low. The latch keeps every written bit, so a game that
//  writes CS/SCK before setting the direction (pokeemerald SiiRtcGetStatus
//  after power-on) raises CS when the direction write lands.
//
//  S-3511A serial protocol (pokeemerald siirtc.c; mGBA gpio.c):
//    CS rising (SCK high) starts a transfer; CS low ends it.
//    Command byte, MSB first, sampled on SCK rising: 0110 ccc r.
//      c = 0 reset (status = 0, 2000-01-01 00:00:00), 1 status (1 byte),
//          2 date+time (7 bytes), 3 time (3 bytes); others take no data.
//    Data bytes LSB first. Writes are sampled on SCK rising; reads drive SIO
//    with the next bit on each SCK rising (valid while SCK is high).
//    Date+time bytes, BCD: year (00-99), month, day, weekday (0-6), hour,
//    minute, second. 24-hour mode (status bit 6): hour 00-23. 12-hour mode:
//    hour 00-11 with bit 6 = PM.
//    Status bits: 7 power-fail (always 0 here), 6 24-hour, 5 INTAE, 3 INTME,
//    1 INTFE (stored and read back; no interrupt is generated).
//
//  Power-on state: 24-hour mode, power-fail clear, INIT_* date. The FPGA has
//  no battery, so the clock restarts from INIT_* after every reset; the game
//  only needs it valid and advancing (Emerald keeps its own offset in the save).
//  The clock advances once per CLK_HZ cycles of `clock`.
// =============================================================================

module cart_rtc #(
    parameter integer CLK_HZ = 16776315,   // clock_cpu (PLL outclk_0)
    parameter [7:0] INIT_YEAR  = 8'h26,    // BCD, 20xx
    parameter [7:0] INIT_MONTH = 8'h01,
    parameter [7:0] INIT_DAY   = 8'h01,
    parameter [7:0] INIT_WDAY  = 8'h04,    // 0 = Sunday; 2026-01-01 is a Thursday
    parameter [7:0] INIT_HOUR  = 8'h12,
    parameter [7:0] INIT_MIN   = 8'h00,
    parameter [7:0] INIT_SEC   = 8'h00
)(
    input  wire        clock,              // CPU clock (bus cycles accepted here)
    input  wire        nrst,
    input  wire        enable,             // ROM has the RTC (loader "SIIRTC_V" tag)
    input  wire        cycle_done,         // current bus cycle accepted at this edge

    // Bus side (Game Pak region strobes from bus_controller)
    input  wire [27:0] addr,
    input  wire [1:0]  MAS,
    input  wire        sign_extend,
    input  wire [31:0] wr_data,
    input  wire        rd,
    input  wire        wr,
    input  wire [31:0] rom_data,           // the normal Game Pak read data
    output wire        rd_hit,             // this load reads GPIO registers
    output wire [31:0] rd_data
);

// ----------------------------------------------------------------- decode
// Halfword registers at cart halfword addresses 0x62 (C4), 0x63 (C6), 0x64 (C8).
wire [23:0] hw_addr = addr[24:1];
wire        word    = (MAS == 2'b10);
wire        in_c4   = word ? (addr[24:2] == 23'h31) : (hw_addr == 24'h62);
wire        in_c6   = word ? (addr[24:2] == 23'h31) : (hw_addr == 24'h63);
wire        in_c8   = word ? (addr[24:2] == 23'h32) : (hw_addr == 24'h64);
// Store data is unrotated from bit 0; a word store covers C4 and C6.
wire [15:0] wr_lo   = wr_data[15:0];
wire [15:0] wr_hi   = wr_data[31:16];
wire        byte_hi = (MAS == 2'b00) && addr[0];   // upper byte: no register bits
wire        wr_go   = enable && cycle_done && wr && !byte_hi;
wire        wr_c4   = wr_go && in_c4;
wire        wr_c6   = wr_go && in_c6;
wire        wr_c8   = wr_go && in_c8;
wire [3:0]  c4_val  = wr_lo[3:0];
wire [3:0]  c6_val  = word ? wr_hi[3:0] : wr_lo[3:0];

reg  [3:0]  data_latch, dir;
reg         readable;
reg  [2:0]  pins;            // {CS, SIO, SCK} as seen by the RTC
reg         sio_out;         // RTC -> SIO when the GBA does not drive it

wire [3:0]  latch_next = wr_c4 ? c4_val : data_latch;
wire [3:0]  dir_next   = wr_c6 ? c6_val : dir;
wire [2:0]  pins_next  = latch_next[2:0] & dir_next[2:0];
wire        pin_update = wr_c4 || wr_c6;
wire        cs_rise    = pin_update && !pins[2] && pins_next[2];
wire        sck_rise   = pin_update && pins[2] && pins_next[2] && !pins[0] && pins_next[0];
wire        cs_low     = pin_update && !pins_next[2];
wire        sio_in     = pins_next[1];

// ------------------------------------------------------------- RTC state
reg  [7:0]  year, month, day, wday, hour, minute, second;
reg  [6:0]  status;          // bits 6..0 (bit 7, power fail, reads 0)
reg  [31:0] div;

localparam [2:0] S_IDLE = 3'd0, S_CMD = 3'd1, S_WRITE = 3'd2, S_READ = 3'd3,
                 S_DONE = 3'd4;
reg  [2:0]  state;
reg  [2:0]  bitcnt;
reg  [7:0]  shreg;
reg  [2:0]  cmd;             // command number (ccc)
reg  [2:0]  idx;             // data byte index within the command
reg  [7:0]  snap [0:6];      // date+time captured at the read command
reg  [7:0]  wbuf [0:6];      // bytes of a date/time write, committed at the end

wire [7:0]  cmd_byte = {shreg[6:0], sio_in};
wire [7:0]  wr_byte  = {sio_in, shreg[7:1]};

function [2:0] cmd_len;      // data bytes of command c
    input [2:0] c;
    case (c)
        3'd1:    cmd_len = 3'd1;
        3'd2:    cmd_len = 3'd7;
        3'd3:    cmd_len = 3'd3;
        default: cmd_len = 3'd0;
    endcase
endfunction

// First snapshot byte of command c (the time command returns hour/min/sec).
wire [2:0]  base     = (cmd == 3'd3) ? 3'd4 : 3'd0;
wire [7:0]  status_b = {1'b0, status};
wire [7:0]  rd_byte  = (cmd == 3'd1) ? status_b : snap[base + idx];

// ------------------------------------------------------------ BCD helpers
function [7:0] bcd_inc;
    input [7:0] v;
    bcd_inc = (v[3:0] >= 4'd9) ? {v[7:4] + 4'd1, 4'd0} : v + 8'd1;
endfunction

function leap;               // BCD year 00-99, 2000-based
    input [7:0] y;
    leap = y[4] ? (y[3:0] == 4'd2 || y[3:0] == 4'd6)
                : (y[3:0] == 4'd0 || y[3:0] == 4'd4 || y[3:0] == 4'd8);
endfunction

function [7:0] month_days;
    input [7:0] m;
    input [7:0] y;
    case (m)
        8'h02:                      month_days = leap(y) ? 8'h29 : 8'h28;
        8'h04, 8'h06, 8'h09, 8'h11: month_days = 8'h30;
        default:                    month_days = 8'h31;
    endcase
endfunction

// 24-hour BCD hour -> the register as the current mode reports it.
// 12-hour mode: 00-11 with bit 6 = PM (0x12 -> 0x40, 0x23 -> 0x51).
function [7:0] hour_out;
    input [7:0] h;
    input       h24;
    if (h24 || h < 8'h12)
        hour_out = h;
    else if (h < 8'h20)
        hour_out = {4'h4, h[3:0] - 4'd2};
    else
        hour_out = (h[3:0] < 4'd2) ? {4'h4, h[3:0] + 4'd8} : {4'h5, h[3:0] - 4'd2};
endfunction

wire tick = (div == CLK_HZ - 1);
integer k;

always @(posedge clock or negedge nrst) begin
    if (!nrst) begin
        data_latch <= 4'd0;
        dir        <= 4'd0;
        readable   <= 1'b0;
        pins       <= 3'd0;
        sio_out    <= 1'b0;
        state      <= S_IDLE;
        bitcnt     <= 3'd0;
        shreg      <= 8'd0;
        cmd        <= 3'd0;
        idx        <= 3'd0;
        status     <= 7'h40;
        year       <= INIT_YEAR;
        month      <= INIT_MONTH;
        day        <= INIT_DAY;
        wday       <= INIT_WDAY;
        hour       <= INIT_HOUR;
        minute     <= INIT_MIN;
        second     <= INIT_SEC;
        div        <= 32'd0;
        for (k = 0; k < 7; k = k + 1) begin
            snap[k] <= 8'd0;
            wbuf[k] <= 8'd0;
        end
    end else begin
        // ---- GPIO registers
        if (wr_c4) data_latch <= c4_val;
        if (wr_c6) dir        <= c6_val;
        if (wr_c8) readable   <= wr_lo[0];
        if (pin_update) pins  <= pins_next;

        // ---- one-second clock (a date/time write below takes priority)
        div <= tick ? 32'd0 : div + 32'd1;
        if (tick) begin
            second <= bcd_inc(second);
            if (second >= 8'h59) begin
                second <= 8'h00;
                minute <= bcd_inc(minute);
                if (minute >= 8'h59) begin
                    minute <= 8'h00;
                    hour   <= bcd_inc(hour);
                    if (hour >= 8'h23) begin
                        hour <= 8'h00;
                        wday <= (wday >= 8'h06) ? 8'h00 : wday + 8'h01;
                        day  <= bcd_inc(day);
                        if (day >= month_days(month, year)) begin
                            day   <= 8'h01;
                            month <= bcd_inc(month);
                            if (month >= 8'h12) begin
                                month <= 8'h01;
                                year  <= (year >= 8'h99) ? 8'h00 : bcd_inc(year);
                            end
                        end
                    end
                end
            end
        end

        // ---- serial transfer
        if (cs_low) begin
            state  <= S_IDLE;
            bitcnt <= 3'd0;
        end else if (cs_rise) begin
            state  <= S_CMD;
            bitcnt <= 3'd0;
            shreg  <= 8'd0;
        end else if (sck_rise) begin
            bitcnt <= bitcnt + 3'd1;
            case (state)
            S_CMD: begin
                shreg <= cmd_byte;
                if (bitcnt == 3'd7) begin
                    cmd <= cmd_byte[3:1];
                    idx <= 3'd0;
                    if (cmd_byte[7:4] != 4'b0110 || cmd_len(cmd_byte[3:1]) == 3'd0) begin
                        state <= S_DONE;
                        if (cmd_byte[7:4] == 4'b0110 && cmd_byte[3:1] == 3'd0) begin
                            status <= 7'h00;            // reset
                            year   <= 8'h00;
                            month  <= 8'h01;
                            day    <= 8'h01;
                            wday   <= 8'h00;
                            hour   <= 8'h00;
                            minute <= 8'h00;
                            second <= 8'h00;
                            div    <= 32'd0;
                        end
                    end else begin
                        state <= cmd_byte[0] ? S_READ : S_WRITE;
                        snap[0] <= year;
                        snap[1] <= month;
                        snap[2] <= day;
                        snap[3] <= wday;
                        snap[4] <= hour_out(hour, status[6]);
                        snap[5] <= minute;
                        snap[6] <= second;
                    end
                end
            end
            S_WRITE: begin
                shreg <= wr_byte;
                if (bitcnt == 3'd7) begin
                    wbuf[base + idx] <= wr_byte;
                    idx <= idx + 3'd1;
                    if (idx == cmd_len(cmd) - 3'd1) begin
                        state <= S_DONE;
                        case (cmd)
                        3'd1: status <= wr_byte[6:0] & 7'h6A;
                        3'd2: begin
                            year   <= wbuf[0];
                            month  <= wbuf[1];
                            day    <= wbuf[2];
                            wday   <= wbuf[3];
                            hour   <= wbuf[4] & 8'h3F;
                            minute <= wbuf[5];
                            second <= wr_byte;
                            div    <= 32'd0;
                        end
                        3'd3: begin
                            hour   <= wbuf[4] & 8'h3F;
                            minute <= wbuf[5];
                            second <= wr_byte;
                            div    <= 32'd0;
                        end
                        default: ;
                        endcase
                    end
                end
            end
            S_READ: begin
                sio_out <= rd_byte[bitcnt];
                if (bitcnt == 3'd7) begin
                    idx <= idx + 3'd1;
                    if (idx == cmd_len(cmd) - 3'd1)
                        state <= S_DONE;
                end
            end
            default: ;
            endcase
        end
    end
end

// ---------------------------------------------------------------- read data
wire [3:0]  pin_read = (data_latch & dir) | ({1'b0, pins[2], sio_out, pins[0]} & ~dir);
wire [15:0] reg_c4   = {12'd0, pin_read};
wire [15:0] reg_c6   = {12'd0, dir};
wire [15:0] reg_c8   = {15'd0, readable};
wire [15:0] half     = (hw_addr == 24'h62) ? reg_c4 :
                       (hw_addr == 24'h63) ? reg_c6 : reg_c8;
wire [7:0]  byte_v   = addr[0] ? half[15:8] : half[7:0];

assign rd_hit  = enable && readable && rd && (in_c4 || in_c6 || in_c8);
assign rd_data = word ? (in_c4 ? {reg_c6, reg_c4} : {rom_data[31:16], reg_c8}) :
                 (MAS == 2'b01) ? {{16{sign_extend & half[15]}}, half} :
                                  {{24{sign_extend & byte_v[7]}}, byte_v};

endmodule
