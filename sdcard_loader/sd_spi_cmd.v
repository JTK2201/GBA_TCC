// =============================================================================
//  sd_spi_cmd.v
//  SD SPI command layer: frame one 6-byte command, then collect its response.
//
//  Sends {2'b01, cmd_idx}, the 32-bit argument MSB first, then the CRC byte.
//  CRC is not generated here: in SPI mode the card ignores it except for CMD0
//  and CMD8, whose values are the fixed constants 0x95 and 0x87, so the caller
//  supplies the byte.
//
//  After the command the card leaves MISO high for Ncr byte times before the
//  R1 response. This layer polls for the first byte with bit 7 clear, bounded
//  by POLL_MAX, then reads `resp_extra` further bytes for R3/R7 (4) or none for
//  R1 (0). `timeout` is raised instead of `done` when no response arrives.
//
//  This module does not own the PHY. It requests byte transfers and the
//  controller muxes them against its own raw transfers.
// =============================================================================

`timescale 1ns / 1ps

module sd_spi_cmd #(
    parameter [7:0] POLL_MAX = 8'd64      // byte times to wait for R1
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,
    input  wire [5:0]  cmd_idx,
    input  wire [31:0] cmd_arg,
    input  wire [7:0]  cmd_crc,
    input  wire [2:0]  resp_extra,        // trailing bytes after R1: 0 or 4

    output reg  [7:0]  r1,
    output reg  [31:0] resp32,            // trailing bytes, first received in [31:24]
    output reg         busy,
    output reg         done,              // 1-cycle pulse
    output reg         timeout,           // 1-cycle pulse, no R1 within POLL_MAX

    output reg         phy_start,
    output reg  [7:0]  phy_tx,
    input  wire [7:0]  phy_rx,
    input  wire        phy_done
);

localparam [2:0] S_IDLE  = 3'd0,
                 S_SEND  = 3'd1,
                 S_POLL  = 3'd2,
                 S_EXTRA = 3'd3;

reg [2:0]  state;
reg [2:0]  bytecnt;       // index into the 6-byte command frame
reg [7:0]  pollcnt;
reg [2:0]  extracnt;
reg [39:0] frame;         // remaining command bytes, next in [39:32]

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state     <= S_IDLE;
        busy      <= 1'b0;
        done      <= 1'b0;
        timeout   <= 1'b0;
        phy_start <= 1'b0;
        phy_tx    <= 8'hFF;
        r1        <= 8'hFF;
        resp32    <= 32'd0;
        bytecnt   <= 3'd0;
        pollcnt   <= 8'd0;
        extracnt  <= 3'd0;
        frame     <= 40'd0;
    end else begin
        done      <= 1'b0;
        timeout   <= 1'b0;
        phy_start <= 1'b0;

        case (state)
            S_IDLE: begin
                if (start) begin
                    busy      <= 1'b1;
                    // First byte goes out now; the rest are shifted from `frame`.
                    phy_tx    <= {2'b01, cmd_idx};
                    phy_start <= 1'b1;
                    frame     <= {cmd_arg, cmd_crc};
                    bytecnt   <= 3'd0;
                    resp32    <= 32'd0;
                    state     <= S_SEND;
                end
            end

            S_SEND: begin
                if (phy_done) begin
                    // bytecnt counts `frame` bytes already sent: 4 argument bytes,
                    // then the CRC byte. All 5 must go out before polling for R1.
                    // (Stopping at 4 dropped the CRC, so a real card saw CMD0 with
                    // CRC 0xFF, ignored it, and never entered SPI mode.)
                    if (bytecnt == 3'd5) begin
                        pollcnt   <= 8'd0;
                        phy_tx    <= 8'hFF;
                        phy_start <= 1'b1;
                        state     <= S_POLL;
                    end else begin
                        phy_tx    <= frame[39:32];
                        frame     <= {frame[31:0], 8'hFF};
                        bytecnt   <= bytecnt + 3'd1;
                        phy_start <= 1'b1;
                    end
                end
            end

            S_POLL: begin
                if (phy_done) begin
                    if (!phy_rx[7]) begin
                        r1 <= phy_rx;
                        if (resp_extra == 3'd0) begin
                            busy  <= 1'b0;
                            done  <= 1'b1;
                            state <= S_IDLE;
                        end else begin
                            extracnt  <= resp_extra;
                            phy_tx    <= 8'hFF;
                            phy_start <= 1'b1;
                            state     <= S_EXTRA;
                        end
                    end else if (pollcnt == POLL_MAX) begin
                        busy    <= 1'b0;
                        timeout <= 1'b1;
                        state   <= S_IDLE;
                    end else begin
                        pollcnt   <= pollcnt + 8'd1;
                        phy_tx    <= 8'hFF;
                        phy_start <= 1'b1;
                    end
                end
            end

            S_EXTRA: begin
                if (phy_done) begin
                    resp32 <= {resp32[23:0], phy_rx};
                    if (extracnt == 3'd1) begin
                        busy  <= 1'b0;
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        extracnt  <= extracnt - 3'd1;
                        phy_tx    <= 8'hFF;
                        phy_start <= 1'b1;
                    end
                end
            end

            default: state <= S_IDLE;
        endcase
    end
end

endmodule
