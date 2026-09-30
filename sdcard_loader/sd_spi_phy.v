// =============================================================================
//  sd_spi_phy.v
//  SPI mode 0 byte transceiver for the microSD ROM loader.
//
//  One byte per `start` pulse, MSB first. CPOL=0 / CPHA=0: MOSI changes on the
//  falling SCLK edge, MISO is sampled on the rising edge. `done` pulses for one
//  `clk` cycle as the final falling edge is produced, with `rx_byte` valid.
//
//  `fast` selects the SCLK rate. SCLK half-period is (DIV+1) `clk` cycles, so
//  the full period is 2*(DIV+1). With clk = 17 MHz the defaults give
//  ~386 kHz for initialization (spec limit 400 kHz) and 8.5 MHz for data.
//
//  This module never touches CS. The controller owns it, so the >=74 dummy
//  clocks required before CMD0 are produced simply by transferring bytes while
//  CS is held high. SCLK is deliberately not gated by CS anywhere.
//
//  See code/sdcard_loader/README.md.
// =============================================================================

`timescale 1ns / 1ps

module sd_spi_phy #(
    parameter [15:0] DIV_INIT = 16'd21,   // half-period-1: 17 MHz / 44 = 386 kHz
    parameter [15:0] DIV_FAST = 16'd0     // half-period-1: 17 MHz /  2 = 8.5 MHz
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        fast,              // 0 = init rate, 1 = data rate
    input  wire        start,             // pulse: begin one byte transfer
    input  wire [7:0]  tx_byte,
    output reg  [7:0]  rx_byte,
    output reg         busy,
    output reg         done,              // 1-cycle pulse, rx_byte valid

    output reg         sclk,
    output reg         mosi,
    input  wire        miso
);

// MISO is sampled directly, with no synchroniser stage. It is NOT an
// asynchronous domain crossing: the card drives MISO in response to the SCLK
// this module generates from `clk`, so it is a source-synchronous return path.
// Adding flops here would delay the sampled data by whole `clk` cycles, and at
// DIV_FAST = 0 (SCLK = clk/2) two stages are exactly one bit time -- every byte
// comes back as {1'b1, tx[7:1]}. The loopback testbench catches precisely that.
//
// The real constraint is round-trip delay: clk -> SCLK pad -> card -> MISO pad
// -> this flop must fit inside one SCLK half-period. That is an input-delay
// question for gba_rev0.sdc, and it is why SCLK is capped well below 25 MHz.
wire miso_s = miso;

wire [15:0] div = fast ? DIV_FAST : DIV_INIT;

reg [15:0] divcnt;
reg [3:0]  bitcnt;      // bits remaining, 8..1
reg        phase;       // 0 = SCLK low half, 1 = SCLK high half
reg [7:0]  shr_tx, shr_rx;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        busy    <= 1'b0;
        done    <= 1'b0;
        sclk    <= 1'b0;
        mosi    <= 1'b1;
        rx_byte <= 8'hFF;
        divcnt  <= 16'd0;
        bitcnt  <= 4'd0;
        phase   <= 1'b0;
        shr_tx  <= 8'hFF;
        shr_rx  <= 8'h00;
    end else begin
        done <= 1'b0;

        if (!busy) begin
            sclk <= 1'b0;
            if (start) begin
                busy   <= 1'b1;
                shr_tx <= tx_byte;
                mosi   <= tx_byte[7];   // first bit is stable before the first rise
                shr_rx <= 8'h00;
                bitcnt <= 4'd8;
                phase  <= 1'b0;
                divcnt <= 16'd0;
            end
        end else if (divcnt != div) begin
            divcnt <= divcnt + 16'd1;
        end else begin
            divcnt <= 16'd0;
            if (phase == 1'b0) begin
                // End of the low half: rising edge, sample MISO.
                sclk   <= 1'b1;
                shr_rx <= {shr_rx[6:0], miso_s};
                phase  <= 1'b1;
            end else begin
                // End of the high half: falling edge, present the next bit.
                sclk   <= 1'b0;
                phase  <= 1'b0;
                bitcnt <= bitcnt - 4'd1;
                if (bitcnt == 4'd1) begin
                    // All 8 bits were captured on the preceding rising edges.
                    busy    <= 1'b0;
                    done    <= 1'b1;
                    rx_byte <= shr_rx;
                    mosi    <= 1'b1;    // idle high
                end else begin
                    shr_tx <= {shr_tx[6:0], 1'b1};
                    mosi   <= shr_tx[6];
                end
            end
        end
    end
end

endmodule
