// =============================================================================
//  audio_codec.v
//  WM8731 driver for the DE1-SoC line out (WM8731 datasheet PD Rev 4.8).
//
//  Clocking: the board top forwards clock_cpu (16.776 MHz) to AUD_XCK as the
//  codec MCLK. The codec runs in Normal mode, 384fs (BOSR=1, SR=1000, the
//  44.1 kHz row for a 16.9344 MHz MCLK), so fs = 16.776 MHz / 384 = 43.69 kHz.
//  This module runs on the same clock and is the I2S master: BCLK = MCLK/6
//  (64 BCLK per frame), LRCK = BCLK/64. Every output is registered from one
//  counter, so BCLK, LRCK and DACDAT change together; DACDAT changes with the
//  BCLK falling edge and is stable for 3 MCLK (179 ns) around the rising edge
//  (tDST/tDHT 10 ns).
//
//  I2S: LRCK low = left. The MSB is on the 2nd BCLK rising edge after an LRCK
//  edge (slot 1); slots 1-16 carry the 16-bit sample, the rest are 0. The
//  stereo sample is latched once per frame, before the left word starts.
//
//  Configuration: after reset an I2C (2-wire, write-only) master sends the
//  CONFIG words below to address 0x34 (CSB=0), at ~100 kHz. It never waits on
//  ACK: a missing ACK only sets the sticky `nack` flag (shown on an LED).
//  The headphone volume (R2, both channels, zero-cross) comes from
//  `hp_volume`; after configuration any change re-sends only that word.
//  The order follows the datasheet's pop-free power-up sequence: everything
//  but OUTPD powered first, then the other registers, ACTIVE, and OUTPD last.
// =============================================================================

`timescale 1ns / 1ps

module audio_codec #(
    parameter integer I2C_QUARTER = 42,        // clk cycles per 1/4 SCL period (~100 kHz)
    parameter integer START_DELAY = 65535      // clk cycles after reset before configuring (< 65536)
)(
    input  wire        clk,
    input  wire        reset_n,

    input  wire [15:0] sample_l,               // signed PCM, any clk edge
    input  wire [15:0] sample_r,
    input  wire [6:0]  hp_volume,              // R2/R3 HPVOL: 0x79 = 0 dB, 1 dB steps, <= 0x2F mute

    output reg         aud_bclk = 1'b0,
    output reg         aud_lrck = 1'b0,
    output reg         aud_dacdat = 1'b0,

    output reg         i2c_scl = 1'b1,
    output reg         i2c_sda_out = 1'b1,     // 0 drives SDA low, 1 releases it
    input  wire        i2c_sda_in,

    output reg         config_done = 1'b0,
    output reg         nack = 1'b0
);

    // -------------------------------------------------------------------------
    //  I2S master
    // -------------------------------------------------------------------------
    reg [2:0]  phase = 3'd0;       // 0-5: MCLK cycles within one BCLK
    reg [5:0]  slot = 6'd0;        // 0-31 left, 32-63 right
    reg [15:0] word_l = 16'd0;
    reg [15:0] word_r = 16'd0;

    wire [4:0]  bit_slot = slot[4:0];
    wire [4:0]  slot_m1 = bit_slot - 5'd1;            // slot 1 -> bit 15
    wire [15:0] word = slot[5] ? word_r : word_l;
    wire        data_bit = (bit_slot >= 5'd1) && (bit_slot <= 5'd16) &&
                           word[~slot_m1[3:0]];

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            phase      <= 3'd0;
            slot       <= 6'd0;
            word_l     <= 16'd0;
            word_r     <= 16'd0;
            aud_bclk   <= 1'b0;
            aud_lrck   <= 1'b0;
            aud_dacdat <= 1'b0;
        end else begin
            if (phase == 3'd5) begin
                phase <= 3'd0;
                slot  <= slot + 6'd1;
                if (slot == 6'd63) begin
                    word_l <= sample_l;
                    word_r <= sample_r;
                end
            end else begin
                phase <= phase + 3'd1;
            end
            // Registered from the current counter: all three pins move on the
            // same edge. BCLK falls at phase 0 and rises at phase 3.
            aud_bclk   <= (phase >= 3'd3);
            aud_lrck   <= slot[5];
            aud_dacdat <= data_bit;
        end
    end

    // -------------------------------------------------------------------------
    //  I2C configuration
    // -------------------------------------------------------------------------
    localparam integer N_WORDS = 9;

    reg [6:0]  vol_q = 7'h00;        // volume being sent (held during a transfer)
    reg [6:0]  vol_sent = 7'h00;     // volume the codec has
    reg        vol_update = 1'b0;    // sending only the R2 word

    // {register[6:0], data[8:0]}
    function automatic [15:0] config_word;
        input [3:0] index;
        begin
            case (index)
                4'd0: config_word = {7'h0F, 9'h000};   // R15 reset
                4'd1: config_word = {7'h06, 9'h077};   // R6 DAC on; ADC, inputs, osc, CLKOUT, outputs off
                4'd2: config_word = {7'h04, 9'h012};   // R4 DACSEL, mic muted, bypass off
                4'd3: config_word = {7'h05, 9'h000};   // R5 DAC soft mute off, no de-emphasis
                4'd4: config_word = {7'h07, 9'h002};   // R7 I2S, 16-bit, slave
                4'd5: config_word = {7'h08, 9'h022};   // R8 Normal mode, BOSR=1 (384fs), SR=1000
                4'd6: config_word = {7'h02, 2'b11, vol_q}; // R2 headphone volume, both channels, zero-cross
                4'd7: config_word = {7'h09, 9'h001};   // R9 ACTIVE
                default: config_word = {7'h06, 9'h067}; // R6 outputs on (last)
            endcase
        end
    endfunction

    // One word: START, 3 x (8 bits + ACK), STOP, idle gap = 30 steps of
    // 4 quarter-periods each.
    localparam [4:0] STEP_START = 5'd0;
    localparam [4:0] STEP_STOP  = 5'd28;
    localparam [4:0] STEP_GAP   = 5'd29;

    reg [15:0] delay = 16'd0;
    reg [7:0]  quarter_count = 8'd0;
    reg [1:0]  quarter = 2'd0;
    reg [4:0]  step = 5'd0;
    reg [3:0]  word_index = 4'd0;

    wire [15:0] cfg = config_word(word_index);
    wire [26:0] frame = {8'h34, 1'b1, cfg[15:8], 1'b1, cfg[7:0], 1'b1};
    wire        frame_bit = frame[5'd27 - step];         // steps 1-27
    wire        ack_step = (step == 5'd9) || (step == 5'd18) || (step == 5'd27);
    wire        quarter_end = (quarter_count == I2C_QUARTER - 1);

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            delay         <= 16'd0;
            quarter_count <= 8'd0;
            quarter       <= 2'd0;
            step          <= STEP_START;
            word_index    <= 4'd0;
            config_done   <= 1'b0;
            vol_q         <= 7'h00;   // constant: configure muted, then the
            vol_sent      <= 7'h00;   // update below sends hp_volume
            vol_update    <= 1'b0;
            nack          <= 1'b0;
            i2c_scl       <= 1'b1;
            i2c_sda_out   <= 1'b1;
        end else if (delay != START_DELAY) begin
            delay <= delay + 16'd1;
        end else if (config_done) begin
            // After configuration, a volume change re-sends only the R2 word.
            if (hp_volume != vol_sent) begin
                vol_q       <= hp_volume;
                word_index  <= 4'd6;
                vol_update  <= 1'b1;
                config_done <= 1'b0;
            end
        end else begin
            quarter_count <= quarter_end ? 8'd0 : quarter_count + 8'd1;

            // Bus levels for the current quarter.
            if (step == STEP_START) begin
                i2c_scl     <= (quarter != 2'd3);
                i2c_sda_out <= (quarter < 2'd2);
            end else if (step == STEP_STOP) begin
                i2c_scl     <= (quarter != 2'd0);
                i2c_sda_out <= (quarter >= 2'd2);
            end else if (step == STEP_GAP) begin
                i2c_scl     <= 1'b1;
                i2c_sda_out <= 1'b1;
            end else begin
                i2c_scl     <= (quarter == 2'd1) || (quarter == 2'd2);
                i2c_sda_out <= frame_bit;      // ACK slots release SDA (frame bit = 1)
            end

            if (quarter_end) begin
                // Sample ACK at the end of the second SCL-high quarter.
                if (ack_step && (quarter == 2'd2) && i2c_sda_in)
                    nack <= 1'b1;
                quarter <= quarter + 2'd1;
                if (quarter == 2'd3) begin
                    if (step == STEP_GAP) begin
                        step <= STEP_START;
                        if (word_index == 4'd6)
                            vol_sent <= vol_q;
                        if (vol_update) begin
                            vol_update  <= 1'b0;
                            word_index  <= N_WORDS - 1;
                            config_done <= 1'b1;
                        end else if (word_index == N_WORDS - 1)
                            config_done <= 1'b1;
                        else
                            word_index <= word_index + 4'd1;
                    end else begin
                        step <= step + 5'd1;
                    end
                end
            end
        end
    end

endmodule
