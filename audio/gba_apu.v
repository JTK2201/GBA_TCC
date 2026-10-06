// =============================================================================
//  gba_apu.v
//  GBA sound controller: PSG channels 1-4, Direct Sound A/B, and the mixer
//  (GBATEK "GBA Sound Controller", "DMA Sound").
//
//  Bus: the APU owns the sound registers 0x04000060-0x040000A7 (halfword
//  index 0x030-0x053). Like gba_timers it snoops the IO write bus on the
//  inverse CPU clock; io_registers stores nothing in this range and reads it
//  back from `rdata_q`, which is latched on the same `rden` edge as the
//  io_registers read address, so io_registers applies its read masks to it.
//  Write-only bits (NRx4 trigger, SOUNDCNT_H FIFO resets) act only on the write
//  event; their stored copies are masked on read and never used as levels.
//
//  Clock: one `clk` edge per GBA system cycle (16.78 MHz). Rates:
//    frame sequencer 512 Hz = 32768 cycles (length 256 Hz, sweep 128 Hz,
//    envelope 64 Hz); square duty step 16*(2048-f); wave sample 8*(2048-f);
//    noise (r==0 ? 1 : 2r) << (s+5), no clock for s >= 14.
//
//  SOUNDCNT_X bit 7 off: PSG registers 0x060-0x081 read 0 and ignore writes,
//  all channels stop, FIFOs neither pop nor request DMA, the output is silent.
//  SOUNDCNT_H, SOUNDCNT_X, SOUNDBIAS, Wave RAM and the FIFOs stay writable.
//
//  Wave RAM: two 16-byte banks. The CPU accesses the bank not selected by
//  SOUND3CNT_L bit 6; 64-sample mode plays the selected bank, then the other.
//
//  Mixer (per side): each PSG channel is +/-volume (square/noise) or the
//  centred 4-bit wave sample, at most +/-15. The PSG sum is scaled by
//  (master volume + 1) and the SOUNDCNT_H PSG ratio (25/50/100 %), Direct
//  Sound adds sample*2 (50 %) or sample*4 (100 %), SOUNDBIAS[9:1] is added and
//  the result is clamped to 0..0x3FF as on hardware. The PWM resolution field
//  (SOUNDBIAS[15:14]) is not modelled. The 10-bit level is re-centred on 0x200
//  to signed 16-bit PCM for the codec.
//
//  Direct Sound FIFOs: 8 words each. A 32-bit write pushes one word; 8/16-bit
//  writes are merged and push when byte 3 is written. A write to a full FIFO
//  is dropped. Each overflow of the selected timer (TM0/TM1) pops one byte
//  into the channel sample; if 16 bytes or fewer remain, `dma_req_*` rises and
//  stays high until the FIFO is written or reset.
// =============================================================================

`timescale 1ns / 1ps

module gba_apu (
    input  wire        clk,                // inverse CPU clock (clock_n)
    input  wire        reset_n,

    // IO bus snoop (byte address within 0x04000000-0x040003FF)
    input  wire [9:0]  addr,
    input  wire [31:0] wdata,
    input  wire        we,                 // IO write, already limited to 0x000-0x3FF
    input  wire        rden,
    input  wire [1:0]  size,               // 00=byte 01=half 10=word

    input  wire [1:0]  timer_overflow,     // TM1, TM0 overflow pulses (gba_timers)

    output reg  [31:0] rdata_q = 32'd0,    // sound halfwords of the latched read word
    output wire        dma_req_a,
    output wire        dma_req_b,

    output reg  [15:0] sample_l = 16'd0,   // signed PCM
    output reg  [15:0] sample_r = 16'd0
);

    // Halfword indices relative to 0x030 (byte 0x060)
    localparam [4:0] S1L = 5'h00, S1H = 5'h01, S1X = 5'h02,
                     S2L = 5'h04, S2H = 5'h06,
                     S3L = 5'h08, S3H = 5'h09, S3X = 5'h0A,
                     S4L = 5'h0C, S4H = 5'h0E,
                     SCL = 5'h10, SCH = 5'h11, SCX = 5'h12, SBIAS = 5'h14;

    // -------------------------------------------------------------------------
    //  Bus decode (as io_registers)
    // -------------------------------------------------------------------------
    reg [3:0] byteena;
    always @(*) begin
        case (size)
            2'b00:   byteena = 4'b0001 << addr[1:0];
            2'b01:   byteena = addr[1] ? 4'b1100 : 4'b0011;
            2'b10:   byteena = 4'b1111;
            default: byteena = 4'b0000;
        endcase
    end

    reg [31:0] wdata_shifted;
    always @(*) begin
        case (size)
            2'b00:   wdata_shifted = {4{wdata[7:0]}};
            2'b01:   wdata_shifted = addr[1] ? {wdata[15:0], 16'd0}
                                             : {16'd0, wdata[15:0]};
            2'b10:   wdata_shifted = wdata;
            default: wdata_shifted = 32'd0;
        endcase
    end

    wire [8:0] hw_lo = {addr[9:2], 1'b0};
    wire [8:0] hw_hi = {addr[9:2], 1'b1};

    // -------------------------------------------------------------------------
    //  Register storage 0x060-0x08F and Wave RAM 0x090-0x09F
    // -------------------------------------------------------------------------
    reg [15:0] sreg [0:23];
    reg [15:0] wave [0:15];                // {bank, halfword}

    wire       master_on = sreg[SCX][7];
    wire       wave_bank = sreg[S3L][6];

    // Per-halfword write strobes and merged (post-write) register values.
    reg [15:0] nreg [0:23];
    reg [1:0]  wr_be [0:23];
    integer k;
    always @(*) begin
        for (k = 0; k < 24; k = k + 1) begin
            wr_be[k] = 2'b00;
            if (we && (hw_lo == 9'h030 + k))
                wr_be[k] = byteena[1:0];
            if (we && (hw_hi == 9'h030 + k))
                wr_be[k] = byteena[3:2];
            // PSG registers 0x060-0x081 are read-only while the master is off.
            if (!master_on && (k <= SCH - 1))
                wr_be[k] = 2'b00;
            nreg[k] = sreg[k];
            if (wr_be[k][0])
                nreg[k][7:0]  = (hw_hi == 9'h030 + k) ? wdata_shifted[23:16]
                                                     : wdata_shifted[7:0];
            if (wr_be[k][1])
                nreg[k][15:8] = (hw_hi == 9'h030 + k) ? wdata_shifted[31:24]
                                                     : wdata_shifted[15:8];
        end
    end

    wire master_next = nreg[SCX][7];
    wire wave_wr_lo = we && (hw_lo >= 9'h048) && (hw_lo <= 9'h04F);
    wire wave_wr_hi = we && (hw_hi >= 9'h048) && (hw_hi <= 9'h04F);
    wire [3:0] wave_cpu_lo = {~wave_bank, hw_lo[2:0]};
    wire [3:0] wave_cpu_hi = {~wave_bank, hw_hi[2:0]};

    integer i;
    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            for (i = 0; i < 24; i = i + 1)
                sreg[i] <= 16'd0;
        end else begin
            for (i = 0; i < 24; i = i + 1)
                sreg[i] <= nreg[i];
            // Master off clears 0x060-0x081.
            if (!master_next)
                for (i = 0; i <= SCH - 1; i = i + 1)
                    sreg[i] <= 16'd0;
        end
    end

    always @(posedge clk) begin
        if (wave_wr_lo && byteena[0]) wave[wave_cpu_lo][7:0]  <= wdata_shifted[7:0];
        if (wave_wr_lo && byteena[1]) wave[wave_cpu_lo][15:8] <= wdata_shifted[15:8];
        if (wave_wr_hi && byteena[2]) wave[wave_cpu_hi][7:0]  <= wdata_shifted[23:16];
        if (wave_wr_hi && byteena[3]) wave[wave_cpu_hi][15:8] <= wdata_shifted[31:24];
    end

    // Write events
    wire trig1 = wr_be[S1X][1] && nreg[S1X][15];
    wire trig2 = wr_be[S2H][1] && nreg[S2H][15];
    wire trig3 = wr_be[S3X][1] && nreg[S3X][15];
    wire trig4 = wr_be[S4H][1] && nreg[S4H][15];
    wire len1_load = wr_be[S1H][0];
    wire len2_load = wr_be[S2L][0];
    wire len3_load = wr_be[S3H][0];
    wire len4_load = wr_be[S4L][0];
    wire fifo_a_reset = wr_be[SCH][1] && nreg[SCH][11];
    wire fifo_b_reset = wr_be[SCH][1] && nreg[SCH][15];

    // DAC enables: envelope initial volume or increase mode, and SOUND3CNT_L.7.
    wire dac1 = |nreg[S1H][15:11];
    wire dac2 = |nreg[S2L][15:11];
    wire dac3 = nreg[S3L][7];
    wire dac4 = |nreg[S4L][15:11];

    // -------------------------------------------------------------------------
    //  Frame sequencer
    // -------------------------------------------------------------------------
    reg [14:0] fs_div = 15'd0;
    reg [2:0]  fs_step = 3'd0;
    wire fs_tick    = master_on && (fs_div == 15'h7FFF);
    wire len_tick   = fs_tick && !fs_step[0];
    wire sweep_tick = fs_tick && (fs_step[1:0] == 2'b10);
    wire env_tick   = fs_tick && (fs_step == 3'd7);

    always @(posedge clk) begin           // synchronous: reset or master off
        if (!reset_n || !master_on) begin
            fs_div  <= 15'd0;
            fs_step <= 3'd0;
        end else begin
            fs_div <= fs_div + 15'd1;
            if (fs_tick)
                fs_step <= fs_step + 3'd1;
        end
    end

    // -------------------------------------------------------------------------
    //  Envelope and length helpers
    // -------------------------------------------------------------------------
    // NRx2 layout (bits 15:8 of the register): step time [10:8], increase [11],
    // initial volume [15:12].
    function automatic [6:0] envelope_next;   // {counter[2:0], volume[3:0]}
        input [6:0]  state;
        input [15:0] reg_value;
        reg   [2:0]  period;
        reg   [3:0]  volume;
        begin
            period = reg_value[10:8];
            volume = state[3:0];
            envelope_next = state;
            if (period != 3'd0) begin
                if (state[6:4] <= 3'd1) begin
                    envelope_next[6:4] = period;
                    if (reg_value[11] && (volume != 4'hF))
                        envelope_next[3:0] = volume + 4'd1;
                    else if (!reg_value[11] && (volume != 4'h0))
                        envelope_next[3:0] = volume - 4'd1;
                end else begin
                    envelope_next[6:4] = state[6:4] - 3'd1;
                end
            end
        end
    endfunction

    function automatic duty_level;
        input [1:0] duty;
        input [2:0] position;
        reg   [7:0] pattern;
        begin
            case (duty)
                2'd0: pattern = 8'b0000_0001;   // 12.5 %
                2'd1: pattern = 8'b1000_0001;   // 25 %
                2'd2: pattern = 8'b1000_0111;   // 50 %
                default: pattern = 8'b0111_1110; // 75 %
            endcase
            duty_level = pattern[position];
        end
    endfunction

    // -------------------------------------------------------------------------
    //  Channel 1: square with sweep
    // -------------------------------------------------------------------------
    reg        on1 = 1'b0;
    reg [10:0] freq1 = 11'd0;
    reg [15:0] cnt1 = 16'd0;
    reg [2:0]  pos1 = 3'd0;
    reg [6:0]  env1 = 7'd0;
    reg [6:0]  len1 = 7'd0;
    reg [10:0] sw_shadow = 11'd0;
    reg [3:0]  sw_cnt = 4'd0;
    reg        sw_en = 1'b0;

    wire [2:0]  sw_shift  = nreg[S1L][2:0];
    wire        sw_down   = nreg[S1L][3];
    wire [2:0]  sw_period = nreg[S1L][6:4];
    wire [10:0] sw_base   = trig1 ? nreg[S1X][10:0] : sw_shadow;
    wire [10:0] sw_delta  = sw_base >> sw_shift;
    wire [11:0] sw_new    = sw_down ? {1'b0, sw_base} - {1'b0, sw_delta}
                                    : {1'b0, sw_base} + {1'b0, sw_delta};
    wire        sw_over   = !sw_down && sw_new[11];
    wire [10:0] freq1_now = (wr_be[S1X] != 2'b00) ? nreg[S1X][10:0] : freq1;

    always @(posedge clk) begin           // synchronous: reset or master off
        if (!reset_n || !master_on) begin
            on1 <= 1'b0; freq1 <= 11'd0; cnt1 <= 16'd0; pos1 <= 3'd0;
            env1 <= 7'd0; len1 <= 7'd0;
            sw_shadow <= 11'd0; sw_cnt <= 4'd0; sw_en <= 1'b0;
        end else begin
            freq1 <= freq1_now;

            if (cnt1 == 16'd0) begin
                cnt1 <= {(12'd2048 - {1'b0, freq1_now}), 4'd0} - 16'd1;
                pos1 <= pos1 + 3'd1;
            end else begin
                cnt1 <= cnt1 - 16'd1;
            end

            if (len1_load)
                len1 <= 7'd64 - {1'b0, nreg[S1H][5:0]};
            else if (trig1 && (len1 == 7'd0))
                len1 <= 7'd64;
            else if (len_tick && nreg[S1X][14] && (len1 != 7'd0)) begin
                len1 <= len1 - 7'd1;
                if (len1 == 7'd1)
                    on1 <= 1'b0;
            end

            if (trig1)
                env1 <= {nreg[S1H][10:8], nreg[S1H][15:12]};
            else if (env_tick)
                env1 <= envelope_next(env1, sreg[S1H]);

            if (trig1) begin
                on1       <= dac1 && !((sw_shift != 3'd0) && sw_over);
                cnt1      <= {(12'd2048 - {1'b0, nreg[S1X][10:0]}), 4'd0} - 16'd1;
                sw_shadow <= nreg[S1X][10:0];
                sw_cnt    <= (sw_period == 3'd0) ? 4'd8 : {1'b0, sw_period};
                sw_en     <= (sw_period != 3'd0) || (sw_shift != 3'd0);
            end else if (sweep_tick) begin
                if (sw_cnt <= 4'd1) begin
                    sw_cnt <= (sw_period == 3'd0) ? 4'd8 : {1'b0, sw_period};
                    if (sw_en && (sw_period != 3'd0)) begin
                        if (sw_over)
                            on1 <= 1'b0;
                        else if (sw_shift != 3'd0) begin
                            sw_shadow <= sw_new[10:0];
                            freq1     <= sw_new[10:0];
                        end
                    end
                end else begin
                    sw_cnt <= sw_cnt - 4'd1;
                end
            end

            if (!dac1)
                on1 <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    //  Channel 2: square
    // -------------------------------------------------------------------------
    reg        on2 = 1'b0;
    reg [15:0] cnt2 = 16'd0;
    reg [2:0]  pos2 = 3'd0;
    reg [6:0]  env2 = 7'd0;
    reg [6:0]  len2 = 7'd0;
    wire [10:0] freq2 = nreg[S2H][10:0];

    always @(posedge clk) begin           // synchronous: reset or master off
        if (!reset_n || !master_on) begin
            on2 <= 1'b0; cnt2 <= 16'd0; pos2 <= 3'd0; env2 <= 7'd0; len2 <= 7'd0;
        end else begin
            if (cnt2 == 16'd0) begin
                cnt2 <= {(12'd2048 - {1'b0, freq2}), 4'd0} - 16'd1;
                pos2 <= pos2 + 3'd1;
            end else begin
                cnt2 <= cnt2 - 16'd1;
            end

            if (len2_load)
                len2 <= 7'd64 - {1'b0, nreg[S2L][5:0]};
            else if (trig2 && (len2 == 7'd0))
                len2 <= 7'd64;
            else if (len_tick && nreg[S2H][14] && (len2 != 7'd0)) begin
                len2 <= len2 - 7'd1;
                if (len2 == 7'd1)
                    on2 <= 1'b0;
            end

            if (trig2) begin
                env2 <= {nreg[S2L][10:8], nreg[S2L][15:12]};
                on2  <= dac2;
                cnt2 <= {(12'd2048 - {1'b0, freq2}), 4'd0} - 16'd1;
            end else if (env_tick) begin
                env2 <= envelope_next(env2, sreg[S2L]);
            end

            if (!dac2)
                on2 <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    //  Channel 3: wave
    // -------------------------------------------------------------------------
    reg        on3 = 1'b0;
    reg [14:0] cnt3 = 15'd0;
    reg [5:0]  pos3 = 6'd0;
    reg [8:0]  len3 = 9'd0;
    wire [10:0] freq3 = nreg[S3X][10:0];
    wire        dim64 = sreg[S3L][5];

    always @(posedge clk) begin           // synchronous: reset or master off
        if (!reset_n || !master_on) begin
            on3 <= 1'b0; cnt3 <= 15'd0; pos3 <= 6'd0; len3 <= 9'd0;
        end else begin
            if (trig3) begin
                on3  <= dac3;
                pos3 <= 6'd0;
                cnt3 <= {(12'd2048 - {1'b0, freq3}), 3'd0} - 15'd1;
            end else if (cnt3 == 15'd0) begin
                cnt3 <= {(12'd2048 - {1'b0, freq3}), 3'd0} - 15'd1;
                pos3 <= dim64 ? pos3 + 6'd1 : {1'b0, pos3[4:0] + 5'd1};
            end else begin
                cnt3 <= cnt3 - 15'd1;
            end

            if (len3_load)
                len3 <= 9'd256 - {1'b0, nreg[S3H][7:0]};
            else if (trig3 && (len3 == 9'd0))
                len3 <= 9'd256;
            else if (len_tick && nreg[S3X][14] && (len3 != 9'd0)) begin
                len3 <= len3 - 9'd1;
                if (len3 == 9'd1)
                    on3 <= 1'b0;
            end

            if (!dac3)
                on3 <= 1'b0;
        end
    end

    wire        play_bank = dim64 ? (wave_bank ^ pos3[5]) : wave_bank;
    wire [15:0] wave_half = wave[{play_bank, pos3[4:2]}];
    wire [7:0]  wave_byte = pos3[1] ? wave_half[15:8] : wave_half[7:0];
    wire [3:0]  wave_nib  = pos3[0] ? wave_byte[3:0] : wave_byte[7:4];   // high nibble first
    wire signed [5:0] wave_centered = $signed({1'b0, wave_nib, 1'b0}) - 6'sd15;
    reg  [2:0]  wave_mult;
    always @(*) begin
        if (sreg[S3H][15])
            wave_mult = 3'd3;                  // forced 75 %
        else case (sreg[S3H][14:13])
            2'd0: wave_mult = 3'd0;
            2'd1: wave_mult = 3'd4;
            2'd2: wave_mult = 3'd2;
            default: wave_mult = 3'd1;
        endcase
    end
    wire signed [8:0] wave_scaled = wave_centered * $signed({1'b0, wave_mult});

    // -------------------------------------------------------------------------
    //  Channel 4: noise
    // -------------------------------------------------------------------------
    reg        on4 = 1'b0;
    reg [21:0] cnt4 = 22'd0;
    reg [14:0] lfsr = 15'h4000;
    reg        noise_high = 1'b0;
    reg [6:0]  env4 = 7'd0;
    reg [6:0]  len4 = 7'd0;
    wire [2:0]  n_ratio = nreg[S4H][2:0];
    wire        n_short = nreg[S4H][3];
    wire [3:0]  n_shift = nreg[S4H][7:4];
    wire [3:0]  n_base  = (n_ratio == 3'd0) ? 4'd1 : {n_ratio, 1'b0};
    wire [21:0] per4    = {18'd0, n_base} << ({1'b0, n_shift} + 5'd5);

    always @(posedge clk) begin           // synchronous: reset or master off
        if (!reset_n || !master_on) begin
            on4 <= 1'b0; cnt4 <= 22'd0; lfsr <= 15'h4000; noise_high <= 1'b0;
            env4 <= 7'd0; len4 <= 7'd0;
        end else begin
            if (trig4) begin
                on4  <= dac4;
                lfsr <= n_short ? 15'h0040 : 15'h4000;
                cnt4 <= per4 - 22'd1;
                env4 <= {nreg[S4L][10:8], nreg[S4L][15:12]};
            end else begin
                if (cnt4 == 22'd0) begin
                    cnt4 <= per4 - 22'd1;
                    if (n_shift < 4'd14) begin
                        noise_high <= lfsr[0];
                        lfsr <= (lfsr >> 1) ^ (lfsr[0] ? (n_short ? 15'h0060 : 15'h6000)
                                                        : 15'h0000);
                    end
                end else begin
                    cnt4 <= cnt4 - 22'd1;
                end
                if (env_tick)
                    env4 <= envelope_next(env4, sreg[S4L]);
            end

            if (len4_load)
                len4 <= 7'd64 - {1'b0, nreg[S4L][5:0]};
            else if (trig4 && (len4 == 7'd0))
                len4 <= 7'd64;
            else if (len_tick && nreg[S4H][14] && (len4 != 7'd0)) begin
                len4 <= len4 - 7'd1;
                if (len4 == 7'd1)
                    on4 <= 1'b0;
            end

            if (!dac4)
                on4 <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    //  Direct Sound FIFOs
    // -------------------------------------------------------------------------
    wire fifo_a_wr = we && (addr[9:2] == 8'h28);   // 0x0A0
    wire fifo_b_wr = we && (addr[9:2] == 8'h29);   // 0x0A4
    wire pop_a = master_on && timer_overflow[sreg[SCH][10]];
    wire pop_b = master_on && timer_overflow[sreg[SCH][14]];
    wire signed [7:0] fifo_a_sample, fifo_b_sample;

    apu_fifo fifo_a (
        .clk (clk), .reset_n (reset_n), .clear (fifo_a_reset),
        .write (fifo_a_wr), .byteena (byteena), .wdata (wdata_shifted),
        .pop (pop_a), .sample (fifo_a_sample), .dma_req (dma_req_a)
    );
    apu_fifo fifo_b (
        .clk (clk), .reset_n (reset_n), .clear (fifo_b_reset),
        .write (fifo_b_wr), .byteena (byteena), .wdata (wdata_shifted),
        .pop (pop_b), .sample (fifo_b_sample), .dma_req (dma_req_b)
    );

    // -------------------------------------------------------------------------
    //  Mixer
    // -------------------------------------------------------------------------
    wire signed [4:0] out1 = !on1 ? 5'sd0 :
                             duty_level(sreg[S1H][7:6], pos1) ? $signed({1'b0, env1[3:0]})
                                                              : -$signed({1'b0, env1[3:0]});
    wire signed [4:0] out2 = !on2 ? 5'sd0 :
                             duty_level(sreg[S2L][7:6], pos2) ? $signed({1'b0, env2[3:0]})
                                                              : -$signed({1'b0, env2[3:0]});
    wire signed [4:0] out3 = !on3 ? 5'sd0 : wave_scaled[6:2];   // (centred * mult) / 4
    wire signed [4:0] out4 = !on4 ? 5'sd0 :
                             noise_high ? $signed({1'b0, env4[3:0]})
                                        : -$signed({1'b0, env4[3:0]});

    function automatic signed [11:0] mix_side;
        input [3:0]  psg_enable;               // ch4..ch1
        input [2:0]  master_volume;
        input [1:0]  psg_ratio;
        input        a_enable, a_full, b_enable, b_full;
        input signed [4:0] c1, c2, c3, c4;
        input signed [7:0] a, b;
        reg   signed [7:0]  psg;
        reg   signed [11:0] scaled;
        begin
            psg = (psg_enable[0] ? c1 : 5'sd0) + (psg_enable[1] ? c2 : 5'sd0) +
                  (psg_enable[2] ? c3 : 5'sd0) + (psg_enable[3] ? c4 : 5'sd0);
            scaled = psg * $signed({2'b00, master_volume} + 5'd1);
            case (psg_ratio)
                2'd0:    scaled = scaled >>> 2;
                2'd1:    scaled = scaled >>> 1;
                default: ;
            endcase
            if (a_enable) scaled = scaled + (a_full ? (a <<< 2) : (a <<< 1));
            if (b_enable) scaled = scaled + (b_full ? (b <<< 2) : (b <<< 1));
            mix_side = scaled;
        end
    endfunction

    // Registered controls only: bus write data must not reach the mixer.
    wire [15:0] cnt_l = sreg[SCL];
    wire [15:0] cnt_h = sreg[SCH];
    wire signed [11:0] mix_r = mix_side(cnt_l[11:8], cnt_l[2:0], cnt_h[1:0],
                                        cnt_h[8], cnt_h[2], cnt_h[12], cnt_h[3],
                                        out1, out2, out3, out4,
                                        fifo_a_sample, fifo_b_sample);
    wire signed [11:0] mix_l = mix_side(cnt_l[15:12], cnt_l[6:4], cnt_h[1:0],
                                        cnt_h[9], cnt_h[2], cnt_h[13], cnt_h[3],
                                        out1, out2, out3, out4,
                                        fifo_a_sample, fifo_b_sample);

    function automatic [15:0] to_pcm;          // bias, clamp to 10 bits, centre
        input signed [11:0] mix;
        input [9:0]         bias;
        reg   signed [12:0] level;
        reg   [9:0]         clamped;
        begin
            level = mix + $signed({3'b000, bias});
            if (level < 0)
                clamped = 10'd0;
            else if (level > 13'sd1023)
                clamped = 10'h3FF;
            else
                clamped = level[9:0];
            to_pcm = {~clamped[9], clamped[8:0], 6'd0};   // (level - 0x200) << 6
        end
    endfunction

    wire [9:0] bias = {sreg[SBIAS][9:1], 1'b0};

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            sample_l <= 16'd0;
            sample_r <= 16'd0;
        end else if (!master_on) begin
            sample_l <= 16'd0;
            sample_r <= 16'd0;
        end else begin
            sample_l <= to_pcm(mix_l, bias);
            sample_r <= to_pcm(mix_r, bias);
        end
    end

    // -------------------------------------------------------------------------
    //  Read-back (masked by io_registers' read_class)
    // -------------------------------------------------------------------------
    function automatic [15:0] read_hword;
        input [8:0] idx;
        reg   [4:0] r;
        begin
            r = idx[4:0] - 5'h10;              // only meaningful for 0x030-0x047
            if ((idx >= 9'h030) && (idx <= 9'h047))
                read_hword = (r == SCX) ? {sreg[SCX][15:4], on4, on3, on2, on1}
                                        : sreg[r];
            else if ((idx >= 9'h048) && (idx <= 9'h04F))
                read_hword = wave[{~wave_bank, idx[2:0]}];
            else
                read_hword = 16'd0;
        end
    endfunction

    always @(posedge clk) begin
        if (rden)
            rdata_q <= {read_hword(hw_hi), read_hword(hw_lo)};
    end

endmodule

// =============================================================================
//  apu_fifo: one Direct Sound FIFO (8 x 32 bits) with its output sample latch.
// =============================================================================
module apu_fifo (
    input  wire        clk,
    input  wire        reset_n,
    input  wire        clear,
    input  wire        write,
    input  wire [3:0]  byteena,
    input  wire [31:0] wdata,
    input  wire        pop,
    output reg  signed [7:0] sample = 8'sd0,
    output reg         dma_req = 1'b0
);

    reg [31:0] mem [0:7];
    reg [31:0] staging = 32'd0;
    reg [2:0]  wr_ptr = 3'd0;
    reg [4:0]  rd_pos = 5'd0;              // byte position
    reg [5:0]  count = 6'd0;               // bytes held

    wire [31:0] merged = {byteena[3] ? wdata[31:24] : staging[31:24],
                          byteena[2] ? wdata[23:16] : staging[23:16],
                          byteena[1] ? wdata[15:8]  : staging[15:8],
                          byteena[0] ? wdata[7:0]   : staging[7:0]};
    wire       push    = write && byteena[3] && (count <= 6'd28);
    wire       take    = pop && (count != 6'd0);
    wire [31:0] rd_word = mem[rd_pos[4:2]];
    wire [5:0] count_next = count + (push ? 6'd4 : 6'd0) - (take ? 6'd1 : 6'd0);

    always @(posedge clk) begin
        if (push)
            mem[wr_ptr] <= merged;
    end

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            staging <= 32'd0;
            wr_ptr  <= 3'd0;
            rd_pos  <= 5'd0;
            count   <= 6'd0;
            sample  <= 8'sd0;
            dma_req <= 1'b0;
        end else if (clear) begin
            wr_ptr  <= 3'd0;
            rd_pos  <= 5'd0;
            count   <= 6'd0;
            dma_req <= 1'b0;
        end else begin
            if (write)
                staging <= merged;
            if (push)
                wr_ptr <= wr_ptr + 3'd1;
            if (take) begin
                rd_pos <= rd_pos + 5'd1;
                case (rd_pos[1:0])
                    2'd0: sample <= rd_word[7:0];
                    2'd1: sample <= rd_word[15:8];
                    2'd2: sample <= rd_word[23:16];
                    2'd3: sample <= rd_word[31:24];
                endcase
            end
            count <= count_next;
            if (write)
                dma_req <= 1'b0;
            else if (pop && (count_next <= 6'd16))
                dma_req <= 1'b1;
        end
    end

endmodule
