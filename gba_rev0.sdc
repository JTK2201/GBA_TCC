#**************************************************************
# gba_rev0 timing constraints (started from the Terasic DE1-SoC template).
# Every exception below states the handshake/timing argument it relies on;
# STA closure depends on them. Rebuild + re-run STA after any change.
#**************************************************************

#**************************************************************
# Create Clock
#**************************************************************
create_clock -period 20.000ns [get_ports CLOCK2_50]
create_clock -period 20.000ns [get_ports CLOCK3_50]
create_clock -period 20.000ns [get_ports CLOCK4_50]
create_clock -period 20.000ns [get_ports CLOCK_50]

# AUDIO: AUD_XCK (codec MCLK) is clock_cpu forwarded to the pin (see the
# generated clock below); AUD_BCLK/AUD_DACLRCK are FPGA outputs (I2S master).
# VGA (template default; VGA is unused by the design)
create_clock -period "108.0 MHz" -name clk_vga [get_ports VGA_CLK]

# for enhancing USB BlasterII to be reliable, 25MHz
create_clock -name {altera_reserved_tck} -period 40 {altera_reserved_tck}
set_input_delay -clock altera_reserved_tck -clock_fall 3 [get_ports altera_reserved_tdi]
set_input_delay -clock altera_reserved_tck -clock_fall 3 [get_ports altera_reserved_tms]
set_output_delay -clock altera_reserved_tck 3 [get_ports altera_reserved_tdo]

#**************************************************************
# Create Generated Clock
#**************************************************************
derive_pll_clocks

create_generated_clock -name clk_dram \
      -source {pll|pll_inst|altera_pll_i|general[2].gpll~PLL_OUTPUT_COUNTER|divclk} \
      [get_ports DRAM_CLK]

# WM8731 MCLK: clock_cpu (16.776 MHz) forwarded to AUD_XCK, 384fs -> 43.69 kHz.
create_generated_clock -name clk_aud_xck \
      -source {pll|pll_inst|altera_pll_i|general[0].gpll~PLL_OUTPUT_COUNTER|divclk} \
      [get_ports AUD_XCK]

#**************************************************************
# Set Clock Latency
#**************************************************************



#**************************************************************
# Set Clock Uncertainty
#**************************************************************
derive_clock_uncertainty



#**************************************************************
# Set Input Delay
#**************************************************************
# Board Delay (Data) + Propagation Delay - Board Delay (Clock)
set_input_delay -max -clock clk_dram -0.048 [get_ports DRAM_DQ*]
set_input_delay -min -clock clk_dram -0.057 [get_ports DRAM_DQ*]




#**************************************************************
# Set Output Delay
#**************************************************************
# max : Board Delay (Data) - Board Delay (Clock) + tsu (External Device)
# min : Board Delay (Data) - Board Delay (Clock) - th (External Device)
set_output_delay -max -clock clk_dram 1.452  [get_ports DRAM_DQ*]
set_output_delay -min -clock clk_dram -0.857 [get_ports DRAM_DQ*]
set_output_delay -max -clock clk_dram 1.531 [get_ports DRAM_ADDR*]
set_output_delay -min -clock clk_dram -0.805 [get_ports DRAM_ADDR*]
set_output_delay -max -clock clk_dram 1.533  [get_ports DRAM_*DQM]
set_output_delay -min -clock clk_dram -0.805 [get_ports DRAM_*DQM]
set_output_delay -max -clock clk_dram 1.510  [get_ports DRAM_BA*]
set_output_delay -min -clock clk_dram -0.800 [get_ports DRAM_BA*]
set_output_delay -max -clock clk_dram 1.520  [get_ports DRAM_RAS_N]
set_output_delay -min -clock clk_dram -0.780 [get_ports DRAM_RAS_N]
set_output_delay -max -clock clk_dram 1.5000  [get_ports DRAM_CAS_N]
set_output_delay -min -clock clk_dram -0.800 [get_ports DRAM_CAS_N]
set_output_delay -max -clock clk_dram 1.545 [get_ports DRAM_WE_N]
set_output_delay -min -clock clk_dram -0.755 [get_ports DRAM_WE_N]
set_output_delay -max -clock clk_dram 1.496  [get_ports DRAM_CKE]
set_output_delay -min -clock clk_dram -0.804 [get_ports DRAM_CKE]
set_output_delay -max -clock clk_dram 1.508  [get_ports DRAM_CS_N]
set_output_delay -min -clock clk_dram -0.792 [get_ports DRAM_CS_N]

set_output_delay -max -clock clk_vga 0.220 [get_ports VGA_R*]
set_output_delay -min -clock clk_vga -1.506 [get_ports VGA_R*]
set_output_delay -max -clock clk_vga 0.212 [get_ports VGA_G*]
set_output_delay -min -clock clk_vga -1.519 [get_ports VGA_G*]
set_output_delay -max -clock clk_vga 0.264 [get_ports VGA_B*]
set_output_delay -min -clock clk_vga -1.519 [get_ports VGA_B*]
set_output_delay -max -clock clk_vga 0.215 [get_ports VGA_BLANK]
set_output_delay -min -clock clk_vga -1.485 [get_ports VGA_BLANK]




#**************************************************************
# Set Clock Groups
#**************************************************************

#**************************************************************
# Set False Path
#**************************************************************
set_false_path -from [get_pins {pll|pll_inst|altera_pll_i|general[0].gpll~FRACTIONAL_PLL|lock}] -to [all_registers]
set_false_path -from [get_ports {SW[*]}]       -to [all_registers]
set_false_path -from [get_ports {KEY[*]}]      -to [all_registers]
# Power-on reset bit (gba_rev0.v por_cnt): asynchronous reset source, like KEY[0]
set_false_path -from [get_registers {por_cnt[*]}] -to [all_registers]
# Shield push-buttons GPIO_1[35:25] (asynchronous; pad_meta_n / rst_btn_sync_n synchronizers in gba_rev0.v)
set_false_path -from [get_ports {GPIO_1[23] GPIO_1[25] GPIO_1[26] GPIO_1[27] GPIO_1[28] GPIO_1[29] GPIO_1[30] GPIO_1[31] GPIO_1[32] GPIO_1[33] GPIO_1[34] GPIO_1[35]}] -to [all_registers]
# LCD panel TE (GPIO_0[20]): asynchronous, 2-FF synchronized into clk_lcd in lcd_top.
set_false_path -from [get_ports {GPIO_0[20]}] -to [all_registers]

set hex_ports [get_ports {HEX0[*] HEX1[*] HEX2[*] HEX3[*] HEX4[*] HEX5[*]}]
set_false_path -to $hex_ports
set_false_path -to [get_ports {LEDR[*]}]
# Codec I2S and I2C pins: BCLK, LRCK and DACDAT are registered on one clock
# edge and DACDAT changes 3 MCLK (179 ns) before each BCLK rising edge
# (tDST/tDHT 10 ns); I2C runs at ~100 kHz.
set_false_path -to [get_ports {AUD_BCLK AUD_DACLRCK AUD_ADCLRCK AUD_DACDAT}]
set_false_path -to [get_ports {FPGA_I2C_SCLK FPGA_I2C_SDAT}]
set_false_path -from [get_ports {FPGA_I2C_SDAT}] -to [all_registers]

# SDRAM (67.1 MHz) -> clock_n memories/IO: request-hold CDC. A transaction
# completes and holds its read data stable between CPU edges, so this is not a
# real single-cycle path. (Removes report paths; does not speed up silicon.)
set mem_poins [get_pins -compatibility_mode {bios* iwram* palette_ram* vram* oam* cart_ram* io_registers*}]
set_false_path -from [get_pins -compatibility_mode sdram_controller*] -to $mem_poins

# gba_timers latch from the same shared data bus: same request-hold basis (was the
# only setup failure without it, WNS ~-5.5 ns).
set_false_path -from [get_pins -compatibility_mode sdram_controller*] -to [get_pins -compatibility_mode gba_timers*]
# gba_apu snoops the same IO write bus as gba_timers (same basis).
set_false_path -from [get_pins -compatibility_mode sdram_controller*] -to [get_pins -compatibility_mode gba_apu*]

#**************************************************************
# Set Multicycle Path
#**************************************************************
set sdram_rd_regs [get_registers {*sdram_controlleri|rd_data_r[*]}]

set_multicycle_path -setup 2 \
      -from [get_ports DRAM_DQ*] \
      -to $sdram_rd_regs

set_multicycle_path -hold 1 \
      -from [get_ports DRAM_DQ*] \
      -to $sdram_rd_regs

# pak_prefetch writes fill data into buf_data (clock_n) on the first clock_n
# edge that sees the fill beat done. The data is the core capture register
# (formatted by the wrapper's beat qualifiers, latched at beat start): it loads
# on the SDRAM edge that raises done_fast, and done is retimed on the falling
# edge, so that clock_n edge is at least one SDRAM clock after the data
# launched; the fill keeps the port, so nothing reloads it before the capture.
# Without this STA times the nearly coincident SDRAM/clock_n rising edges
# (0.002 ns). -start moves only the launch edge, one SDRAM clock earlier.
set pf_fill_src [get_registers {*sdram_controlleri|rd_data_r[*] *sdram_controller|word_r* *sdram_controller|rd_byte_r* *sdram_controller|rd_lane_r* *sdram_controller|rd_sign_r*}]
set pf_buf_regs [get_registers {*pak_prefetch|buf_data*}]
set_multicycle_path -setup -start 2 -from $pf_fill_src -to $pf_buf_regs
set_multicycle_path -hold  -start 1 -from $pf_fill_src -to $pf_buf_regs
# save_writer (SD build) captures its SDRAM read into its byte FIFO the same
# way: on the first clock_n edge that sees its own beat's busy fall, keeping
# the port until then, so the same one-SDRAM-clock argument holds.
set sv_fifo_regs [get_registers {*save_writer|fifo*}]
set_multicycle_path -setup -start 2 -from $pf_fill_src -to $sv_fifo_regs
set_multicycle_path -hold  -start 1 -from $pf_fill_src -to $sv_fifo_regs

#**************************************************************
# Set Maximum Delay
#**************************************************************



#**************************************************************
# ILI9488 LCD 8080 output timing
#   GPIO_0[15:0]=DB, [16]=CSX, [17]=DCX, [18]=WRX, [19]=RESET  (write-only bus)
#**************************************************************
# The panel latches DB/DCX on the WRX RISING edge and (controller spec V090 sec.17.4.1) needs ~10 ns
# data setup and ~10 ns hold RELATIVE TO WRX. WRX is an FSM strobe, not a periodic clock, so it is not
# modeled as a clock here. Instead: the lcd_8080_writer/lcd_initializer SETUP/LOW/HOLD sequence launches
# DB/DCX at least two clock_sdram (68 MHz) cycles before the WRX rising edge, so these outputs are a
# MULTICYCLE-2 setup path w.r.t. clock_sdram. The set_output_delay below is a SYSTEM I/O SANITY CHECK
# against the 68 MHz launch clock using the spec's 10 ns figure plus an ASSUMED <=1 ns jumper/trace
# delay. PROVISIONAL: re-derive after board characterization; the true DB-vs-WRX margin must be
# confirmed by measurement on the actual panel/harness.
set lcd_out_clock [get_clocks {pll|pll_inst|altera_pll_i|general[1].gpll~PLL_OUTPUT_COUNTER|divclk}]
set lcd_out_ports [get_ports {GPIO_0[0] GPIO_0[1] GPIO_0[2] GPIO_0[3] GPIO_0[4] GPIO_0[5] GPIO_0[6] GPIO_0[7] GPIO_0[8] GPIO_0[9] GPIO_0[10] GPIO_0[11] GPIO_0[12] GPIO_0[13] GPIO_0[14] GPIO_0[15] GPIO_0[16] GPIO_0[17] GPIO_0[18] GPIO_0[19]}]
set_output_delay -clock $lcd_out_clock -max 11.0 $lcd_out_ports
set_output_delay -clock $lcd_out_clock -min -1.0 $lcd_out_ports
set_multicycle_path -setup 2 -to $lcd_out_ports
set_multicycle_path -hold  1 -to $lcd_out_ports

#**************************************************************
# microSD loader SPI timing (only present when USE_SDCARD_LOADER = 1)
#   GPIO_1[0]=CS, [1]=SCK, [2]=MOSI (outputs), [3]=MISO (input)
#**************************************************************
# All four are registered in sd_spi_phy/sd_spi_ctrl on clock_n (PLL general[3]).
# At DIV_FAST = 0 SCK is clock_n/2: MOSI changes on the clock_n edge that drops
# SCK and is sampled by the card one full clock_n period later, so the outputs are
# a sanity check like the LCD bus. MISO is the real constraint: the card changes it
# after it sees SCK fall (driven by clock_n edge k), and the PHY samples it at edge
# k+1. The input delay therefore carries the whole external round trip:
# SCK pad tco (~8 ns, slow slew) + 74VHC125 (~7) + card tODLY (<=14) + 74VHC125 (~7)
# + wiring/series R (~2) = ~38 ns, rounded to 40. PROVISIONAL: re-derive after
# board characterization.
set sd_clock [get_clocks {pll|pll_inst|altera_pll_i|general[3].gpll~PLL_OUTPUT_COUNTER|divclk}]
set sd_out_ports [get_ports {GPIO_1[0] GPIO_1[1] GPIO_1[2]}]
set_output_delay -clock $sd_clock -max 6.0  $sd_out_ports
set_output_delay -clock $sd_clock -min -1.0 $sd_out_ports
set_input_delay  -clock $sd_clock -max 40.0 [get_ports {GPIO_1[3]}]
set_input_delay  -clock $sd_clock -min 2.0  [get_ports {GPIO_1[3]}]

#**************************************************************
# Set Minimum Delay
#**************************************************************



#**************************************************************
# Set Input Transition
#**************************************************************



#**************************************************************
# Set Load
#**************************************************************



