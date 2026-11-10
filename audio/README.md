# Audio: GBA sound controller + WM8731 line out

Two modules, both on the inverse CPU clock `clock_n` (17.30 MHz since 2026-10-10,
3.1 % above the GBA's 16.78 MHz so the frame rate matches the LCD; sound pitch is
3.1 % high as a result):

| File | Role |
|------|------|
| `gba_apu.v` | GBA sound controller: registers 0x04000060-0x040000A7, PSG channels 1-4, Direct Sound A/B FIFOs, mixer |
| `audio_codec.v` | WM8731 driver: I2C configuration after reset, I2S master |

```
CPU/DMA IO writes ──► gba_apu ◄── gba_timers.overflow_o[1:0] (TM0/TM1)
io_registers reads ◄── rdata_q          │ dma_req_a/b ──► DMA1/DMA2 .special
                                        │                (by destination 0x..A0/0x..A4)
                         sample_l/r (signed 16-bit PCM)
                                        ▼
                                  audio_codec ──► AUD_BCLK, AUD_DACLRCK, AUD_DACDAT
                                              ──► FPGA_I2C_SCLK/SDAT (config)
                      clock_cpu ─────────────► AUD_XCK (codec MCLK)
```

## Board side (DE1-SoC manual §3.6.4, WM8731 datasheet PD Rev 4.8)

- Codec I2C address 0x34 (write only, schematic). The FPGA owns the codec I2C
  bus by default: the bus mux connects FPGA_I2C_* while `HPS_I2C_CONTROL` is
  low (100k resistor), and the bus has 4.7k pull-ups (SDAT is driven open-drain).
- No crystal on XTI: `AUD_XCK = clock_cpu` is the MCLK (17.30 MHz; datasheet
  minimum cycle 54 ns). Normal mode, BOSR=1 (384fs), SR=1000 ->
  fs = 17.30 MHz / 384 = **45.05 kHz** (43.69 kHz at the original 16.78 MHz;
  2.2 % from the 16.9344 MHz row).
- The FPGA is the I2S master: BCLK = MCLK/6 (64 BCLK per frame),
  LRCK = MCLK/384, LRCK low = left, MSB one BCLK after the LRCK edge, 16-bit
  samples. All three pins are registered from one counter on the same edge;
  DACDAT changes with BCLK falling and has 3 MCLK (179 ns) around each rising
  edge (tDST/tDHT 10 ns).
- The green line-out jack appears to be fed from the headphone outputs
  (LHPOUT/RHPOUT through 100 uF), so the configuration enables both the line
  and headphone outputs and sets the headphone volume to 0 dB.

Configuration words, in the datasheet's pop-free order (`audio_codec.v`):

| # | Register | Value | Meaning |
|---|----------|-------|---------|
| 0 | R15 | 0x000 | reset |
| 1 | R6 | 0x077 | DAC on; line-in, mic, ADC, oscillator, CLKOUT and outputs powered down |
| 2 | R4 | 0x012 | DAC selected, mic muted, bypass off |
| 3 | R5 | 0x000 | DAC soft mute off, no de-emphasis |
| 4 | R7 | 0x002 | I2S, 16-bit, slave |
| 5 | R8 | 0x022 | Normal mode, BOSR=1, SR=1000 |
| 6 | R2 | 0x180 + vol | headphone volume (`hp_volume`), both channels, zero-cross |
| 7 | R9 | 0x001 | active |
| 8 | R6 | 0x067 | outputs on (last) |

Headphone volume: `SW[4:3]` (synchronized in the top) selects 00 = -60 dB
(default), 01 = -47 dB, 10 = -33 dB, 11 = -20 dB. After the configuration, any
change re-sends only the R2 word (zero-cross enabled, so no click).

The I2C master runs at about 100 kHz and never waits on ACK; a missing ACK sets
`nack`. `LEDR[0]` is on when the configuration finished with every byte ACKed
(`SW[2]` no longer gates it; it is the save-commit switch since 2026-11-09).

## Sound controller (`gba_apu.v`, GBATEK "GBA Sound Controller")

- Register ownership: the APU snoops IO writes (same qualifier as
  `gba_timers`) and stores 0x060-0x08F and both Wave RAM banks; `io_registers`
  stores nothing there and reads 0x060-0x09F back from `rdata_q`, applying its
  existing `read_class` masks. Write-only bits (trigger, FIFO reset) act only
  on the write event.
- SOUNDCNT_X bit 7 off: 0x060-0x081 read 0 and ignore writes, channels stop,
  FIFOs do not pop or request DMA, the output is silent.
- PSG: 512 Hz frame sequencer (length 256 Hz, sweep 128 Hz, envelope 64 Hz);
  square period 128*(2048-f) cycles (8 duty steps), wave 8*(2048-f) per sample
  (32 or 64 samples, high nibble first; the CPU sees the bank not selected for
  playback), noise every (r==0 ? 1 : 2r) << (s+5) cycles (15/7-bit LFSR).
- Direct Sound: 8-word FIFOs. A 32-bit write pushes a word; 8/16-bit writes are
  merged and push when byte 3 is written; a push to a full FIFO is dropped.
  The selected timer's overflow pops one byte; at 16 bytes or fewer the FIFO
  requests DMA until it is written or reset.
- Mixer per side: PSG channels are +/-volume (square, noise) or the centred
  wave sample (at most +/-15); the sum is scaled by (master volume + 1) and
  the PSG ratio (25/50/100 %). Direct Sound adds sample*2 (50 %) or *4
  (100 %). SOUNDBIAS[9:1] is added and the result clamped to 0..0x3FF, then
  re-centred: PCM = (level - 0x200) << 6.

DMA side (`code/datapath/dma.v`, `FIFO_CAPABLE=1` on DMA1/DMA2): start timing
3 is the FIFO request; each request moves 4 words, 32-bit, to a fixed
destination, ignoring CNT_L, the transfer-type bit and the destination control.

## Not modelled / limits

- SOUNDBIAS[15:14] (PWM resolution and rate). The mixer output is sampled once
  per codec frame (zero-order hold at 45.05 kHz).
- CH1 sweep: the second overflow check after a frequency update is omitted.
- A CPU FIFO write that coincides with a DMA start is replayed after the DMA
  (true of every IO write in this design) and would push twice. DMA writes do
  not repeat (checked by `+CHECK_SOUND_FIFO`).
- The fast-boot simulation BIOS does not program SOUNDBIAS; the real BIOS used
  on the board sets 0x200.
- Board line-out verified working 2026-10-05 (SW[4:3] headphone volume).

## Verification

`code/simulation/gba_rev0_tb/run_audio.sh`:
- `tb/audio/tb_audio_codec.sv`: WM8731 I2C slave model checks the 9 words and
  ACK handling, a no-ACK run must set `nack` and still finish; the I2S decoder
  checks samples, BCLK = clk/6 and LRCK = clk/384.
- `tb/audio/tb_gba_apu.sv`: register read-back, master-off ignore/clear, Wave
  RAM banking, FIFO order, DMA request threshold, reset, 16-bit writes, mixer
  levels (100 % / 50 %, negative), square period (131072 cycles at f=1024),
  length expiry, noise activity.
- `asm/sound_dma_test.s` on the exact top (`run_hw_test.sh ... +CHECK_SOUND_FIFO`):
  TM0 every 256 cycles, DMA1 FIFO mode from a ROM ramp, PSG channel 2 playing;
  1500 samples popped in order, every burst exactly 4 words, no dropped push,
  no underflow, no FIFO write on consecutive edges.

Synthesis/STA (2026-10-04, Quartus 25.1std, `quartus_map`/`quartus_fit`/`quartus_sta`,
no assembler run; the current board build is 52 % ALMs, STA clean): fits at 51 % ALMs; all four corners meet timing (worst setup
+0.122 ns on the existing DMA -> SDRAM command path, worst hold +0.087 ns). The
mixer and channel rates use the registered sound registers, so IO write data
only reaches register loads; SDRAM-launched bus data into `gba_apu` has the same
request-hold false path as `gba_timers`.
