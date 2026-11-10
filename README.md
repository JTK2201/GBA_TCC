# GBA_TCC — A Game Boy Advance in Verilog on the DE1-SoC

A from-scratch hardware reimplementation of the Nintendo Game Boy Advance, written in
Verilog-2001 and targeting the Terasic **DE1-SoC** board (Intel Cyclone V `5CSEMA5F31C6`).
It includes an ARM7TDMI-class CPU core, the GBA memory system, DMA, timers, interrupts, a
scanline PPU, and the sound controller. Games load from a microSD card, and saves are written
back to it. Video goes to an external **ILI9488 480×320 LCD** and sound to the board's audio
codec.

This is an undergraduate final project (TCC — *Trabalho de Conclusão de Curso*).

![Pokémon Emerald running on the DE1-SoC with the ILI9488 LCD](images/gba_project.png)

*Pokémon Emerald's title screen on the board: the DE1-SoC with the LCD, the microSD module and
the button shield.*

---

## Objective

The goal is to build the GBA as **cycle-aware hardware**, not as a software emulator:

- Implement an **ARM7TDMI-compatible CPU** (ARM and Thumb states) with the real bus protocol:
  `nMREQ`/`SEQ` cycle classification, `MAS` access width, and `nWAIT` stalls.
- Rebuild the GBA **memory map and bus behaviour**: wait states, Game Pak prefetch, open bus,
  BIOS protection, VRAM mirroring, and DMA bus ownership.
- Render real GBA graphics with a **hardware PPU** (BG modes 0–5, objects, windows, blending)
  and show them on a physical screen.
- **Validate against real-hardware test ROMs** (fleroviux's `hw-test` suite, jsmolka's
  `gba-tests`, the mGBA suite). These ROMs measure cycle-exact behaviour that many emulators get
  wrong. The design is checked against them in RTL simulation first, then on the board.
- **Run commercial games** from a microSD card, with working saves.

For reference, this is the block diagram of the original console that the project rebuilds:

![Block diagram of the original Game Boy Advance hardware](images/gba_diagram.png)

*Original GBA architecture. Diagram © Rodrigo Copetti, [copetti.org](https://www.copetti.org/writings/consoles/game-boy-advance/).*

---

## Architecture

![Block diagram of the FPGA implementation](images/arch.png)

The CPU and the four DMA channels share one bus through a fixed-priority arbiter
(DMA0 > DMA1 > DMA2 > DMA3 > CPU). The bus controller decodes `addr[27:24]` and routes each
access either to an on-chip M10K region (BIOS, IWRAM, I/O, palette, VRAM, OAM) or to the
SDRAM controller (EWRAM, Game Pak ROM, Cart RAM). The PPU reads VRAM, OAM and palette RAM on
dedicated ports, and its pixels go to the LCD adapter. The APU takes the Direct Sound FIFO data
from DMA1/DMA2 and sends samples to the WM8731 codec over I2S. At boot, the microSD loader fills
the Game Pak region of the SDRAM before releasing the CPU.

### Memory system and clock domains

![Bus, memory regions and clock domains](images/mem.png)

**Clocks** (one PLL from the 50 MHz board clock):

| Clock | Frequency | Used by |
|-------|-----------|---------|
| `clock_cpu` | 17.30 MHz | CPU, DMA, PPU, APU codec clock (`AUD_XCK`) |
| `clock_cpu_n` | 17.30 MHz, 180° | Local memories, I/O registers, timers, APU, SDRAM host side, SD loader |
| `clock_sdram` | 69.2 MHz (4×) | SDRAM controller, LCD 8080 bus |
| `clock_sdram_d` | 69.2 MHz, phase-shifted | `DRAM_CLK` pin |

The CPU clock is deliberately **3.1 % faster than the real GBA** (16.78 MHz). This makes the
GBA frame rate (61.6 Hz) match the LCD panel's own refresh rate, which cannot be locked to an
external signal. At the stock rate the panel repeated or skipped a frame every ~0.6 s. Games
and sound therefore run 3.1 % fast.

The CPU core runs on `MCLK && nWAIT`, so one registered `nWAIT` stalls the whole CPU on
memory waits, DMA ownership, and `HALTCNT`.

### Memory map

| Region | Backing | Notes |
|--------|---------|-------|
| `0x00` BIOS | 16 KiB M10K | Read protection: outside the BIOS it returns the last BIOS opcode |
| `0x02` EWRAM | SDRAM | Rows alternate between two SDRAM banks to avoid row misses |
| `0x03` IWRAM | 32 KiB M10K | 32-bit |
| `0x04` I/O | `io_registers` + `gba_timers` + `gba_apu` | DMA, PPU, timers, sound, WAITCNT, IE/IF/IME, POSTFLG/HALTCNT, KEYINPUT, serial |
| `0x05` Palette | 1 KiB M10K | The PPU has priority over the CPU and DMA |
| `0x06` VRAM | 96 KiB M10K, dual-port | Mode-dependent mirroring of the upper 32 KiB |
| `0x07` OAM | 1 KiB M10K | The PPU has priority over the CPU and DMA |
| `0x08`–`0x0D` Game Pak | SDRAM, loaded from microSD (or 128 KiB on-chip M10K) | WAITCNT WS0/1/2 timing and the 8-halfword prefetch buffer; emulated RTC on the GPIO port |
| `0x0E`–`0x0F` Cart RAM | SDRAM | SRAM, FLASH 64 KiB or FLASH1M 128 KiB, picked from the ROM's save tag |

### Video

![PPU pixel pipeline](images/ppu_pixel_pipeline.png)

The PPU follows the real 1232-clock × 228-line scan. Four BG lanes and the OBJ renderer run
ahead of the compositor, which resolves windows, priority and blending and outputs one pixel
every four clocks. See [`ppu/README.md`](ppu/README.md).

![Display pipeline from the PPU to the LCD](images/display_pipeline.png)

The LCD adapter is a passive tap on the PPU output. It double-buffers whole frames, upscales
2×2, and streams them in the panel's native scan order. Each stream starts at a safe point
relative to the panel's tearing-effect (TE) signal, so the image does not tear. See
[`lcd/README.md`](lcd/README.md).

### Game loading and saves

![microSD boot loading and save write-back](images/sd.png)

At reset, the loader reads the selected game (`SW[1:0]`, up to four per card) and its newest
save over SPI, using raw sectors (no filesystem). During play, `save_writer` copies Cart RAM back
to the card after about 1 s with no further save changes, alternating between two slots (A/B) so
that an interrupted write never destroys the previous save. See
[`sdcard_loader/README.md`](sdcard_loader/README.md).

### CPU

![ARM7TDMI core block diagram](images/cpu_diagram.png)

*ARM7TDMI block diagram, from the ARM7TDMI Data Sheet (ARM DDI 0029E).*

The core follows this datapath: a 37-register bank, barrel shifter, 32-bit ALU, a 32×8 Booth
multiplier, and an ARM/Thumb decoder that sequences multi-cycle instructions. See
[`arm7tdmi_core/README.md`](arm7tdmi_core/README.md).

---

## Repository layout

| Path | Contents |
|------|----------|
| `arm7tdmi_core/` | CPU: `arm7tdmi_top`, `decoder` (ARM/Thumb multi-cycle sequencing), `reg_bank`, `alu`, `b_shifter`, `multiplier`, … |
| `datapath/` | `bus_arbiter`, `bus_controller`, `dma` |
| `memory/` | BIOS, IWRAM, VRAM, OAM, palette, on-chip Game Pak ROM, `pak_prefetch`, `io_registers`, `gba_timers`, `cart_flash` (save emulation), `cart_rtc`, M10K wrappers |
| `ppu/` | `ppu` (1232 × 228 scan timing), `bg_renderer`, `obj_renderer`, `compositor` |
| `audio/` | `gba_apu` (PSG channels, Direct Sound FIFOs, mixer) and `audio_codec` (WM8731 I2C setup + I2S) |
| `sdram_controller/` | Hand-written open-row SDRAM controller and GBA-facing wrapper |
| `sdcard_loader/` | microSD SPI ROM loader and `save_writer` |
| `lcd/` | ILI9488 adapter: init sequence, double frame buffer with 2×2 upscale and TE gating, 8080 writer |
| `assembly_code/` | Hand-written ARM/Thumb test programs, the `.s → .hex → .mif` tools, and the microSD image tools (`gba_to_sdcard.py`, `sdcard_save.py`) |
| `auxiliar/` | `seg_display` (7-segment debug output) |
| `images/` | Diagrams and photos used by these READMEs |
| `gba_rev0.v` | Synthesis top level |
| `gba_rev0.sdc` | Timing constraints |
| `gba_rev0.sof` | Last compiled bitstream (2026-11-09) |

Some parts of the project live in the author's working tree but are **not published** in this
repository:

- the Quartus project files (`.qpf`/`.qsf`) and generated IP (PLL);
- the Verilator simulation harness (`simulation/`);
- the vendored `hw-test`/`gba-tests` ROMs, their converted MIFs, and the expected board screens
  (`hw-test/`);
- reference documents (`docs/`, including the button-shield design) and the thesis text.

---

## Current state (November 2026)

The integrated design **synthesizes, fits, meets timing, and runs commercial games on the
board**: Pokémon Emerald boots from the microSD card, plays with sound, and keeps its saves and
clock.

### Status by component

| Component | Status | Evidence |
|-----------|--------|----------|
| ARM7TDMI core (ARM + Thumb) | **Works on board** | All jsmolka `gba-tests` pass except `bios` (needs a cold boot); 17/17 hw-test ROMs on the board; focused CPU self-test ROMs |
| Bus arbiter/controller, open bus, BIOS protection | **Works on board** | Ten-phase `memory_system_test`; mGBA Memory 1552/1552, I/O read 130/130 |
| DMA0–3 (immediate, HBlank, VBlank, sound FIFO) | **Works on board** | hw-test DMA ROMs; mGBA DMA 1244/1244 |
| Timers TM0–TM3 (prescaler, cascade, IRQ) | **Works on board** | hw-test `start-stop`, `reload`; mGBA Timer IRQ 90/90 |
| IRQ / HALTCNT | **Works on board** | `haltcnt` 6/6 exact values, `irq-delay` 3/3 |
| Game Pak in SDRAM (WAITCNT + prefetch) | **Works on board** | mGBA Timing 1371/2020; prefetched data checked against the ROM image |
| Save emulation (SRAM, FLASH, FLASH1M) + RTC | **Works on board** | Pokémon Emerald saves and clock (2026-10-03) |
| microSD loader, saves on the card, 4-game select | **Works on board** | Loader suite 26/26, exact-top boot 4/4; board 2026-09-27 / 2026-10-05 / 2026-11-09 |
| PPU: BG modes 0–5, objects, windows, blending | **Works on board** | Every mode passes 38,400 pixels in sim; the Emerald intro matches mGBA (±1 colour step in blended areas) |
| ILI9488 LCD (double buffer, TE, matched refresh) | **Works on board** | LCD testbenches + exact-top LCD scoreboard; no tearing or stutter on the panel (2026-10-10) |
| Audio (PSG + Direct Sound, WM8731 line out) | **Works on board** | Unit testbenches + exact-top sound-DMA check; board 2026-10-05 |
| Keypad (all ten buttons) | **Works on board** | Button shield on `GPIO_1`; A/B/Start also on `KEY1`–`KEY3` |
| Synthesis / timing | Clean | Quartus 25.1std, all four corners, no negative slack, 0 unconstrained paths (build of 2026-11-09) |

Resource use of the board build (SD loader, SDRAM Game Pak): **16,734 ALMs (52 %), 302/397 M10K
blocks (76 %, 60 % of block-memory bits), 14 DSPs, 218 pins, 1 PLL.**

---

## Known limitations

- **No link cable.** Serial registers read back correctly and an internal-clock Normal-mode
  transfer completes, but no link hardware exists.
- **KEYCNT interrupts are not generated**, so a game waiting for a keypad interrupt in STOP mode
  would hang.
- **No physical cartridge interface.** Games come from the microSD card (up to 64 MiB area
  each, four per card), or from a 128 KiB on-chip image in the hw-test build.
- **The RTC has no battery.** The clock restarts at 2026-01-01 12:00 on every reset; games that
  only need a running clock (Emerald) are fine.
- **Speed is 3.1 % above real hardware** (see Clocks).
- **The VGA output is unused.** Video goes only to the ILI9488 LCD.
- **Game Pak DRQ DMA is missing.**
- **Some timings are close but not exact:** mGBA Timing 1371/2020 (mostly 1–3 cycle
  differences with prefetch on, plus multiply early-termination cycles), Timer count-up
  729/936, and one ±2-cycle DMA3 artifact in the archived `exact-timing` ROM that depends on the
  CPU clock phase at boot.
- **The PPU is not fully covered by tests.** Windows, mosaic and blending work in games but have
  no exhaustive tests.
- **Audio details:** SOUNDBIAS resolution bits are ignored, and output is sampled once per codec
  frame.
- **Some constraints need review.** A few SDC exceptions and the LCD/SD I/O delays are
  provisional until measured on the board.

---

## Top-level design notes (gba_rev0.v)

- **HALT**: a BIOS-qualified HALTCNT write stops the gated core clock. A HALT that
  originated in DMA keeps the parked CPU bus cycle for two extra inverse-clock
  recovery edges after wake. Architectural reset runs synchronously on the
  nWAIT-gated clock, so reset must never hold that clock stopped.
- **Selected master**: access size, SEQ and sign-extend controls come from the
  currently selected CPU or DMA master (`bus_arbiter`). DMA breaks the CPU
  sequential stream.
- **PPU**: drives DISPSTAT/VCOUNT, the video IRQs and VBlank/HBlank DMA starts. Its
  composed pixels feed `lcd_top` passively. The VGA pins are unused.
- **SD loader** (`USE_SDCARD_LOADER = 1`, the default, with `USE_ONCHIP_GAMEPAK = 0`): owns
  the SDRAM host port while `loader_active` and holds CPU, timers, IO registers and
  PPU in reset through `sys_nrst` until the whole ROM is in SDRAM (see
  `sdcard_loader/README.md`). `SW[1:0]` are sampled only while reset is held.
- **SDRAM refresh window for Game Pak reads**: when a Game Pak read has finished
  in SDRAM but the WAITCNT model still needs 2+ edges, no new beat can start for
  at least 8 SDRAM clocks (4 sooner for DMA, which takes `ready` directly). That
  is enough for a refresh, so the refresh no longer lands on a later access. It
  is disabled while WAITCNT prefetch is on, because there the refresh closes the
  row the zero-slack prefetch fills need next (mGBA Timing scores 1284 with it
  allowed vs 1299 without).
- **Save writer starvation**: when code loops in ROM without prefetch there are no
  idle slots, so the writer forces a take: one edge of idle port (`sv_claim`) on
  an edge with no beat in flight, no DMA and no fill, so the completed access is
  sampled first, then the writer's beat. An idle-slot-only policy starved forever.
- **Removed dead code**: commented-out bring-up clocking (`CLOCK_50` clock
  aliases, a `test_clk` divider driving a `clkctrl_cpu` block) and a commented-out
  on-chip `ewram` instance. `reg test_clk` is still declared but unused.

## Board setup

**Board:** Terasic DE1-SoC (Cyclone V `5CSEMA5F31C6`) with its on-board SDRAM and WM8731
audio codec (green line-out jack).

**LCD:** an ILI9488 480×320 panel on a 16-bit 8080 parallel bus, connected to `GPIO_0`. The
240×160 GBA frame is upscaled 2×2.

| Signal | Pins |
|--------|------|
| `DB[15:0]` | `GPIO_0[15:0]` |
| `CSX` | `GPIO_0[16]` |
| `DCX` | `GPIO_0[17]` |
| `WRX` | `GPIO_0[18]` |
| `RESET` | `GPIO_0[19]` |
| `TE` (input) | `GPIO_0[20]` |

**microSD:** a CatalexV1.0 SPI module on `GPIO_1[3:0]` (MISO/MOSI/SCK/CS = 3/2/1/0), powered
from the header's 5 V rail.

**Buttons:** a shield on `GPIO_1`: `[35:32]` Up/Left/Right/Down, `[31:26]` R/L/Select/Start/B/A,
`[25]` reset.

**Controls and debug:**

| Input/output | Function |
|--------------|----------|
| `KEY0` / shield RST | System reset (reloads the ROM and the last committed save) |
| `KEY1` / `KEY2` / `KEY3` | GBA A / B / Start (in addition to the shield) |
| `SW[1:0]` | Game 0–3 on the card, read at power-up / reset |
| `SW2` | Commit the save to the card now (0→1 flip) |
| `SW[4:3]` | Headphone/line-out volume: −60 / −47 / −33 / −20 dB |
| `SW8 = 0`, `SW[7:6]` | HEX shows CPU debug: `00` PC, `01` r0, `10` CPSR, `11` bus address; `SW5` freezes PC/LR/CPSR |
| `SW8 = 1`, `SW[7:6]` | HEX shows LCD stream counters; `SW5` shows the panel TE period |
| `LEDR0` | Audio codec configured |
| `LEDR1` / `LEDR2` | IRQ+FIQ enabled / Thumb state |
| `LEDR[6:3]` | LCD: `init_done`, panel reset seen, frame dropped, PPU ready |
| `LEDR[9:7]` | Save: unsaved changes, writing to the card, save problem |

While the loader runs, the HEX displays show its progress (KiB loaded) or an error code.

---

## Building

### Requirements

- Intel **Quartus Prime 25.1std** (Lite is enough) with Cyclone V support
- GNU Arm toolchain (`arm-none-eabi-as`, `-ld`, `-objcopy`) and Python 3, to build test images
- Optional: **Verilator** 5.x, for simulation (`simulation/gba_rev0_tb/run_*.sh`; Icarus only for the `altsyncram` equivalence check)

> **A fresh clone does not compile as-is.** The Quartus project files, the PLL IP, and the
> memory initialization files are not in this repository. You also need **your own GBA BIOS
> dump** and your own game dumps. The retail BIOS and games are copyrighted and are not
> distributed here.

### Memory images

- **BIOS** (`BIOS_INIT_FILE`): convert a 16 KiB BIOS dump with
  `python3 assembly_code/bios_to_mif.py`. Alternatively, build one of the synthetic test BIOSes
  from `assembly_code/`:
  ```bash
  cd assembly_code
  ./asm_to_hex.sh memory_system_test.s
  python3 hex_to_mif.py memory_system_test.hex
  ```
- **Games (default build)**: build a card image with
  `python3 assembly_code/gba_to_sdcard.py game.gba --game N` and write it with the `dd`
  command it prints. See [`sdcard_loader/README.md`](sdcard_loader/README.md).
- **On-chip Game Pak** (`USE_ONCHIP_GAMEPAK = 1`, `USE_SDCARD_LOADER = 0`): convert a `.gba`
  image of at most 128 KiB with `python3 assembly_code/gba_to_mif.py` and point
  `GAMEPAK_INIT_FILE` at it. This is the profile used by the hw-test ROMs.

### Compile and program

From the Quartus project directory:

```bash
quartus_sh --flow compile gba_rev0
quartus_pgm -m jtag -o "p;gba_rev0.sof"
```

After any PLL change, check the PLL section of the fitter report: Quartus may silently pick a
different VCO. If setup fails on the CPU-decoder → SDRAM-command path after an RTL change, try
another fitter seed before touching RTL.

After programming, insert the card and press `KEY0`. The loader shows its progress on HEX, the
BIOS boot logo plays, then the game runs.

---

## Verification approach

Every claim in this project states which kind of evidence backs it:

1. **Syntax/elaboration:** Verilator lint (`verilator --lint-only …`).
2. **Functional RTL simulation:** Verilator runs the **exact synthesis top**, with testbench
   models for the PLL, SDRAM, microSD card and Intel's `altsyncram`, the retail BIOS, and the
   real hw-test, jsmolka and mGBA ROMs. These checks self-check pass markers, CPU-cycle counts,
   and full PPU frames pixel by pixel. Focused testbenches cover the LCD adapter, the SD loader,
   save write-back, FLASH/RTC emulation and the APU. NanoBoyAdvance is the frame-timing
   reference for commercial games.
3. **Synthesis/STA:** Quartus fit and TimeQuest analysis across all four corners.
4. **Board:** the DE1-SoC with the LCD, checked against the expected screens of each hw-test ROM
   and by playing games.

---

## Roadmap

- [x] ARM7TDMI core, bus, DMA, timers, IRQ/HALT
- [x] PPU (BG modes 0–5, objects, windows, blending)
- [x] ILI9488 LCD output, tear-free and stutter-free
- [x] All hw-test ROMs passing on the board
- [x] microSD ROM loader, with saves written back to the card and four games per card
- [x] Save chips (SRAM, FLASH, FLASH1M) and the cartridge RTC
- [x] Full keypad on a button shield
- [x] Sound (PSG channels + Direct Sound FIFOs) on the WM8731 line out
- [x] Commercial games (Pokémon Emerald)
- [ ] KEYCNT keypad interrupt
- [ ] Close the remaining mGBA Timing / Timer count-up differences
- [ ] Measure the LCD and SD I/O timing on the board and finalize the SDC

---

## Credits

- **Test ROMs:** [nba-emu/hw-test](https://codeberg.org/nba-emu/hw-test) by fleroviux, BSD 3-Clause;
  [jsmolka/gba-tests](https://github.com/jsmolka/gba-tests); the mGBA test suite.
  They are used unmodified for verification and are not redistributed here.
- **Reference emulators:** NanoBoyAdvance and mGBA.
- **Original GBA diagram:** Rodrigo Copetti, [copetti.org](https://www.copetti.org/writings/consoles/game-boy-advance/).
- **References:** ARM7TDMI Data Sheet (ARM DDI 0029E), GBATEK, CowBite spec, Terasic DE1-SoC
  manual, ILI9488 and WM8731 datasheets, SD Physical Layer Simplified Specification.

## License

To be defined.
