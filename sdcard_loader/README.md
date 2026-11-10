# microSD ROM loader (`code/sdcard_loader/`)

Boot-time loader that reads a GBA ROM from a raw-sector microSD card over **SPI** and
writes it into the SDRAM Game Pak aperture, then hands the bus to the CPU. It also
restores the game's save from the card, and `save_writer.v` commits it back to the card
while the game runs (see [Saves on the card](#saves-on-the-card-2026-10-03)).

Design decisions, in brief:
- **External module, not the board socket.** The DE1-SoC microSD socket is wired to the
  HPS only, so an external CatalexV1.0 module is used (see Wiring).
- **SPI mode.** Same throughput as 1-bit SD-bus mode at the same clock, far less logic, and
  no CRC hardware (only CMD0/CMD8 need CRCs, and those are constants). Cost: SPI support is
  optional in the SD spec, so keep a second, older card for bring-up.
- **Raw sectors, no filesystem.** A descriptor sector gives the ROM length; a fixed LBA
  region holds the saves without any filesystem metadata to update.
- **No GPL code.** Written from the SD Physical Layer Simplified Specification.
  `code/docs/FPGA-SDcard-Reader/` and `code/docs/sdspi/` are GPLv3 reference material:
  gitignored, never to be copied into `code/`.

> **Status (2026-11-09): working on the board** (the SD build is the top's default:
> `USE_ONCHIP_GAMEPAK=0`, `USE_SDCARD_LOADER=1`). Board-confirmed: ROM loading (2026-09-27),
> save restore/commit (2026-10-05), four-game select on `SW[1:0]` and the first-save-after-restore
> fix (2026-11-09). Simulation (Verilator):
> - loader suite 26/26;
> - exact-top boot 4/4 (integration mutation-tested, including game 3 via `SW[1:0]`);
> - a full 16 MiB Pokemon Emerald load: every halfword matches;
> - FLASH1M save emulation and save round trips (see below).
>
> The current board build (2026-11-09) fits at 52 % ALMs and meets timing in all four
> corners with no negative slack.

![microSD boot loading and save write-back](../images/sd.png)

---

## Modules

All original Verilog-2001 (`` `timescale 1ns/1ps ``). Dependency order is bottom-up:
`sd_spi_phy` ← `sd_spi_cmd` ← `sd_spi_ctrl` ← `rom_loader`.

| File | Role |
| --- | --- |
| `sd_spi_phy.v` | SPI mode-0 byte transceiver. One byte per `start` pulse, MSB first. Two-rate clock divider (`fast` selects init vs data). Never drives CS. |
| `sd_spi_cmd.v` | One 6-byte command + response. Frames `{01,idx}`+arg+CRC, polls Ncr bytes for R1, reads 0 or 4 trailing bytes (R1 vs R3/R7), raises `timeout` if no R1. |
| `sd_spi_ctrl.v` | Card init FSM (CMD0/8/55+41/58, captures CCS), block reader (CMD17 single / CMD18+CMD12 multi) **and** block writer (CMD24 / CMD25 + stop token, data response and busy poll). Owns the PHY, muxes it between the command layer and its own raw byte transfers. |
| `rom_loader.v` | Top. Reads + validates the descriptor sector, latches the ROM length, assembles byte pairs into little-endian halfwords, drives the SDRAM host port, discards the final sector tail, pads an odd length, asserts `loader_done` — or stops with `loader_error` + a code. |
| `save_writer.v` | Commits Cart RAM back to the card's save region (A/B slots, data then header) after a quiet period or on SW[2]; reads SDRAM in idle port slots, with a forced take when starved. |

### Layering note

Card init, block reading and block writing (CMD24/CMD25) are one FSM in `sd_spi_ctrl.v`,
because splitting them would only add handshakes around the shared PHY. `sd_spi_phy` and
`sd_spi_cmd` stay standalone. After the load, `rom_loader` keeps the card initialized and
lends its write port (`sw_*`, guarded to the save region) to `save_writer`.

### `rom_loader` interface

```
clk, rst_n                          in    system clock / active-low reset
game_sel[1:0]                       in    game area 0-3 (stable while rst_n is high)
sd_cs_n, sd_sclk, sd_mosi           out   card pins  (mode-0 SPI)
sd_miso                             in    card pin   (sampled directly — see below)

sdram_addr[27:0], sdram_wdata[31:0] out   SDRAM host port, muxed into
sdram_wr_en                         out     sdram_controller_top by the parent
sdram_busy                          in    completion (level, clock_n domain)

loader_active                       out   1 while the loader owns SDRAM; parent holds CPU
loader_done                         out   1 = ROM in SDRAM, safe to release the CPU
loader_error                        out   1 = stopped; CPU must stay in reset
error_code[3:0]                     out   1 INIT 2 DESCRD 3 MAGIC 4 LENGTH 5 ROMRD 6 OVERRUN
                                            7 CHECKSUM
rom_length[31:0]                    out   valid from loader_done onward
save_flash1m                        out   ROM carries "FLASH1M_V"; valid from loader_done
save_flash512                       out   ROM carries "FLASH_V"/"FLASH512_V"
save_none                           out   no supported save signature found
rtc_present                         out   ROM carries "SIIRTC_V" (cartridge RTC); valid from loader_done
save_en, save_warn                  out   save region usable / a save could not be restored
save_lba, save_slot, save_seq       out   region start, slot and seq the next commit uses
rom_sum_out                         out   descriptor rom_sum (bound into save headers)
sw_start, sw_lba, sw_blocks         in    card write request from save_writer (guarded:
sw_busy, sw_done, sw_error          out     refused outside the save region -> sw_error)
sw_in_ready / sw_in_valid, sw_in_byte     write data, valid/ready handshake
```

Key contract points:
- **Byte order** follows `code/assembly_code/gba_to_mif.py`: first byte of a pair = low
  half of the halfword. A swap produces no error anywhere, so the TB pins every halfword.
- **`sd_miso` is sampled directly, NOT through a synchroniser.** It is source-synchronous
  to the SCLK this module generates; a two-flop stage delays it by exactly one bit at
  `DIV_FAST=0` and corrupts every byte. This is an `.sdc` input-delay matter, not a CDC.
- **SDRAM handshake:** present addr/data/wr_en, hold them stable, sample `sdram_busy` from
  the *next* cycle, advance only when it is low; `sdram_wr_en` stays high between beats.

### Parameters worth knowing

| Parameter | Default | Meaning |
| --- | --- | --- |
| `DIV_INIT` | 21 | init SCLK = clk / (2·(DIV+1)); 21 → ~393 kHz at 17.30 MHz (spec ≤400 kHz) |
| `DIV_FAST` | 0 | data SCLK = clk/2 → 8.65 MHz at 17.30 MHz |
| `PWRUP_CYCLES` | 0xFFFF | power-on settle before CMD0 (drop this for simulation) |
| `DESC_LBA` | 2048 | descriptor sector; ROM starts at `DESC_LBA+1` |
| `PAK_BASE` | 0x8000000 | GBA Game Pak base |
| `MAX_ROM` | 0x2000000 | 32 MiB, the GBA maximum |
| `CART_BASE` | 0xE000000 | Cart RAM aperture used for SRAM/flash initialization |
| `FILL_HALFWORDS` | 0x20000 | tag halfwords zeroed (128 KiB flash, one byte per halfword) |
| `GAME_STRIDE` | 0x20000 | sectors per game area (64 MiB); game N's descriptor is at `DESC_LBA + N*GAME_STRIDE` |

---

## Card layout (raw sectors, no filesystem)

The card holds up to **four games** (2026-11-09). `SW[1:0]` picks one; the top samples
the switches only while the board reset is asserted (power-up, `KEY[0]`, shield RST),
so to change games set the switches and press reset. Game N occupies a 64 MiB area:

```
base = 2048 + N * 0x20000          (N = SW[1:0]: 2048, 133120, 264192, 395264)
base           descriptor:  "GBAR" | rom_length_bytes(LE,4) | save_lba(LE,4) | rom_sum(LE,4) | ...
base+1..       ROM image, contiguous
save_lba..     save region (514 sectors), must end inside the game's area
```

Game 0 is the original single-game layout, so old cards still boot with `SW[1:0] = 00`.
An empty slot fails like a bad card (`E3`, wrong magic): pick another game and reset.
`save_lba` is an absolute LBA; saves are enabled only if the region starts after the ROM
and ends before the next game's area, so one game's commits cannot reach another game.

`rom_sum` is the 32-bit sum of the ROM halfwords as written to SDRAM. SPI mode never
checks data CRCs, so the loader verifies this sum and refuses to boot on a mismatch (`E7`).

`save_lba` (written by `gba_to_sdcard.py` as the first sector after the ROM) starts the
save region:

```
save_lba            slot A header   "GBSV" | type | size | seq | data_sum | rom_sum   (LE32 each)
save_lba+1..+256    slot A data     raw .sav (SRAM 32 KiB / FLASH512 64 KiB / FLASH1M 128 KiB)
save_lba+257        slot B header
save_lba+258..+513  slot B data
```

type 1 SRAM, 2 FLASH512, 3 FLASH1M; `data_sum` is the 32-bit sum of the save's
little-endian halfwords; `rom_sum` binds the save to this ROM.

---

## Wiring: CatalexV1.0 module → `GPIO_1[3:0]`

Module header, top to bottom as silkscreened on the board:

| Module pin | Connects to | `GPIO_1` bit | Header pin (JP2, standard layout) | QSF package pin | Direction |
| --- | --- | --- | --- | --- | --- |
| `GND`  | header GND | — | 12 | — | — |
| `VCC`  | **header 5 V (`VCC5`)** | — | 11 | — | power |
| `MISO` | `sd_miso` | `GPIO_1[3]` | 4 | `PIN_AC23` | in |
| `MOSI` | `sd_mosi` | `GPIO_1[2]` | 3 | `PIN_AB21` | out |
| `SCK`  | `sd_sclk` | `GPIO_1[1]` | 2 | `PIN_AA21` | out |
| `CS`   | `sd_cs_n` | `GPIO_1[0]` | 1 | `PIN_AB17` | out |

**Why `GPIO_1`:** the loader first used `GPIO_0[35:32]`, but that header's jumper harness
also carries the LCD bus, whose toggling already caused spurious LCD strobes. A spurious SCK
edge corrupts every SD command. On the board the card never answered CMD0 there (`E1 0000`),
so the SD lines moved to their own header. `GPIO_1[35:32]` is the D-pad; `GPIO_1[3:0]`
already had location and `3.3-V LVTTL` assignments, so no new pin assignments were needed.
Confirm the header pin numbers against the manual's header figure before wiring.

- **Power `VCC` from 5 V, not 3.3 V.** The module's AMS1117-3.3 LDO has ~1.1 V dropout: from
  3.3 V the card gets ~2.2 V, below the SD minimum, and never initialises — which looks
  exactly like broken RTL. `GPIO_*` indices are not header pin numbers; take the 5 V and GND
  positions from the DE1-SoC manual's header figure, as for the LCD harness.
- **Logic is 3.3 V end to end.** The onboard 74VHC125 buffer runs from the regulated 3.3 V;
  the FPGA's 3.3 V LVTTL is a valid HIGH at its inputs and MISO returns at 3.3 V. The
  No external level shifting. **MISO has no pull-up at the header** (found on the board:
  it reads 0 V with CS high, since the module tri-states its MISO buffer then), so the QSF
  enables the FPGA's weak pull-up on `GPIO_1[3]`; without it a silent card reads `0x00`.
- **SCLK ceiling is the MISO round trip, not the clock source.** In mode 0 the card
  changes MISO after it sees SCLK fall, and the PHY samples on the `clk` edge that raises
  SCLK, half a period after the FPGA drove the fall. The loop is: FPGA pad → header series
  resistor → 74VHC125 → card output delay (up to ~14 ns at default speed) → 74VHC125 →
  resistor → FPGA pad. Roughly 30–35 ns worst case, so the half-period must exceed that:
  about 14 MHz at most. The loader runs at 8.5 MHz (58.8 ns half-period, ~25 ns margin).
  17 MHz is marginal and 25 MHz would not close. These are estimates; the direction holds.
- If 8.5 MHz SCLK proves unreliable on the flying leads, drop `DIV_FAST` to 1 (4.25 MHz)
  before suspecting the protocol. The QSF gives `GPIO_1[2:0]` the same slow slew
  and 8 mA drive as the LCD strobes on this harness, where fast edges caused spurious
  strobes.

---

## Building and booting from the card

### How the top integrates it

`gba_rev0.v` instantiates `rom_loader` only when `USE_SDCARD_LOADER = 1` **and**
`USE_ONCHIP_GAMEPAK = 0`. It defaults to off, so every existing build and regression is
unchanged (with it off, `loader_done` is the constant 1 and every path below reduces to its
original form).

- **CPU held in reset during the load.** `sys_nrst = nrst && loader_done` resets the CPU,
  timers, IO registers, PPU and the CPU-side state in the top. The SDRAM controller, LCD
  stack, input synchronizers and debug monitors stay on the raw board reset `nrst`. `dma.v`
  has no reset; its enables live in `io_registers`, so it stays idle for free.
- **`nWAIT` forced high while `loader_active`.** The core clock is `MCLK && nWAIT` and it
  resets synchronously, so it must keep clocking while held in reset.
- **SDRAM host-port mux.** The loader drives `addr`, `wr_data`, `wr_en`, `MAS` (halfword)
  and `sign_extend` while `loader_active`; CPU/DMA reads are blocked from the port.
- **HEX shows the loader until the ROM is in SDRAM**: `HEX5` = `A` while loading or `E` on
  failure, `HEX4` = error code (1 init, 2 descriptor read, 3 magic, 4 length, 5 ROM read,
  6 overrun, 7 checksum), `HEX3:0` = KiB loaded. After `loader_done` HEX returns to its normal
  `SW[8]`/`SW[7:6]` views. On failure the CPU stays in reset for good.
- **KEY[0] reloads the ROM**, since the loader is on the board reset.

### Build the SD bitstream

Add to `gba_rev0.qsf` (or change the two defaults at the top of `gba_rev0.v`):

```
set_parameter -name USE_ONCHIP_GAMEPAK 0
set_parameter -name USE_SDCARD_LOADER 1
```

The retail BIOS (`BIOS_INIT_FILE` default) is kept: it validates the cartridge header, so
a real game must have a correct header checksum. `gba_to_sdcard.py` warns when it doesn't.

### Write the card

```sh
python3 code/assembly_code/gba_to_sdcard.py --game 1 game.gba game.img
sudo dd if=game.img of=/dev/sdX bs=512 seek=133120 conv=fsync   # check sdX with lsblk first
```

`--game N` (0-3, default 0) places the image in game N's area; the script prints the exact
`seek=` and the `SW[1:0]` setting. Writing one game never touches the others.

The script only builds the image (descriptor sector + ROM, sector-padded) and prints the
`dd` command; it never writes a device. The card will look unformatted to a PC afterwards.

---

## Save types (2026-09-28)

The SD loader scans ROM bytes for save-library signatures. `FLASH1M_V` selects
128 KiB flash, `FLASH_V`/`FLASH512_V` selects 64 KiB flash, and `SRAM_V`/`SRAM_F_V`
selects 32 KiB SRAM. FLASH1M takes precedence over FLASH512, which takes precedence
over SRAM. An untagged ROM gets absent-save behavior: reads return `0xFF` and writes
are discarded. EEPROM is not implemented.

The same scan sets `rtc_present` for the Seiko RTC library tag `SIIRTC_V`, which
enables the Game Pak GPIO/RTC emulation (`code/memory/cart_rtc.v`) at 0x080000C4.

- **SRAM:** mirrors every 32 KiB, including the `0x0F` aperture. After the ROM
  checksum passes, the loader fills its 16,384 SDRAM halfwords with `0xFFFF`.
- **8-bit save bus:** SRAM and flash wide loads repeat the addressed byte; wide
  stores write only the byte selected by the low address bits. Signed loads
  extend the resulting byte or repeated halfword.
- **Flash:** FLASH1M uses Macronix ID `C2 09`; FLASH512 uses `C2 1C`. Both support
  ID mode, byte program, 4 KiB sector erase and chip erase. FLASH1M additionally
  supports `B0` bank switching; FLASH512 ignores that command and has one bank.
  Each flash byte occupies one SDRAM halfword `{tag, data}`. The loader clears
  131,072 or 65,536 halfwords before releasing the CPU, so blank flash reads `0xFF`.
  Erase increments the sector generation counter without extra SDRAM writes.
- **Build profiles:** without the loader, the top retains writable SRAM for the
  synthetic BIOS/on-chip test profile; that profile must seed its own storage.
  `FORCE_FLASH1M` remains available for simulations that preload SDRAM and its
  flash tag storage themselves.
- **Limits:** flash retains the existing simplified program/erase model. A byte
  last programmed exactly 255 erases of its sector ago can reappear after the
  8-bit generation counter wraps. Saves persist on the card (next section).

## Saves on the card (2026-10-03)

**Restore (boot, `rom_loader.v`).** Once the ROM checksum passes and the save type is
known, the loader reads both slot headers. A header is valid when its magic, type, size
and `rom_sum` all match. The loader streams the valid slot with the highest `seq` into Cart
RAM: SRAM as byte pairs, flash as `{tag 1, byte}` per halfword. `cart_flash`'s counters
reset to 1, so every byte reads back as programmed and erased bytes come back as `0xFF`.
It then checks `data_sum`. On a mismatch it tries the other slot, then falls back to the
blank fill. **A save problem never blocks the boot:** it raises `save_warn` (LEDR[9]), and
a card read error also turns saves off for the session. Saves are only enabled when
`save_lba` starts after the ROM image.

**Commit (`save_writer.v`, while the game runs).** `cart_flash.save_change` toggles on
every accepted SRAM write, flash program, and sector or chip erase. A commit starts after
`SAVE_QUIET_CYCLES` (top parameter, default 17,000,000 ≈ 1 s) with no change, or on a
rising edge of **SW[2]** (which commits even when nothing changed; it was SW[1] before 2026-11-09). The writer:
1. reads Cart RAM one halfword at a time and translates flash through
   `tag == gen[sector] ? data : 0xFF` (`cart_flash.gen_out`);
2. writes the raw image with CMD25 into the data sectors of the slot *not* holding the
   newest save;
3. writes that slot's header with `seq + 1` with CMD24, **last**, so a cut mid-write
   leaves the previous save as the newest valid one.

A change during the data phase marks the snapshot torn: the header is not written, the
save stays dirty, and the next quiet period retries. A card error, or a write the loader's
guard refuses, stops further commits until KEY[0] (LEDR[9]). The game is unaffected.

**SDRAM sharing.** The writer reads through the single host port, gated so that every
existing path is unchanged while no commit runs (`sv_want`/`sv_claim`/`sv_own` are 0):
- `sv_want` blocks new prefetch fills.
- A read starts on an edge with no foreground request and no fill on the port. It owns
  the port (`sv_own`) until `busy` falls. A foreground request arriving meanwhile waits on
  `busy_fg`, as for a prefetch fill. A started beat is never withdrawn.
- *Forced take:* code looping in Game Pak ROM without prefetch keeps a request on the
  port every cycle; the first exact-top run starved the writer completely. After 64
  starved edges, on an edge with no beat in flight, no DMA and no fill (`force_ok`), the
  writer holds the port idle for one edge (`sv_claim`), then starts its beat.
- The idle edge exists because the wrapper re-latches size/lane/sign at a beat start, and
  doing that before the CPU sampled the access completing at that edge would reformat its
  data. An access not yet accepted simply runs again.
- The writer runs only during a commit: about 0.15 s (SRAM) to about 0.6 s (FLASH1M,
  starved) on a 17 MHz CPU, slowing a busy game slightly meanwhile.

**User contract.**
- LEDR[7] = unsaved changes; LEDR[8] = writing to the card; LEDR[9] = save problem.
  These replace the LCD activity blinks in the SD build.
- **KEY[0] reloads the ROM and the last committed save.** Wait for LEDR[7] and LEDR[8]
  to go off before pressing it or cutting power.

**Host tools** (`code/assembly_code/`):
- `gba_to_sdcard.py game.gba game.img` leaves the save region out of the image, so
  re-writing the same ROM keeps the save already on the card.
- `--save game.sav` imports an emulator save: slot A seq 1 plus an empty slot B header,
  so no older save overrides the import.
- `sdcard_save.py extract dump.img game.sav` pulls the newest valid save out of a
  `dd skip=2048` dump; `gba_to_sdcard.py` prints the matching `dd` command.
- The `.sav` format is the standard raw image (mGBA / NanoBoyAdvance).

## Design notes (moved from source comments)

- **Byte order** (`rom_loader.v`): the first byte of each pair is the low half of
  the halfword, exactly as in `assembly_code/gba_to_mif.py`. A swap raises no
  error anywhere, so `tb_rom_loader.v` pins it.
- **SDRAM write handshake** (`rom_loader.v`): `sdram_wr_en` stays high between
  halfwords, because the wrapper computes `busy = access && ...` and dropping
  `wr_en` makes `busy` fall spuriously. The address change is what launches the
  next beat. `sdram_busy` is sampled only from the cycle after the request.
- **FLASH1M blank fill**: when "FLASH1M_V" is found and the checksum passes, the
  loader zero-fills the 128 Ki-halfword tag region of Cart RAM. Tag 0 never
  matches a generation counter, so the emulated chip starts blank.
- **Failure policy**: any ROM-path failure stops with `loader_error` plus a code
  and never asserts `loader_done`. It must be impossible to release the CPU into
  stale SDRAM.
- **Structure** (`sd_spi_ctrl.v`): init, block read and block write are one FSM,
  because splitting them would only add handshakes around the shared PHY.

## Testbenches

Save tests: `tb_save_roundtrip.v` (in `run_sdcard_loader.sh`, 6 cases) runs `rom_loader` +
`save_writer` + the card model against a mock port that is busy at random. It covers a
blank boot, a commit to A, a torn snapshot and its retry into B, a reset restoring B,
corrupt B falling back to A, nothing valid falling back to blank, and the guard (below /
past the region). Per save type, CCS=0, saves disabled, a card rejecting writes, and a
port never free (forced takes only). It was mutation-tested: no tag translation, a torn
snapshot committed, no guard, restore tag 0, no sum check, no newest-slot pick, and no
claim edge are each caught. Exact top: `save_persist_test.s` / `save_persist_sram_test.s`
in `run_rom_selftests.sh` (`+SAVE_PERSIST`) write a pattern, wait for the commit, press
KEY[0] and verify the restored save. `tb_sdcard_rom_load +CARD_DUMP=<file>` writes the
card for `sdcard_save.py`; the extract → `--save` import round trip was checked once by
hand (0 of 131,072 bytes differ, then phase 2 passes from the imported image).

Live in `code/simulation/gba_rev0_tb/` (that tree is gitignored, per project convention).
Every runner uses **Verilator** (`verilator --binary --timing`, via the shared
`vl_common.sh`), like the rest of the project's regressions. Each case with different
parameters is its own build (`-G` on the testbench top).

| File | What it checks |
| --- | --- |
| `tb_sd_spi_phy.v` | Loopback (MISO tied to MOSI): bit order, rx capture point, exactly 8 SCLK edges/byte. The cheapest place to catch an off-by-one. |
| `sd_card_model.v` | Behavioural SPI card, original from the SD spec (not the GPL/MIT references). Adversarial latency knobs (`NCR_BYTES`, `ACMD41_NAKS`, `TOKEN_DELAY`, `STOP_BUSY`) + self-checks (unknown command, out-of-range LBA, CS-mid-block). |
| `tb_rom_loader.v` | End-to-end through a mock SDRAM port that reproduces `sdram_controller_top`'s `busy`/`new_beat` semantics with a pseudo-random refresh stall. Verifies every halfword, address, the odd-length pad, tail discard, and the error paths. Parameterised: `CCS_MODE`, `ROM_LEN`, `CORRUPT`, latency knobs. |
| `tb_rom_loader_sdram.sv` | Integration against the **real** `sdram_controller_top` + `sdram_tb_model` + real PLL model. Loads, then reads the ROM back **through the wrapper**; confirms PAK-bank commands and zero protocol errors. This is what closes the "validated against the real wrapper" gap. |
| `tb_sdcard_boot.sv` (`run_sdcard_boot.sh`) | **Exact-top boot**: the real `gba_rev0` with the SD profile, fast-boot retail BIOS, card on `GPIO_1[3:0]`. Checks every cycle of the load that the CPU is held in reset, `nWAIT` is high, no CPU write occurs and no CPU read reaches SDRAM, and HEX shows `A`; then that the first CPU fetch is the reset vector and that `sdcard_boot_test.s`, running from SDRAM, produces the expected checksum. A corrupt card must show `E3` and keep the CPU in reset. |
| `tb_cart_flash.sv` (`run_cart_flash.sh`) | `cart_flash.v` in front of the real `sdram_controller_top` + `sdram_tb_model`, with a bus model that follows the top's `nWAIT` acceptance rule. Covers SRAM passthrough and mirroring; FLASH1M ID, stray writes swallowed, program (exactly one SDRAM write, even with idle cycles after `A0`), byte/half/word and signed loads, banks, sector and chip erase, and 300 erases wrapping the counter. Mutation-tested (writes leaking to SDRAM, counter reaching 0, state advancing without acceptance). |
| `tb_sdcard_rom_load.sv` (`run_sdcard_rom_load.sh`) | Exact top booting a real card image through the loader, with the full 64 MiB SDRAM model. Compares every PAK halfword with the `.gba`, then traces the boot. Options: `PRELOAD=1`, `FORCE_FLASH1M=1`, `BIOS=<mif>`, `+FLASH_ID=`, `+CART_GARBAGE`, `+IDLE_PC=`; stops early on the test ROM's IWRAM result marker. |
| `flash1m_test.s` | Self-checking FLASH1M ROM that carries the `"FLASH1M_V103"` tag, so the loader's own detection enables flash mode. 34 checks through the real CPU: ID, blank chip, program, loads, stray write, banks, sector and chip erase, plus cases ported from jsmolka `save/flash.asm` (mirrors, STRH/STR lane, 4 KiB fill then erase). With `+CART_GARBAGE` it passes only if the loader's fill ran. |
| `sdcard_boot_test.s`, `build_sdcard_boot.py` | The boot test's Game Pak program (checksums a 3 KiB multi-sector table with word, byte and halfword loads; the last halfword reads the loader's `0xFF` odd-length pad) and its helper (table, expected checksum, card-model hex). The card image is built by the real `gba_to_sdcard.py`. |

### Exact-top boot test

```sh
code/simulation/gba_rev0_tb/run_sdcard_boot.sh
```

Four cases: boot from the card (`[PASS] booted from microSD …`); the same ROM written as
game 3 (`--game 3`) and selected with `SW[1:0] = 11`; a corrupt card, which
must show `E3` and keep the CPU in reset; and no card answering at all (MISO only pulled
up), which must show `E1 00FF` after the CMD0 retries run out. The no-card case runs about
3.3 M cycles; the whole runner takes about 30 s.

### Run everything

```sh
code/simulation/gba_rev0_tb/run_sdcard_loader.sh
```

Thirteen cases (25 with the save cases and a `GAME_SEL=3` descriptor-offset case): PHY loopback; load with CCS=1 and CCS=0; min and max card latency; a
sector-aligned length; a single-sector ROM; two corrupt-descriptor cases (wrong magic,
zero length) that must stop **without** asserting `loader_done`; a flipped ROM byte that
must raise `ERR_CHECKSUM`; an "SDRAM outpaced by
feed" case that must raise `ERR_OVERRUN`; and two integration cases that round-trip the ROM
through the real `sdram_controller_top`. Exit status is non-zero if any case fails.

### Run one case by hand

```sh
cd code
verilator --binary --timing -Wno-fatal -Wno-lint -Wno-style -Wno-TIMESCALEMOD \
    --top-module tb_rom_loader -Mdir /tmp/rl -o sim \
    -GCCS_MODE=0 -GROM_LEN=4194304 \
    sdcard_loader/sd_spi_phy.v sdcard_loader/sd_spi_cmd.v \
    sdcard_loader/sd_spi_ctrl.v sdcard_loader/rom_loader.v \
    simulation/gba_rev0_tb/sd_card_model.v simulation/gba_rev0_tb/tb_rom_loader.v
/tmp/rl/sim        # byte addressing, a 4 MiB ROM
```

A pass prints `tb_rom_loader: PASS (<N> halfwords verified)`. **An exit code of zero is not
a pass** — grep for the `PASS` marker, as the runner does.

### Coverage — and its limits

Functional simulation only — no synthesis, timing, or board coverage. The suite was
**mutation-tested**: breaking the byte order, tail discard, odd-length pad, address stride,
descriptor endianness, magic check, busy-wait, or `wr_en` stability each makes it fail — a
suite that cannot fail proves nothing.

**Now also covered:** the loader against the *real* `sdram_controller_top`
(`tb_rom_loader_sdram.sv`) — write then read-back through the wrapper, both CCS modes, with
faithful PLL clock phases. The `new_beat` handshake reading is validated; the mock was not
optimistic.

`ERR_OVERRUN` is now tested via an "SDRAM outpaced by feed" case that slows the mock SDRAM
below the byte rate (unreachable at real timing, where SD is ~8× slower than a write).

**Board bug found 2026-09-27 (fixed):** `sd_spi_cmd` stopped after the 4 argument bytes,
so the CRC byte was never sent; a real card saw CMD0 with CRC `0xFF`, ignored it, and
never entered SPI mode (HEX `E1 0000` on every card). Every simulation still passed, because
the card model — written by the same author — took the first poll byte as byte 6 and never
checked the CRC. The model now checks the CRC on CMD0/CMD8 and the stop bit on every
command, and the old code fails against it exactly as it failed on the board.

**The top-level integration is covered by `tb_sdcard_boot.sv`**, and was mutation-tested by
reverting each coupling in a copy of `gba_rev0.v`: the CPU core back on raw `nrst`,
`sys_nrst` ignoring `loader_done`, `nWAIT` not forced, and the loader's writes not muxed to
SDRAM are each caught. Two honest caveats:
- **Without the forced `nWAIT` the boot still works in simulation**; only the test's direct
  assertion fails. The core gets enough clock between loader beats to finish its reset.
  The term is kept because it makes that guarantee unconditional over a multi-second load.
- **Blocking CPU reads from SDRAM during the load is unreachable**: a CPU held in reset only
  fetches its reset vector from the BIOS. Removing the gate is not caught. It is kept as a
  guard against a future change to how the CPU is held.

**Now also covered (Verilator, 2026-09-27):** a full 16 MiB load of Pokemon Emerald from the
exact card image. All 8,388,608 halfwords match, with 0 card and 0 SDRAM protocol errors,
followed by the retail-BIOS cold boot.

**Still not covered:** the SDRAM busy-wait in the *normal* regime (removing it still passes,
since a write always completes before the next halfword; it's defensive, load-bearing only
if `DIV_FAST` drops).

---

## Next steps

Done: handshake against the real wrapper; the image builder `gba_to_sdcard.py`; top-level
integration behind `USE_SDCARD_LOADER`; QSF sources, pin drive/slew, and provisional SDC
I/O constraints; exact-top boot test.

1. **Board bring-up.** Build the SD profile (see above), write a card, and power on. First
   check the module's `VCC` is on 5 V. Watch HEX: `A0` with a rising KiB count, then the
   game. `E3`/`E4` mean the card image is wrong; a freeze after the BIOS logo means the
   loaded bytes are wrong (bad header, byte order, or address). On `E1` (init failed)
   HEX3:2 is the command that failed and HEX1:0 the card's last R1 byte:

   | HEX | Meaning | Look at |
   | --- | --- | --- |
   | `E1 00FF` | CMD0 never answered: MISO stayed high | VCC on 5 V; CS/SCK/MOSI reaching the card; MISO wiring; card seated; a card without SPI mode |
   | `E1 00xx` (xx ≠ 01) | card answered CMD0 but not "idle" | bit timing / wiring swaps (MOSI↔MISO), noise on SCK |
   | `E1 0805` | CMD8 illegal: an old SDv1 (≤ 2 GB SDSC) card | use an SDHC card, or add SDv1 support |
   | `E1 08xx` otherwise | CMD8 echo wrong | card voltage range / signal integrity |
   | `E1 2901` | ACMD41 never left idle | card undervolted (VCC on 3.3 V gives ~2.2 V); weak supply |
   | `E1 3Axx` | CMD58 failed | rare; note the value |
   | `E7` | ROM data received differs from the descriptor's checksum | bit errors on the card link: shorten wires, or lower `DIV_FAST` to 1 (4.25 MHz). Images from before the checksum existed also fail: rebuild them with `gba_to_sdcard.py` |

   Press KEY[0] to retry after inserting or reseating the card: the loader restarts.
2. **Measure and re-derive the SDC I/O delays** on the real harness (they are marked
   PROVISIONAL), and confirm 8.5 MHz SCK is clean; fall back to `DIV_FAST = 1` if not.
3. **Saves:** implemented (see above) and working on the board (2026-10-05). Real cards'
   write latency is far above the model's (tens of ms per CMD25 busy); the busy poll
   allows about 2 s.
