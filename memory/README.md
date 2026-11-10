# memory/

CPU-visible memory regions, IO registers, timers and cartridge peripherals.
Source comments carry the local facts (latency, encodings, quirks); this file
holds the longer rationale and history that used to live in those comments.

![Bus, memory regions and clock domains](../images/mem.png)

*Where each region lives: the internal M10K regions on the inverse CPU clock, and
EWRAM, Game Pak ROM and Cart RAM in SDRAM through `sdram_controller/`.*

## Design notes

### sram.v
- Thin byte/half/word formatter around `M10K.v` (`altsyncram`, unregistered
  output), so the only read latency is the M10K's 1 clk. Size, byte lane and
  sign-extend are registered once to align with that read data.
- The older header described Quartus RAM-inference rules (single clocked block,
  generate-loop byte enables, no reset on the read register). Those applied to an
  inferred array; storage is now the explicit `altsyncram` wrapper, so they no
  longer constrain this file.
- Misaligned half/word accesses are committed to the aligned address and must not
  stall or be dropped: a stalling `ready` hung jsmolka `arm.gba` test 354.
  `misalign_fault` is kept only as an informational output.

### io_registers.v
Register set follows CowBite section 10 / `gba.h`. Fields with special semantics:

1. **Read-only, hardware-driven** — VCOUNT (0x006), KEYINPUT (0x130): writes are
   ignored, reads return the `_i` input.
2. **Mixed RO/RW** — DISPSTAT bits 0-2 (VBlank/HBlank/VCount match) and
   SOUNDCNT_X bits 0-3 (channel status): writes affect writable bits, reads splice
   in the hardware bits.
3. **IF (write-1-to-clear)** — `irq_request_i` pulses set bits, CPU 1-bits clear
   them; hardware set wins a same-cycle collision.
4. **Sound 0x060-0x0A7** — owned by `gba_apu`, which snoops writes; reads of
   0x060-0x09F come from `sound_rdata_i` (latched by the APU on the same `rden`
   edge) and are still masked here. FIFO_A/FIFO_B have no storage: writes drive
   `fifo_*_we_o`/`fifo_*_data_o` for the sound-DMA path.
5. **Misalignment** — half/word accesses with low address bits set go to the
   aligned register; `misalign_fault` is informational and does not gate `we`
   (the old header claimed it did). Stalling broke the mGBA suite and jsmolka
   `arm.gba`.
6. **Affine reference reload** — writing either half of BG2X/BG2Y/BG3X/BG3Y emits
   a one-cycle `write_aff_*_o` pulse so the PPU reloads its internal reference.
7. **System control** — POSTFLG/HALTCNT respond only while the last accepted CPU
   opcode came from BIOS (this also covers DMA started while BIOS owns the stalled
   bus). POSTFLG is sticky until reset; HALTCNT (upper byte of 0x300) emits a
   strobe. The internal-memory-control word at 0x800 is mirrored every 64 KiB;
   only 12 address bits reach the module so 0x800 cannot alias DISPCNT.
8. **Timers and DMA completion** — TM0-TM3 storage lives in `gba_timers`; live
   count/control are spliced into reads. DMA_END pulses clear the CNT_H enable bit
   as internal processing (no external bus write); the hardware clear wins over a
   coincident software write.
9. **IE/IME timing** — writes commit one inverse-clock edge after acceptance (like
   timer controls), so an IRQ raised on the bus-write edge still sees the old
   enables.
10. **Serial** — with no link partner only internal-clock Normal mode completes.
    The IRQ fires 6 clk after the last bit; that fixed latency was fitted to the
    mGBA suite's hardware SIO timing table, whose IRQ path the timer tests also
    match. SIODATA32 reads back only in Normal-32 mode, SIODATA8 reads 0 in UART
    mode, RCNT SC/SD/SI/SO bits read per mode, JOYCNT flags never set, JOY_RECV/
    TRANS read 0.
11. **Read-back masks** — `{open bus, zero, readable-bit mask}` per halfword, from
    GBATEK, the mGBA suite I/O read table and NanoBoyAdvance.

### pak_prefetch.v
Timing follows NanoBoyAdvance's prefetch unit (`bus/timing.cc`):
- An opcode fetch from ROM that misses stops the unit; when that access completes
  the unit restarts at the next opcode (count 0) and fetches back to back, each
  taking one sequential access (duty = 1+S for Thumb halfwords, 2*(1+S) for ARM
  words), until the buffer holds 8 halfwords.
- Filling continues every cycle (buffer hits, internal cycles, other regions). A
  ROM data access, a DMA ROM access or an opcode miss stops it.
- Fetching the buffer head takes one cycle (no wait states); fetching the opcode
  currently in flight waits for the rest of that fetch.
- NanoBoyAdvance's one-cycle stop penalty is not modelled.
- The SDRAM read-ahead fetches the 8-halfword window from the head, one beat at a
  time. A served access whose data has not arrived waits for it, so timing can
  only be slow, never fast. Fill data from a stopped stream is discarded
  (`fill_stale`).
- Restart with duty 2 (Thumb, S=1): the missed opcode's foreground beat completes
  on the restart edge (no fill can be on the port while a foreground request
  waits) and a beat takes two CPU cycles, the same as the countdown. Waiting one
  more edge made the next opcode one cycle late after every miss. Longer duties
  have a cycle of slack, and leaving the port free there lets a data access
  follow the miss immediately (mGBA Timing ROM loads).
- Consumed slots are freed after the fill write in the same edge, so a halfword
  consumed through the bypass on its completing edge does not leave a stale
  valid slot.

### gamepak_rom.v
GBATEK timing as implemented:
- WAITCNT first access 4/3/2/8 waitstates; second access WS0=2/1, WS1=4/1,
  WS2=8/1.
- Each 16-bit transfer is one base cycle plus its waitstates; a 32-bit transfer
  is two 16-bit transfers, the second normally sequential.
- The first transfer at every 128 KiB boundary is non-sequential: mask ROMs latch
  the address on an N cycle and then count halfwords internally, and wrapping that
  counter forces a re-latch. Every 16-bit bus cycle advances the counter,
  including writes and both halves of a word.
- The first Game Pak transfer within each DMA ownership is N, even if earlier
  beats of that DMA used another region.
- hw-test `bus/128kb-boundary`: a DMA whose first ROM word starts exactly on a
  128 KiB boundary has an N-timed second half, because the first-DMA N cycle and
  the boundary restart are separately visible (one extra N-vs-S interval). A DMA
  that reaches the boundary later, with SEQ already set, does not.
- Prefetch (WAITCNT bit 14): an 8-halfword queue fills with sequential cycles
  while the last accepted CPU opcode came from ROM and the foreground bus is free.
  Queue hits have zero waitstates. Foreground CPU/DMA traffic owns the single M10K
  port and updates the halfword counter.
- `TIMING_ONLY=1` is used by the SDRAM-backed Game Pak build: only `ready` is
  produced, and the bus waits for whichever of this timer and SDRAM finishes
  later. The `wait_left` output lets that build schedule refresh inside the wait.

### cart_rtc.v (S-3511A behind the Game Pak GPIO)
- GPIO latch: every written data bit is kept even while the pin is an input, so a
  game that writes CS/SCK before setting the direction (pokeemerald
  `SiiRtcGetStatus` after power-on) raises CS when the direction write lands.
- Serial protocol (pokeemerald `siirtc.c`, mGBA `gpio.c`):
  - CS rising while SCK is high starts a transfer; CS low ends it.
  - The command byte is sent MSB first, sampled on SCK rising: `0110 ccc r`.
    c = 0 reset (status 0, 2000-01-01 00:00:00), 1 status (1 byte),
    2 date+time (7 bytes), 3 time (3 bytes); other commands take no data.
  - Data bytes are LSB first. Writes are sampled on SCK rising. Reads drive SIO
    with the next bit on each SCK rising, valid while SCK is high.
  - Date+time is BCD: year 00-99, month, day, weekday 0-6, hour, minute, second.
    24-hour mode (status bit 6) uses hour 00-23. 12-hour mode uses 00-11, with
    bit 6 = PM.
  - Status bits: 7 power-fail (always 0), 6 24-hour, 5 INTAE, 3 INTME, 1 INTFE
    (stored and read back; no interrupt is generated).
- The FPGA has no battery, so the clock restarts from INIT_* after every reset.
  Games only need it valid and advancing; Emerald keeps its own offset in the
  save. The ROM is tagged by the loader (`SIIRTC_V`), which drives `enable`.
  Fixed the Emerald "internal battery has run dry" message (board confirmed
  2026-10-03).

### cart_flash.v (FLASH1M emulation)
Commands are byte writes; 5555/2AAA are flash byte addresses:

| Sequence | Effect |
|---|---|
| AA@5555 55@2AAA 90@5555 | ID mode: bytes 0/1 read MAKER_ID/DEVICE_ID |
| AA@5555 55@2AAA F0@5555, or F0 alone | leave ID mode / cancel |
| AA@5555 55@2AAA 80@5555 AA@5555 55@2AAA 10@5555 | chip erase |
| AA@5555 55@2AAA 80@5555 AA@5555 55@2AAA 30@sector | 4 KiB sector erase |
| AA@5555 55@2AAA A0@5555, then data@addr | program one byte |
| AA@5555 55@2AAA B0@5555, then bank@0000 | select 64 KiB bank |

- Why tags: an erase as a counter increment touches no SDRAM and never stalls the
  CPU/DMA, so the shared `nWAIT`/`mem_ready` paths stay untouched. A program
  writes `{gen, data}`.
- Tag-wrap limit: a byte programmed exactly 255 erases of its sector ago, and
  never reprogrammed since, reads back instead of 0xFF. Games that program whole
  sectors (e.g. Pokemon) are unaffected.
- Timing: the program/swallow decision for a cycle uses state settled at the
  previous acceptance; the wrapper samples on the following inverse-clock edge,
  after bus and state have both moved on.
- Reads: the 8-bit cart bus repeats the byte across the width (half 0xBBBB, word
  0xBBBBBBBB); byte/half loads arrive zero/sign-extended like the SDRAM wrapper.
- Save writer: `gen_out` returns sector `gen_sel`'s counter so a dump can turn
  `{tag, data}` back into raw flash bytes. `save_change` toggles on every accepted
  store that changes save contents (SRAM write, flash program, sector or chip
  erase).
- Root cause of the Emerald white screen: with no flash chip the game nulled
  `callback2` (fixed 2026-09-27).
