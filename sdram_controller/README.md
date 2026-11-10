# sdram_controller/

The hand-written SDRAM controller for the DE1-SoC's 16-bit SDRAM (the Terasic
`Sdram_Control` IP has been removed):

- `sdram_controller.v` is the command engine on `clock_sdram` (69.2 MHz since
  2026-10-10; 67.1 MHz before, see the top README).
- `sdram_controller_top.v` is the host wrapper on `clock_n`, the inverse CPU
  clock. It maps EWRAM, Game Pak ROM and Cart RAM into SDRAM and runs the
  request-hold clock crossing.

![Bus, memory regions and clock domains](../images/mem.png)

## Design notes

### Clock crossing (sdram_controller_top.v)
- CPU and SDRAM clocks are related PLL outputs. A host beat is sampled on the
  first following SDRAM edge and held until the core accepts it. Completion is
  retimed on the SDRAM falling edge, which gives the next `clock_n` edge half an
  SDRAM cycle of setup margin instead of nearly coincident rising edges.
- This is request-hold, not FIFOs or toggles. A transaction completes and holds
  between CPU edges, which is the basis for the SDC false paths
  SDRAM -> memories / `gba_timers` / `gba_apu`.
- `busy` is intentionally not stretched to the CPU: most reads finish between two
  CPU edges.
- Read data / done race (fixed 2026-10-01): a registered copy of the read data,
  loaded one SDRAM clock after `done`, returned the previous beat's data on the
  board, where CPU edges coincide with SDRAM edges. The simulation PLL model had
  CPU edges on SDRAM falling edges, which hid it (board-only mGBA Timing hang).
  Data is now formatted directly from the core capture register.
- Withdrawn beats (fixed 2026-10-02): a DMA can take the bus in the middle of a
  CPU access, and the CPU presents the access again afterwards. A new beat
  replaces an unaccepted request. Only the transaction accepted after the current
  beat started may complete it; otherwise the beat saw `done` with the old read's
  data. This was the Emerald freeze. When debugging, check the PF_BAD / protocol /
  stale counters first.

### Address map
- Cart RAM uses a 17-bit halfword index. `cart_flash` zeroes addr[17:16] for SRAM
  (64 KiB, mirrored) and uses the full index for FLASH1M (one byte per halfword
  plus its erase tag).
- EWRAM bank interleave: with a single bank, code touching two nearby rows (LZ77
  back-references into the previous row, separate source and destination buffers)
  reopened a row on every access. Rows now alternate between banks 0 and 1.
- Word accesses ignore addr[1:0] (the core rotates misaligned loads); both
  half-beats start at the aligned halfword and stay in the same row.

### Timing
- Minimum access length is counted at inverse-CPU edges: Cart RAM follows
  WAITCNT[1:0], and PAK accesses get their timing from the parent's Game Pak
  model. DMA consumes `ready` directly, so it needs one extra edge (like
  `gamepak_rom`'s DMA base wait). The old auto-precharge controller was slow
  enough to hide this.
- Open-row policy (`sdram_controller.v`, 2026-09-30): no auto-precharge. A hit
  issues READ/WRITE from IDLE, so a halfword completes in two CPU cycles (WS0
  S=1). `pre_hold` enforces tRAS/tWR before any precharge. The refresh debt
  scheme defers refresh into host slack (`refresh_ok`) and forces it at
  REFRESH_DEBT_MAX.
- A request is taken only in IDLE. Latching a pending request mid-sequence used to
  replace a running access's address, size or data (e.g. a READ to a bank whose
  ACT was for another row).
