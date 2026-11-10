# datapath/

Shared-bus plumbing: `bus_arbiter.v` (CPU/DMA master mux), `bus_controller.v`
(region decode + read mux) and `dma.v` (one DMA channel, instantiated 4x).

![Bus, memory regions and clock domains](../images/mem.png)

*The arbiter and bus controller in the system: regions `0x0` and `0x3`-`0x7` are
on-chip M10K, `0x2` and `0x8`-`0xF` go through the SDRAM controller.*

## Design notes

### bus_arbiter.v
- Fixed priority DMA0 > DMA1 > DMA2 > DMA3 > CPU. While a DMA owns the bus,
  `wr_en_dma` selects the destination address/write phase versus the source
  address/read phase and is also the bus `nRW`.

### bus_controller.v
- `request` qualifies every region strobe, so DMA-pending and CPU-internal phases
  cannot repeat a held transaction.
- Only 0x00000000-0x00003FFF selects BIOS. Unmapped regions, the rest of sections
  0/1, addresses at or above 0x10000000 (which do not mirror the map) and
  write-only IO reads all return the retained CPU opcode (`data_open_bus`).

### dma.v
- Sequencing: the first source and destination units are non-sequential and later
  units sequential, tracked separately for each side of the alternating
  read/write cycle.
- Activation: enable has a two-cycle activation delay plus one internal startup
  cycle. The delay is elapsed time, not a memory transaction: it keeps counting
  while an in-flight CPU access waits, but DMA_START still waits for that access
  to become ready before taking the bus. A CPU request presented after that is
  held. DMA_SET latches the programmed registers even while the overlapping CPU
  request holds the shared ready path low.
- Start sources (immediate, VBlank, HBlank, channel-qualified special) come from
  the synthesis top. Special timing (3): DMA0 prohibited, DMA1/2 sound FIFO,
  DMA3 video capture.
- DMA_END requests the CNT_H enable clear (internal, not a bus write) and pulses
  the active-low IRQ if enabled.
- Address masks: a DMA0 source of 0x08000000 reads 0x00000000. The low bits of
  loaded addresses are ignored, as on hardware.
- Open bus: each channel owns a 32-bit data latch. Reads below 0x02000000 do not
  update it; a valid 16-bit read duplicates the halfword into both lanes; an
  invalid 16-bit read takes a lane from the old latch according to destination
  alignment.
- Game Pak source: the cartridge latches the address on the first (N) access and
  then serves sequential accesses from its own incrementing counter, whatever the
  source control says. `src_reg` is the register value; `src_addr` (the bus
  address) follows the cartridge counter while both stay in ROM and re-latches
  `src_reg` at a 128 KiB counter wrap (as `memory/gamepak_rom.v` does). A
  decrementing source therefore reads ROM data upwards but still leaves ROM on
  schedule. Known gap: a burst preempted mid-ROM resumes at the counter, not at
  `src_reg`.
- Sound FIFO mode (`FIFO_CAPABLE`, DMA1/DMA2, start timing 3): each `special`
  request (the FIFO's DMA request) moves four 32-bit words to a fixed destination,
  ignoring CNT_L, the transfer-type bit and destination control (GBATEK "Sound
  DMA").
