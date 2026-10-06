# assembly_code

Hand-written ARM/Thumb test programs for gba_rev0 plus the scripts that turn them
(and real BIOS/ROM images) into the files the FPGA build and testbenches load.

## Flow: .s -> .hex -> .mif

```
cd code/assembly_code
./asm_to_hex.sh memory_system_test.s      # -> .hex (one 32-bit word per line) and .elf
python3 hex_to_mif.py memory_system_test.hex   # -> .mif, 4096 x 32-bit (sram.v DEPTH_POW2 = 12)
```

- `asm_to_hex.sh <src.s> [base_addr]` needs `arm-none-eabi-as/ld/objcopy`; links at
  `base_addr` (default 0) with entry `_start`; deletes the `.o`/`.bin`, keeps `.elf`.
- `hex_to_mif.py` pads to the SRAM depth with explicit zeros.
- `bios_to_mif.py`: exact 16 KiB raw BIOS -> same MIF format. `gba_to_mif.py`: raw image
  <= 128 KiB -> 16-bit on-chip Game Pak MIF. `gba_to_sdcard.py` / `sdcard_save.py`: raw
  microSD image and save region read by `sdcard_loader/rom_loader.v` (never write a device).
- `instrucoes.hex/.mif` is prebuilt and has no `.s` source. The committed `.hex/.mif/.elf`
  files are build outputs of the `.s` files; regenerate them after editing a source.
- All programs boot at address 0 (the BIOS region), so they are loaded as the BIOS image
  (`BIOS_INIT_FILE`, or `INIT_FILE` of the legacy `gba_rev0_sim.v`).

## Design notes

### arm7tdmi_test.s
- Complete ARM instruction-set walk (sections follow the UW-Madison ECE 353/315 ISA
  reference): data processing x 11 shifter forms, MUL/MLA/long multiplies, B/BL/BX,
  all LDR/STR/LDRH/LDRSB/LDRSH addressing modes, LDM/STM + stack aliases, PUSH/POP,
  MRS/MSR, SWP, SWI, pseudo-instructions, then an exhaustive opcode x shifter-form
  sweep (section 26). Not self-checking; inspect registers / `result_area`.
- armasm -> GAS conversions: `;` -> `@`; `AREA` -> `.data/.bss/.text`; `DCD/DCW/DCB`
  -> `.word/.hword/.byte`; `SPACE` -> `.space`; `ALIGN` -> `.balign 4`; `ENTRY` ->
  `.global _start`; `ADRL` -> `LDR Rd,=lbl`; labels need colons; literal pools via
  `.ltorg` after unconditional branches; `CMPS` -> `CMP`; the reference's `OR` -> `ORR`.
- FPGA notes: the SWI vector at 0x08 must return with `MOVS PC, LR`; SP = `stack_top`
  (256-byte full-descending stack); adjust the linker `-Ttext` to the memory map.

### arm7tdmi_thumb_test.s
- Covers Thumb formats 1-19 (ARM DDI 0029E section 5) as implemented by the core
  (decoder.v `Mv_Shift_Reg .. L_Branch_Link`, plus `Interrupt_T`). Flow: boot in ARM
  (T=0), set SP, `BX` into Thumb, run all sections, halt in Thumb (`B .`). Format 1 uses
  pre-UAL syntax (no `S` suffix; these always update flags). Format 17 needs the SWI
  vector at 0x08 to `MOVS PC, LR`.

### interrupt_test.s
- Vector table (DDI 0029E 2.7): 0x00 Reset -> SVC, 0x04 Undefined -> UND, 0x08 SWI ->
  SVC, 0x0C Prefetch Abort / 0x10 Data Abort -> ABT, 0x14 reserved, 0x18 IRQ -> IRQ,
  0x1C FIQ -> FIQ (all set I; FIQ and Reset also set F).
- Strategy: R0 accumulates a marker per handler (SWI +0x01, Undef +0x100, IRQ +0x1000,
  FIQ +0x10000, main +0x10) so order and occurrence are visible; R4..R7 snapshot R0 after
  each event (0x11, 0x111, 0x1111, 0x11111). Main polls R0 until the IRQ and FIQ
  handlers fire; nIRQ/nFIQ are pulsed externally (KEY[1]/KEY[2] in `gba_rev0_sim.v`).
  The abort handlers add 0x10000000 / 0x20000000 as markers if ever taken.
- Return conventions (DDI 0029E 3.9): SWI/Undef LR = next instruction -> `MOVS PC, LR`;
  IRQ/FIQ LR = interrupted PC + 4 and Prefetch Abort LR = aborted PC + 4 -> `SUBS PC, LR,
  #4`; Data Abort LR = aborting PC + 8 -> `SUBS PC, LR, #8`. The S-form with PC as
  destination copies SPSR back to CPSR (restoring mode and I/F).
- Stacks: 0x3F00 USR/SYS, 0x3E00 SVC, 0x3D00 IRQ, 0x3C00 FIQ, 0x3B00 UND, 0x3A00 ABT
  (top of the 16 KB SRAM). CPSR_c values: 0xD1 FIQ, 0xD2 IRQ, 0xD7 ABT, 0xDB UND, 0xD3
  SVC, 0x1F System (main runs there with I=F=0).
- Stale reference fixed: the old header named `arm7tdmi_project_sim.v` and a testbench
  TCL that forced nIRQ/nFIQ; neither exists. `gba_rev0_sim.v` is the wrapper
  (nIRQ/nFIQ/ABORT = KEY[1]/KEY[2]/KEY[3]); `interrupt_test.mif` is a commented
  `INIT_FILE` option there.

### memory_system_test.s
- Ten phases, expected behavior from `docs/CowBiteSpec` ("Memory"): BIOS 0x00000000,
  EWRAM 0x02000000, IWRAM 0x03000000, IO 0x04000000, PAL 0x05000000, VRAM 0x06000000,
  OAM 0x07000000, ROM 0x08000000/0A/0C, SRAM 0x0E000000/0F. Phases: 1 region decode
  isolation, 2 16-bit RAM byte writes/mirrors, 3 32-bit memories, 4 IO semantics, 5 Cart
  SRAM, 6 EWRAM + PAK_ROM mirrors, 7 four DMA channels, 8 narrow-port split transfers,
  9 STM/LDM bursts to SDRAM EWRAM, 10 width/sign coverage.
- Scope: the PAK_ROM aperture is an intentionally writable preload target (16-bit SDRAM
  beats) and Cart SRAM replicates bytes; cartridge protocols, WAITCNT cycle counts and
  open bus are outside this diagnostic. Run in Verilator by `run_memory_system.sh`.

### thumb_memory_test.s
- Thumb counterpart of memory_system_test.s. Uses IWRAM (clean 32-bit port) so a failure
  isolates the Thumb decoder. R7 = phase and R6 = IWRAM base, so no register list uses
  R7. Phase 4 holds the only LDRSB/LDRSH in Thumb. Phase 7 adds SDRAM-backed EWRAM
  (two-beat word, signed byte). Narrow ports are left to the ARM test.

### bus_test.s
- Hardware-oriented bring-up (HEX0-5 shows r15 at each uniquely addressed terminal spin
  loop). Phase 1 writes distinct sentinels to every writable region before reading all back
  (catches mis-routed write strobes, mis-muxed reads, stuck write enables). Phase 2
  programs DMA0 (word writes to DMA0CNT at 0x040000B8; CNT_H 0x8000 = enable, immediate,
  16-bit, increment; the write triggers it) and checks dst[0] == src[0]; R7 = 0x0D ok /
  0xAD not, R11 = observed, then continues. Phase 3 does random-access SDRAM
  write/read-back (replaces the old FIFO-streaming assumption).
- Stale claims corrected: the old header said no SDRAM device model exists in-tree
  (`simulation/gba_rev0_tb/models/sdram_tb_model.sv` now exists), that only a single DMA
  channel is integrated (DMA0..3 are), and demanded `bios.mif`; no Verilator runner uses
  this ROM, it is a board / `gba_rev0_sim.v` program.

### dma_modes_test.s
- Phases: 1 DMA0 inc, 2 DMA1 dec, 3 DMA2 fixed src, 4 DMA3 fixed dst, 5 DMA0 32-bit,
  6/7 reload encodings (one-shot = increment), 8 VBlank, 9 HBlank, A DMA3 Special, B VBlank
  repeat + dst reload, C local memory, D SDRAM EWRAM/PAK_ROM. Phases 8/9/A/B wait for the
  event; R0 shows 0x80/0x90/0xA0/0xB0 (and 0xB8 for the second VBlank).
- Stale claim corrected: the old header said Special maps to VBlank and that
  channel-specific special requests are absent. In `gba_rev0.v` DMA1/2 special = sound
  FIFO requests and DMA3 special = PPU video capture (one request per scanline VCOUNT
  2..161, armed only if programmed before the frame starts). The old "pulse the
  VBlank/HBlank input" wording came from the standalone wrapper; the current top drives
  them from the PPU. DMA3 Game Pak DRQ has no request input and is untested.

### dma_irq_memory_test.s, presentation_fibonacci.s
- dma_irq_memory_test covers only the DMA3 completion interrupt (IF, IE, IME, IRQ vector,
  return). presentation_fibonacci: IRQ pushes the Fibonacci state (R0=F(n), R1=F(n+1),
  R2=n) on a shared full-descending stack, FIQ pops it. Handlers briefly switch to System
  mode with IRQ/FIQ masked to use the shared System SP (IRQ/FIQ have banked SPs); the
  stack starts at 0x03008000 (first push lands at 0x03007FF4); main masks IRQ/FIQ while
  committing the (R0,R1) update. R4/R5 count saves/restores, R6 mirrors the stack pointer,
  R7 = snapshots on the stack.
