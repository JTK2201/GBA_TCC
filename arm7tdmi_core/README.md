# arm7tdmi_core/

ARM7TDMI-class CPU (ARMv4T, ARM + Thumb). `arm7tdmi_top.v` wires the datapath
around `decoder.v`, which is the multi-cycle sequencer and owns the S/N/I bus
qualifiers (`nMREQ`, `nOPC`, `SEQ`). `nWAIT` gates the local CPU clock, so a
stretched bus cycle freezes the decoder and datapath together.

Reference: ARM7TDMI Data Sheet, ARM DDI 0029E (sections 3.6-3.9 modes/registers/
exceptions, 4.5 data processing, 5.x Thumb formats).

![ARM7TDMI core block diagram](../images/cpu_diagram.png)

*ARM7TDMI block diagram (ARM DDI 0029E). In this core, `reg_bank.v` is the register
bank, `b_shifter.v` the barrel shifter, `alu.v` the 32-bit ALU, `multiplier.v` the
multiplier, and `decoder.v` the instruction decoder and control logic, including the
Thumb decoder. Scan and debug (EmbeddedICE) signals are not implemented.*

## Design notes

### alu.v
- Combinational: N/Z come from the result; arithmetic ops take C/V from one
  shared adder (`a + b + cin`, with SUB/RSB/SBC/RSC/CMP inverting an operand).
  Logical ops take C from the barrel shifter. V is left to the CPSR write logic
  in `arm7tdmi_top.v`, which keeps the old V for logical ops and multiplies.

### reg_bank.v
- 37 physical registers: r0-r7 shared, r8-r12 normal + FIQ, r13-r14 in six banks
  (User/System, FIQ, IRQ, SVC, Abort, Undefined), PC, CPSR and five SPSRs.
- MSR writes take bits from the operand, not from the ALU NZCV. Only implemented
  fields are writable: User mode cannot change CPSR control bits, and MSR cannot
  switch the ARM/Thumb state.
- `user_bank` (STM^ / LDM^ without r15) routes port S and the GPR write to the
  user bank.

### arm7tdmi_top.v
- Misaligned loads (jsmolka `arm.gba` tests 355, 408, 409):
  - LDR returns the aligned word rotated right by 8*A[1:0].
  - LDRH from an odd address returns the aligned halfword H rotated right by 8.
  - LDRSH from an odd address returns H[15:8] sign-extended.
  - Block loads (LDM/POP) never rotate.
  - The memories return H in [15:0] and sign-extend it themselves, which leaves
    [15:8] intact for the LDRSH case.
  - The rotate amount is latched on the edge that captures the load data
    (decoder `Data_o <= DIN`), so it uses that data access's address and size.
- BX writes the raw operand through the ALU. The PC write strips bit 0, and the
  parallel refill-address path must strip it too, otherwise an odd Thumb target
  becomes a permanently misaligned fetch.
- Store of PC: store data is latched before `pc_reg` moves past the fetch, so r15
  reads instruction+8 there and STR/STRH/STM of PC store instruction+12.
- Multiply flags: a multiply writeback keeps V and takes C from the multiplier
  array (`multiplier.v`). The high word of a long multiply sets Z only if the low
  word, whose flags were written the cycle before, was also zero.

### decoder.v
- `pc_read_ahead`: ARM data processing with a register-specified shift reads PC as
  instruction+12 (the extra Rs cycle). The core evaluates it before the fetch
  advances `pc_reg`, so the reg bank adds the missing 4.
- LDM/STM: every mode moves the lowest register at the lowest address, counting up
  (DA/DB start at Rn-4n, +4 for DA). The base is written back once, with its final
  value (`block_wb_delta`: +-4 per register, +-0x40 for an empty list), at the end
  of the first cycle. An STM therefore stores the old base only when Rn is the
  lowest register in the list, and later LDM data overrides the writeback. Bugs
  fixed 2026-09-28/29: base writeback during PC refill, the descending-mode refill
  address, `^`, the empty list, and base-in-list.
- Refill bus classification: the internal cycle tuple also controls the
  fetch-register hold, but the external S/N labelling follows the registered
  address: S at the discarded old prefetch, N at the target, then S at
  target+width.
- POP {...,PC} reaches its last stack word at count 15. The remaining phases only
  refill the pipeline and must not move SP again; the loaded target goes straight
  to the address register, as in the ARM block-load PC path.
- Data processing with Rd = r15 refills the pipeline, except the test ops
  TST/TEQ/CMP/CMN (opcode 10xx), whose Rd field is unused (jsmolka `arm.gba`
  test 235).
- Thumb BL (format 19): the barrel shifter is not used. The offsets are
  pre-shifted in `Imm_o`, H=0 signed << 12 (LR = PC + offset) and H=1 unsigned
  << 1 (PC = LR + offset, LR = next PC | 1).
- Comment pass 2026-10-06: removed commented-out code (old `cycle_count` /
  `cycles_types` tuples for Undef and Thumb SWI, an unused BL `Shift_o` /
  `B_shifter_en` / `Writeback_en`, and an old HW_LS/SD_LS `Writeback_en`
  expression). Translated the remaining Portuguese labels. Fixed the
  post-indexed load comment: the address comes from `Rn_bus`, not `PC_bus`.
- Board-found CPU bugs fixed 2026-09-25 (Thumb NEG, ALU SBC/RSC, Thumb MOV/ADD PC
  refill) are covered by the regression ROMs. Check the decoded screen text, not
  only the pass marker.

### multiplier.v
- C after a flag-setting multiply is the carry out of the ARM7TDMI Booth/carry-save
  array (model by zaydlang and calc84maniac, as used in NanoBoyAdvance and mGBA),
  checked against the mGBA suite "Multiply long" table. Early termination (the
  8-bit chunk beyond which the remaining multiplier bits are all sign or zero) is
  also the multiply's cycle count.
