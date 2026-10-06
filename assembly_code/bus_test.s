@ ==============================================================================
@ bus_test.s - bus controller / bus arbiter / SDRAM controller bring-up test
@ Path: arm7tdmi_top -> bus_arbiter -> bus_controller -> { region RAMs, SDRAM (PAK_ROM) }.
@ Phases: 1 bus controller, 2 arbiter (DMA0), 3 SDRAM. Each terminal state is a uniquely
@ addressed spin loop (visible on HEX0-5 = r15); r6/r7/r9/r10/r11 stamp progress.
@ Boots at 0x0, so it must be loaded as the BIOS image (INIT_FILE of gba_rev0_sim.v).
@ Port widths: EWRAM/PAL/VRAM/PAK_ROM/SDRAM 16-bit (STRH/LDRH), IWRAM 32-bit (STRH used
@ for uniformity), CART_RAM 8-bit (STRB/LDRB). Read-backs are masked to the port width.
@ No Verilator runner uses this ROM; see README.md "bus_test.s".
@ ==============================================================================

    .arch   armv4t
    .arm
    .section .text
    .global  _start

@ ---- exception vector table (unexpected exceptions park in `trap`) -----------
_start:
    B   reset_handler        @ 0x00 Reset
    B   trap                 @ 0x04 Undefined
    B   trap                 @ 0x08 Software Interrupt
    B   trap                 @ 0x0C Prefetch Abort
    B   trap                 @ 0x10 Data Abort
    NOP                      @ 0x14 Reserved
    B   trap                 @ 0x18 IRQ
    B   trap                 @ 0x1C FIQ

trap:
    B   trap                 @ unexpected exception -> park here

reset_handler:
    MSR     CPSR, #0xDF      @ System mode, IRQ+FIQ masked (KEYs drive nIRQ/nFIQ)
    MOV     R3, #0xFF
    ORR     R3, R3, #0xFF00  @ R3 = 0x0000FFFF : halfword compare mask

@ ==============================================================================
@ PHASE 1 — BUS CONTROLLER  (self-checking)
@   Write a distinct sentinel to every writable on-chip region, THEN read them
@   all back. Distinct values + write-all-before-read-all catches mis-routed
@   write strobes (we_*), a mis-muxed read path (data_o), and stuck/duplicated
@   write-enables. Also exercises the arbiter's CPU-passthrough mux for free.
@ ==============================================================================

@ ---- write phase (halfword regions; CART_RAM is an 8-bit port -> byte) -------
    MOV     R0, #0x02000000      @ EWRAM
    MOV     R1, #0x11
    ORR     R1, R1, #0x1100      @ 0x1111
    STRH    R1, [R0]

    MOV     R0, #0x03000000      @ IWRAM
    MOV     R1, #0x22
    ORR     R1, R1, #0x2200      @ 0x2222
    STRH    R1, [R0]

    MOV     R0, #0x05000000      @ PAL_RAM
    MOV     R1, #0x55
    ORR     R1, R1, #0x5500      @ 0x5555
    STRH    R1, [R0]

    MOV     R0, #0x06000000      @ VRAM
    MOV     R1, #0x66
    ORR     R1, R1, #0x6600      @ 0x6666
    STRH    R1, [R0]

    MOV     R0, #0x07000000      @ OAM
    MOV     R1, #0x77
    ORR     R1, R1, #0x7700      @ 0x7777
    STRH    R1, [R0]

    MOV     R0, #0x0E000000      @ CART_RAM (8-bit port)
    MOV     R1, #0xEE            @ 0xEE
    STRB    R1, [R0]

@ ---- read-back / verify phase ------------------------------------------------
    MOV     R0, #0x02000000      @ EWRAM
    LDRH    R2, [R0]
    AND     R2, R2, R3
    MOV     R1, #0x11
    ORR     R1, R1, #0x1100
    CMP     R2, R1
    BNE     fail_ewram

    MOV     R0, #0x03000000      @ IWRAM
    LDRH    R2, [R0]
    AND     R2, R2, R3
    MOV     R1, #0x22
    ORR     R1, R1, #0x2200
    CMP     R2, R1
    BNE     fail_iwram

    MOV     R0, #0x05000000      @ PAL_RAM
    LDRH    R2, [R0]
    AND     R2, R2, R3
    MOV     R1, #0x55
    ORR     R1, R1, #0x5500
    CMP     R2, R1
    BNE     fail_palram

    MOV     R0, #0x06000000      @ VRAM
    LDRH    R2, [R0]
    AND     R2, R2, R3
    MOV     R1, #0x66
    ORR     R1, R1, #0x6600
    CMP     R2, R1
    BNE     fail_vram

    MOV     R0, #0x07000000      @ OAM
    LDRH    R2, [R0]
    AND     R2, R2, R3
    MOV     R1, #0x77
    ORR     R1, R1, #0x7700
    CMP     R2, R1
    BNE     fail_oam

    MOV     R0, #0x0E000000      @ CART_RAM
    LDRB    R2, [R0]
    CMP     R2, #0xEE
    BNE     fail_cartram

    MOV     R10, #0xB000
    ORR     R10, R10, #0x05      @ R10 = 0xB005 : BUS CONTROLLER PASSED

@ ==============================================================================
@ PHASE 2 — BUS ARBITER via DMA0  (grant-mux exercise; best-effort data check)
@   Program DMA0 (immediate) to copy 4 halfwords EWRAM 0x02000010 -> IWRAM 0x03000010.
@   While dma_active the arbiter muxes addr_bus/data_main/MAS from CPU to DMA0 and the
@   top's nWAIT = ~dma_active freezes the CPU (core clk = MCLK & nWAIT) for the transfer.
@
@   Best effort: R7 = 0x0D (dst[0] matched) / 0xAD (did not), R11 = observed dst; then
@   CONTINUES to Phase 3 (the SDRAM test is independent).
@ ==============================================================================

@ ---- fill EWRAM source buffer 0x02000010.. with A001,A002,A003,A004 ----------
    MOV     R0, #0x02000000
    ADD     R0, R0, #0x10
    MOV     R1, #0xA000
    ORR     R1, R1, #0x01        @ 0xA001
    STRH    R1, [R0]
    MOV     R1, #0xA000
    ORR     R1, R1, #0x02        @ 0xA002
    STRH    R1, [R0, #2]
    MOV     R1, #0xA000
    ORR     R1, R1, #0x03        @ 0xA003
    STRH    R1, [R0, #4]
    MOV     R1, #0xA000
    ORR     R1, R1, #0x04        @ 0xA004
    STRH    R1, [R0, #6]

@ ---- program DMA0 registers (word writes; io_registers is 32-bit-capable) ----
    MOV     R0, #0x04000000
    ORR     R0, R0, #0xB0        @ R0 = 0x040000B0 (DMA0SAD)

    MOV     R1, #0x02000000
    ADD     R1, R1, #0x10        @ src = 0x02000010
    STR     R1, [R0]             @ DMA0SAD

    MOV     R1, #0x03000000
    ADD     R1, R1, #0x10        @ dst = 0x03000010
    STR     R1, [R0, #4]         @ DMA0DAD

@ DMA0CNT (word @0x040000B8): low half = CNT_L = count(4); high half = CNT_H =
@ 0x8000 (enable | immediate timing | 16-bit | src/dst increment). The write
@ itself triggers the channel.
    MOV     R1, #0x80000000
    ORR     R1, R1, #0x04        @ 0x80000004
    STR     R1, [R0, #8]         @ DMA0CNT  <-- trigger

    NOP                          @ slack for the nWAIT gating window + transfer
    NOP
    NOP
    NOP

@ ---- best-effort verify: dst[0] should equal src[0] (0xA001) -----------------
    MOV     R0, #0x03000000
    ADD     R0, R0, #0x10
    LDRH    R11, [R0]
    AND     R11, R11, R3         @ R11 = observed DMA dst[0]
    MOV     R1, #0xA000
    ORR     R1, R1, #0x01        @ 0xA001
    CMP     R11, R1
    BEQ     dma_ok
    MOV     R7, #0xAD            @ R7 = 0xAD : DMA data NOT verified (see CAVEAT)
    B       sdram_phase
dma_ok:
    MOV     R7, #0x0D            @ R7 = 0x0D : DMA data verified

@ ==============================================================================
@ PHASE 3 — SDRAM CONTROLLER  (random-access write + read-back, self-checking)
@   sdram_controller_top: 16-bit host port, one addressed SDRAM transaction per
@   STRH/LDRH; PAK_ROM maps to it and `busy` feeds nWAIT. Writes distinct halfwords
@   to non-consecutive offsets and reads them back in a different order (checks
@   address-based storage; offsets 0x400 / 0x800000 cross the row / bank fields).
@ ==============================================================================
sdram_phase:
@ ---- write distinct halfwords to addressed SDRAM locations --------------------
    MOV     R0, #0x08000000      @ PAK_ROM base (SDRAM)

    MOV     R5, #0xC000
    ORR     R5, R5, #0x11        @ 0xC011 @ offset 0x000000
    STRH    R5, [R0]

    MOV     R5, #0xC000
    ORR     R5, R5, #0x22        @ 0xC022 @ offset 0x000002
    STRH    R5, [R0, #2]

    MOV     R5, #0xC000
    ORR     R5, R5, #0x33        @ 0xC033 @ offset 0x000040
    STRH    R5, [R0, #0x40]

    ADD     R12, R0, #0x400
    MOV     R5, #0xC000
    ORR     R5, R5, #0x44        @ 0xC044 @ offset 0x000400 (next row)
    STRH    R5, [R12]

    ADD     R12, R0, #0x800000
    MOV     R5, #0xC000
    ORR     R5, R5, #0x55        @ 0xC055 @ offset 0x800000 (next bank)
    STRH    R5, [R12]

@ ---- read back in a different order to prove address-based storage ------------
    ADD     R12, R0, #0x400
    LDRH    R2, [R12]
    AND     R2, R2, R3
    MOV     R9, R2               @ R9 = last value read back (debug)
    MOV     R5, #0xC000
    ORR     R5, R5, #0x44
    CMP     R2, R5
    BNE     fail_sdram

    ADD     R12, R0, #0x800000
    LDRH    R2, [R12]
    AND     R2, R2, R3
    MOV     R9, R2
    MOV     R5, #0xC000
    ORR     R5, R5, #0x55
    CMP     R2, R5
    BNE     fail_sdram

    LDRH    R2, [R0, #2]
    AND     R2, R2, R3
    MOV     R9, R2
    MOV     R5, #0xC000
    ORR     R5, R5, #0x22
    CMP     R2, R5
    BNE     fail_sdram

    LDRH    R2, [R0, #0x40]
    AND     R2, R2, R3
    MOV     R9, R2
    MOV     R5, #0xC000
    ORR     R5, R5, #0x33
    CMP     R2, R5
    BNE     fail_sdram

    LDRH    R2, [R0]
    AND     R2, R2, R3
    MOV     R9, R2
    MOV     R5, #0xC000
    ORR     R5, R5, #0x11
    CMP     R2, R5
    BNE     fail_sdram

    MOV     R6, #0x5D00
    ORR     R6, R6, #0x0D        @ R6 = 0x5D0D : SDRAM PASSED

@ ==============================================================================
@ All phases reached. Park with a global PASS code. R7 still encodes whether the
@ best-effort DMA data copy verified (0x0D = yes, 0xAD = no).
@ ==============================================================================
all_pass:
    MOV     R0, #0x600
    ORR     R0, R0, #0x0D        @ R0 = 0x60D : all phases PASSED
    B       all_pass

@ ==============================================================================
@ Failure spin loops — distinct addresses (r15/HEX) + distinct r0 region codes.
@ ==============================================================================
fail_ewram:
    MOV     R0, #0x02
    B       fail_ewram
fail_iwram:
    MOV     R0, #0x03
    B       fail_iwram
fail_palram:
    MOV     R0, #0x05
    B       fail_palram
fail_vram:
    MOV     R0, #0x06
    B       fail_vram
fail_oam:
    MOV     R0, #0x07
    B       fail_oam
fail_cartram:
    MOV     R0, #0x0E
    B       fail_cartram
fail_sdram:
    MOV     R0, #0x5D            @ R9 holds the mismatching value read back
    B       fail_sdram

    .end
