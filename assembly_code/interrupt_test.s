@ ==============================================================================
@ ARM7TDMI exception & interrupt test (SWI, Undefined, IRQ, FIQ; Abort handlers are
@ unused markers). Loaded as the BIOS image in gba_rev0_sim.v (INIT_FILE).
@ R0 accumulates a unique marker per handler; expected final values:
@   R0 = 0x10 + 0x01 + 0x100 + 0x1000 + 0x10000 = 0x11111
@   R4 = 0x11 (after SWI), R5 = 0x111 (after Undef), R6 = 0x1111 (after IRQ),
@   R7 = 0x11111 (after FIQ)
@ IRQ/FIQ are pulsed externally (nIRQ = KEY[1], nFIQ = KEY[2] in gba_rev0_sim.v)
@ while main spins; vector/exit-sequence reference: see README.md "interrupt_test.s".
@ ==============================================================================

    .arch   armv4t
    .arm
    .section .text
    .global  _start

@ ==============================================================================
@ §1  EXCEPTION VECTOR TABLE  (must occupy the first 32 bytes)
@ ==============================================================================
_start:
    B   reset_handler        @ 0x00 Reset
    B   undef_handler        @ 0x04 Undefined Instruction
    B   swi_handler          @ 0x08 Software Interrupt
    B   pabt_handler         @ 0x0C Prefetch Abort
    B   dabt_handler         @ 0x10 Data Abort
    NOP                      @ 0x14 Reserved
    B   irq_handler          @ 0x18 IRQ
    B   fiq_handler          @ 0x1C FIQ

@ ==============================================================================
@ §2  RESET HANDLER -- set per-mode SPs (CPSR_c: 0xD1 FIQ, 0xD2 IRQ, 0xD7 ABT, 0xDB UND,
@   0xD3 SVC, all I=F=1), then enter main in System mode (0x1F, I=F=0).
@   SPs at the top of the 16 KB SRAM: USR/SYS 0x3F00, SVC 0x3E00, IRQ 0x3D00,
@   FIQ 0x3C00, UND 0x3B00, ABT 0x3A00.
@ ==============================================================================
reset_handler:
    MSR     CPSR, #0xD1
    MOV     SP,     #0x3C00      @ FIQ_SP
    MSR     CPSR, #0xD2
    MOV     SP,     #0x3D00      @ IRQ_SP
    MSR     CPSR, #0xD7
    MOV     SP,     #0x3A00      @ ABT_SP
    MSR     CPSR, #0xDB
    MOV     SP,     #0x3B00      @ UND_SP
    MSR     CPSR, #0xD3
    MOV     SP,     #0x3E00      @ SVC_SP
    MSR     CPSR, #0x1F        @ System mode, IRQ + FIQ enabled
    MOV     SP,     #0x3F00      @ SYS_SP

@ ==============================================================================
@ §3  MAIN TEST SEQUENCE
@ ==============================================================================
main:
    MOV     R0, #0x10            @ sentinel base value

@ ------------------------------------------------------------------ Test 1: SWI
    SWI     #0x42                @ handler does R0 += 1
    MOV     R4, R0               @ expect R4 == 0x11

@ ----------------------------------------------------- Test 2: Undefined instr
    .word   0xE7F000F0           @ permanently UNDEFINED encoding (ARM ARM)
    MOV     R5, R0               @ expect R5 == 0x111

@ ------------------------------------------------------------------ Test 3: IRQ
@   Spin until the IRQ handler bumps R0 from 0x111 to 0x1111. The testbench
@   pulses nIRQ low for a few cycles after this loop is reached.
    MOV     R10, #0x1100
    ORR     R10, R10, #0x11      @ R10 = 0x1111 (expected post-IRQ value)
irq_wait:
    CMP     R0, R10
    BNE     irq_wait
    MOV     R6, R0               @ expect R6 == 0x1111

@ ------------------------------------------------------------------ Test 4: FIQ
@   Same idea: spin until FIQ handler bumps R0 from 0x1111 to 0x11111.
    MOV     R11, #0x11000
    ORR     R11, R11, #0x100
    ORR     R11, R11, #0x11      @ R11 = 0x11111
fiq_wait:
    CMP     R0, R11
    BNE     fiq_wait
    MOV     R7, R0               @ expect R7 == 0x11111

@ ------------------------------------------------------------------------- Halt
end_test:
    B       end_test             @ inspect R0..R11 in waveform / SignalTap

@ ==============================================================================
@ §4  EXCEPTION HANDLERS
@   Return: SWI/Undef MOVS PC, LR; IRQ/FIQ/Prefetch Abort SUBS PC, LR, #4;
@   Data Abort SUBS PC, LR, #8 (the S-form with PC copies SPSR back to CPSR).
@ ==============================================================================
swi_handler:
    ADD     R0, R0, #0x1
    MOVS    PC, LR

undef_handler:
    ADD     R0, R0, #0x100
    MOVS    PC, LR

pabt_handler:
    ADD     R0, R0, #0x10000000  @ visible marker if ever taken
    SUBS    PC, LR, #4

dabt_handler:
    ADD     R0, R0, #0x20000000  @ visible marker if ever taken
    SUBS    PC, LR, #8

irq_handler:
    ADD     R0, R0, #0x1000
    SUBS    PC, LR, #4

fiq_handler:
    ADD     R0, R0, #0x10000
    SUBS    PC, LR, #4

    .end
