/* RV32 integer ABI trap frame, plus CLIC interrupt-level restoration. */
.equ FRAME_SIZE, 144
.equ RA_OFF, 4
.equ SP_OFF, 8
.equ GP_OFF, 12
.equ TP_OFF, 16
.equ T0_OFF, 20
.equ T1_OFF, 24
.equ T2_OFF, 28
.equ S0_OFF, 32
.equ S1_OFF, 36
.equ A0_OFF, 40
.equ A1_OFF, 44
.equ A2_OFF, 48
.equ A3_OFF, 52
.equ A4_OFF, 56
.equ A5_OFF, 60
.equ A6_OFF, 64
.equ A7_OFF, 68
.equ S2_OFF, 72
.equ S3_OFF, 76
.equ S4_OFF, 80
.equ S5_OFF, 84
.equ S6_OFF, 88
.equ S7_OFF, 92
.equ S8_OFF, 96
.equ S9_OFF, 100
.equ S10_OFF, 104
.equ S11_OFF, 108
.equ T3_OFF, 112
.equ T4_OFF, 116
.equ T5_OFF, 120
.equ T6_OFF, 124
.equ MSTATUS_OFF, 128
.equ MEPC_OFF, 132
.equ MCAUSE_OFF, 136
.equ MTVAL_OFF, 140

.section .text.__axplat_trap_vector, "ax"
.option norelax
.balign 64
.global __axplat_trap_vector
__axplat_trap_vector:
    addi    sp, sp, -FRAME_SIZE

    sw      zero, 0(sp)
    sw      x1, RA_OFF(sp)
    sw      x3, GP_OFF(sp)
    sw      x4, TP_OFF(sp)
    sw      x5, T0_OFF(sp)
    addi    t0, sp, FRAME_SIZE
    sw      t0, SP_OFF(sp)
    sw      x6, T1_OFF(sp)
    sw      x7, T2_OFF(sp)
    sw      x8, S0_OFF(sp)
    sw      x9, S1_OFF(sp)
    sw      x10, A0_OFF(sp)
    sw      x11, A1_OFF(sp)
    sw      x12, A2_OFF(sp)
    sw      x13, A3_OFF(sp)
    sw      x14, A4_OFF(sp)
    sw      x15, A5_OFF(sp)
    sw      x16, A6_OFF(sp)
    sw      x17, A7_OFF(sp)
    sw      x18, S2_OFF(sp)
    sw      x19, S3_OFF(sp)
    sw      x20, S4_OFF(sp)
    sw      x21, S5_OFF(sp)
    sw      x22, S6_OFF(sp)
    sw      x23, S7_OFF(sp)
    sw      x24, S8_OFF(sp)
    sw      x25, S9_OFF(sp)
    sw      x26, S10_OFF(sp)
    sw      x27, S11_OFF(sp)
    sw      x28, T3_OFF(sp)
    sw      x29, T4_OFF(sp)
    sw      x30, T5_OFF(sp)
    sw      x31, T6_OFF(sp)

    csrr    t0, mstatus
    sw      t0, MSTATUS_OFF(sp)
    csrr    t0, mepc
    sw      t0, MEPC_OFF(sp)
    csrr    t0, mcause
    sw      t0, MCAUSE_OFF(sp)
    csrr    t0, mtval
    sw      t0, MTVAL_OFF(sp)

    /* Release CLIC MIL before Rust can switch stacks. Return to the local
     * trampoline with MIE still clear (MPIE=0), then use the saved trap
     * state for the final return to the interrupted code. */
    lw      t0, MCAUSE_OFF(sp)
    bgez    t0, .Ldispatch
    lla     t0, .Ldispatch
    csrw    mepc, t0
    /* CLIC only restores MIL for an interrupt mret (bit 31 set).
     * This synthetic return uses MPP=M, MPIE=0, MPIL=0. */
    li      t0, 0xb0000000
    csrw    mcause, t0
    li      t0, 0x80
    csrc    mstatus, t0
    mret
.Ldispatch:
    mv      a0, sp
    call    {trap_handler}

    lw      t0, MCAUSE_OFF(sp)
    csrw    mcause, t0
    lw      t0, MSTATUS_OFF(sp)
    csrw    mstatus, t0
    lw      t0, MEPC_OFF(sp)
    csrw    mepc, t0

    lw      x1, RA_OFF(sp)
    lw      x3, GP_OFF(sp)
    lw      x4, TP_OFF(sp)
    lw      x5, T0_OFF(sp)
    lw      x6, T1_OFF(sp)
    lw      x7, T2_OFF(sp)
    lw      x8, S0_OFF(sp)
    lw      x9, S1_OFF(sp)
    lw      x10, A0_OFF(sp)
    lw      x11, A1_OFF(sp)
    lw      x12, A2_OFF(sp)
    lw      x13, A3_OFF(sp)
    lw      x14, A4_OFF(sp)
    lw      x15, A5_OFF(sp)
    lw      x16, A6_OFF(sp)
    lw      x17, A7_OFF(sp)
    lw      x18, S2_OFF(sp)
    lw      x19, S3_OFF(sp)
    lw      x20, S4_OFF(sp)
    lw      x21, S5_OFF(sp)
    lw      x22, S6_OFF(sp)
    lw      x23, S7_OFF(sp)
    lw      x24, S8_OFF(sp)
    lw      x25, S9_OFF(sp)
    lw      x26, S10_OFF(sp)
    lw      x27, S11_OFF(sp)
    lw      x28, T3_OFF(sp)
    lw      x29, T4_OFF(sp)
    lw      x30, T5_OFF(sp)
    lw      x31, T6_OFF(sp)

    addi    sp, sp, FRAME_SIZE
    mret
