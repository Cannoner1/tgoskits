    .section .head.text, "ax"
    .option norelax
    .option norvc
    .word 0xaedb041d, 0xaedb041d
    .global _head
    .type _head, @function
_head:
    csrci mstatus, 8
    csrr t0, mhartid
    bnez t0, .Lpark
    /* Keep the ROM's flash cache mapping; only use RAM outside its largest partition. */
    lla t0, __data_load
    lla t1, _sdata
    lla t2, _edata
    li t3, 0x40000000
    add t1, t1, t3
    add t2, t2, t3
.Ldata:
    bgeu t1, t2, .Lstack
    lw t4, 0(t0)
    sw t4, 0(t1)
    addi t0, t0, 4
    addi t1, t1, 4
    j .Ldata
.Lstack:
    fence rw, rw
    lla sp, __cpu0_stack_top
    lla t0, __bss_start
    lla t1, __bss_stop
.Lbss:
    bgeu t0, t1, .Lenter
    sw zero, 0(t0)
    addi t0, t0, 4
    j .Lbss
.Lenter:
    tail {rust_entry}
.Lpark:
    wfi
    j .Lpark
    .size _head, . - _head
