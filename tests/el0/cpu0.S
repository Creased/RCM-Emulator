/* CPU0, entered at EL3. The EL0 program and EL1 handlers use different
 * stacks. With translation enabled, every user address is above 4 GiB. */
#define FAIL_IF(cond) mov w17, __LINE__; b.cond report
        .equ KERNEL, 0xA0000000
#ifdef EL0_MMU
        .equ USER, 0x100000000
#else
        .equ USER, KERNEL
#endif
        .equ GICD, 0x50041000
        .equ GICC, 0x50042000
        .text
        .global _start
_start:
        mov     x0, #0x431              /* nonsecure AArch64 */
        msr     scr_el3, x0
        mov     x0, #1 << 31
        msr     hcr_el2, x0
        mov     x0, #3
        msr     cnthctl_el2, x0
        msr     cntvoff_el2, xzr
        ldr     x0, =0x30C50830
        msr     sctlr_el1, x0
        mov     x0, #0x3C5
        msr     spsr_el3, x0
        adr     x0, el1
        msr     elr_el3, x0
        eret

el1:
        ldr     x19, =USER + 0x30000    /* result mailbox */
        ldr     x20, =KERNEL + 0x40000
        mov     sp, x20
        ldr     x21, =USER + 0x50000
        msr     sp_el0, x21
        adr     x0, vectors
        msr     vbar_el1, x0
#ifdef EL0_MMU
        /* 39-bit TTBR0, 4 KiB pages. Identity-map EL1 code and GIC as
         * 1 GiB blocks. Only the first 2 MiB of USER is mapped for EL0. */
        ldr     x1, =KERNEL + 0x10000
        mov     x2, x1
        mov     w3, #512
1:      stp     xzr, xzr, [x2], #16
        subs    w3, w3, #1
        b.ne    1b
        ldr     x2, =0x40000401
        ldr     x3, =0x80000401
        stp     x2, x3, [x1, #8]
        add     x2, x1, #4096
        orr     x3, x2, #3
        str     x3, [x1, #32]
        ldr     x3, =KERNEL + 0x441    /* AF, EL0 read/write */
        str     x3, [x2]
        mov     x0, #0x44
        msr     mair_el1, x0
        ldr     x0, =0x80990019
        msr     tcr_el1, x0
        msr     ttbr0_el1, x1
        dsb     sy
        isb
        tlbi    vmalle1
        dsb     sy
        isb
        mrs     x0, sctlr_el1
        orr     x0, x0, #1
        msr     sctlr_el1, x0
        isb
#endif
        ldr     x22, =GICC
        ldr     x1, =GICD
        mov     w2, #1
        str     w2, [x1]
        mov     w3, #1 << 27            /* virtual timer PPI */
        str     w3, [x1, #0x100]
        mov     w3, #0xFF
        str     w3, [x22, #4]
        str     w2, [x22]
        mov     w23, wzr                /* IRQ count */
        mov     x0, #0x340              /* EL0t, IRQ unmasked */
        msr     spsr_el1, x0
        adr     x0, user
#ifdef EL0_MMU
        ldr     x1, =USER - KERNEL
        add     x0, x0, x1
#endif
        msr     elr_el1, x0
        eret

user:
        mov     x14, #0xBA5E
        str     x14, [sp, #-16]!        /* SP_EL0 must be saved at trap time */
        adr     x9, returned
        ldr     w11, =0x5600A51C
        mov     w0, #41
        svc     #0xA51C
returned:
        cmp     w0, #42
        FAIL_IF(ne)
        adr     x9, spin
spin:   cbz     w23, spin               /* IRQ ELR must point here */
        cmp     w23, #1
        FAIL_IF(ne)
#ifdef EL0_MMU
        /* The synchronous handler checks the precise fault PC and FAR,
         * then redirects ELR to the matching exception-table fixup. */
        mov     w13, #3
        ldr     x10, =0x100201128
        ldr     w11, =0x92000006        /* L2 translation fault, read */
        adr     x9, load
        adr     x12, load_fix
        mov     w15, #0x321
load:   ldr     w15, [x10]
        b       missed
load_fix:
        cmp     w15, #0x321
        FAIL_IF(ne)
        mov     w13, #4
        add     x10, x10, #4
        ldr     w11, =0x92000046        /* write */
        adr     x9, store
        adr     x12, store_fix
store:  str     w15, [x10]
        b       missed
store_fix:
        /* A stack frame can land on a new page before the first syscall.
         * The trapping pair must leave its base and destinations intact. */
        ldr     x10, =0x100201100
        add     x16, x10, #16
        adr     x9, pair_store
        adr     x12, pair_store_fix
pair_store:
        stp     x29, x30, [x16, #-16]!
        b       missed
pair_store_fix:
        sub     x4, x16, #16
        cmp     x4, x10
        FAIL_IF(ne)
        mov     w13, #3
        ldr     w11, =0x92000006
        adr     x9, pair_load
        adr     x12, pair_load_fix
pair_load:
        ldp     w15, w16, [x10], #8
        b       missed
pair_load_fix:
        cmp     w15, #0x321
        FAIL_IF(ne)
        sub     x4, x16, #16
        cmp     x4, x10
        FAIL_IF(ne)
        /* The first word is backed, the second starts an unmapped page.
         * FAR must name that second word. */
        ldr     x10, =0x100200000
        sub     x16, x10, #8
        adr     x9, pair_cross
        adr     x12, pair_cross_fix
pair_cross:
        ldp     x6, x7, [x16]
        b       missed
pair_cross_fix:
        mov     w13, #5
        ldr     x10, =0x100400000
        ldr     w11, =0x82000006        /* instruction fetch */
        mov     x9, x10
        adr     x12, fetch_fix
        br      x10
missed:
        mov     w17, __LINE__
        b       report
fetch_fix:
#endif
        ldr     x1, [sp], #16
        cmp     x1, x14
        FAIL_IF(ne)
        cmp     sp, x21
        FAIL_IF(ne)
        mov     w17, #1
report:
        str     w17, [x19]
1:      b       1b

/* Used by both lower-EL vectors. Check the hardware-selected stack and
 * the saved user SP before using the kernel stack for the handler. */
entry:
        mrs     x2, elr_el1
        mrs     x3, far_el1
        stp     x2, x3, [x19, #24]
        cmp     x2, x9
        FAIL_IF(ne)
        mrs     x4, CurrentEL
        cmp     x4, #4
        FAIL_IF(ne)
        mrs     x4, SPSel
        cmp     x4, #1
        FAIL_IF(ne)
        cmp     sp, x20
        FAIL_IF(ne)
        mrs     x4, sp_el0
        add     x4, x4, #16
        cmp     x4, x21
        FAIL_IF(ne)
        mrs     x4, spsr_el1
        and     x4, x4, #0x3FF
        cmp     x4, #0x340
        FAIL_IF(ne)
        mrs     x4, daif
        cmp     x4, #0x3C0
        FAIL_IF(ne)
        str     x30, [sp, #-16]!
        ldr     x30, [sp], #16
        ret

sync:
        bl      entry
        mrs     x1, esr_el1
#ifdef EL0_MMU
        cbnz    w23, abort
#endif
        str     w1, [x19, #4]
        cmp     w1, w11
        FAIL_IF(ne)
        add     w0, w0, #1              /* syscall result */
        mov     x1, #19200              /* one millisecond */
        msr     cntv_tval_el0, x1
        mov     x1, #1
        msr     cntv_ctl_el0, x1
        eret

irq:
        bl      entry
        ldr     w1, [x22, #12]
        str     w1, [x19, #8]
        cmp     w1, #27
        FAIL_IF(ne)
        msr     cntv_ctl_el0, xzr
        str     w1, [x22, #16]
        add     w23, w23, #1
        eret

#ifdef EL0_MMU
abort:
        cmp     x3, x10
        FAIL_IF(ne)
        ldr     w4, =0xFE0004FF         /* EC, IL, FnV, S1PTW, WnR, FSC */
        and     w1, w1, w4
        str     w1, [x19, x13, lsl #2]
        cmp     w1, w11
        FAIL_IF(ne)
        msr     elr_el1, x12
        eret
#endif
        .ltorg
        .balign 2048
vectors:
        .skip   0x400
        b       sync
        .balign 0x80
        b       irq
