/* Stage 1, 39-bit VA, 4 KiB granule. Place aliases above 4 GiB so
 * truncating FAR or treating VA as PA cannot pass the test. */
        .equ MBOX,  0xA0030000
        .equ L1,    0xA0010000
        .equ L2,    0xA0011000
        .equ L3,    0xA0012000
        .equ PAGE,  0x403              /* level 3, AF, EL1 read/write */
        .equ RO,    0x80

        .text
        .global _start
_start:
        mov     x0, #0x431             /* Non-secure AArch64 at EL1. */
        msr     scr_el3, x0
        mov     x0, #(1 << 31)
        msr     hcr_el2, x0
        ldr     x0, =0x30C50830
        msr     sctlr_el1, x0
        mov     x0, #0x3C5
        msr     spsr_el3, x0
        adr     x0, el1
        msr     elr_el3, x0
        eret
el1:
        ldr     x1, =MBOX
        adr     x0, vectors
        msr     vbar_el1, x0
        ldr     x2, =L1
        mov     x3, x2
        mov     x4, #768
1:      stp     xzr, xzr, [x3], #16
        subs    x4, x4, #1
        b.ne    1b
        ldr     x0, =0x80000401        /* Identity map code, tables, mailbox. */
        str     x0, [x2, #16]
        ldr     x0, =L2 + 3
        str     x0, [x2, #32]          /* 0x100000000 */
        ldr     x3, =L2
        ldr     x0, =L3 + 3
        str     x0, [x3]
        ldr     x4, =L3                /* Slot 0 deliberately invalid. */
        ldr     x0, =0xA0021000 + PAGE + RO
        str     x0, [x4, #8]
        ldr     x0, =0x30000000 + PAGE /* Slot 2 translates, PA has no RAM. */
        str     x0, [x4, #16]
        mov     x0, #0x44
        msr     mair_el1, x0
        ldr     x0, =0x80990019        /* T0SZ=25, EPD1=1, IPS=32 */
        msr     tcr_el1, x0
        msr     ttbr0_el1, x2
        dsb     sy
        isb
        tlbi    vmalle1
        dsb     sy
        isb
        mrs     x0, sctlr_el1
        orr     x0, x0, #1
        msr     sctlr_el1, x0
        isb
        mrs     x0, sctlr_el1
        tbz     x0, #0, failed
        mov     w5, #0                 /* Successful repairs so far. */
        mov     w0, #1
        str     w0, [x1, #4]           /* MMU enabled. */
#ifdef PHYSICAL
        ldr     x6, =0x100002078
        ldr     w7, [x6]               /* Must stop here, no EL1 abort. */
        b       failed
#else
        /* A post-indexed instruction updates its base only on success.
         * Verify the original base in the handler and exactly +4 on return. */
        ldr     x6, =0x100000128
        ldr     x7, =0xA0020128
        mov     w8, #0xBEEF
        str     w8, [x7]
        adr     x9, missing
        mov     x10, x6
        ldr     x11, =0xA0020000 + PAGE
        ldr     w12, =0x96000007       /* Same EL, read, translation L3. */
        mov     w13, #0
        mov     w14, wzr
missing:
        ldr     w14, [x6], #4
        cmp     w14, w8
        b.ne    failed
        add     x10, x10, #4
        cmp     x6, x10
        b.ne    failed
        cmp     w5, #1
        b.ne    failed

        ldr     x6, =0x100001ABC
        ldr     x7, =0xA0021ABC
        str     wzr, [x7]
        ldr     w14, [x6]              /* Read succeeds, same alias is RO. */
        cbnz    w14, failed
        adr     x9, readonly
        mov     x10, x6
        ldr     x11, =0xA0021000 + PAGE
        ldr     w12, =0x9600004F       /* Same EL, write, permission L3. */
        mov     w13, #1
readonly:
        str     w8, [x6], #4
        ldr     w14, [x7]
        cmp     w14, w8
        b.ne    failed
        add     x10, x10, #4
        cmp     x6, x10
        b.ne    failed
        cmp     w5, #2
        b.ne    failed

        /* Linux's futex probe recovers through an exception-table fixup
         * instead of mapping NULL. The fault must leave w7 untouched. */
        mov     x4, xzr
        mov     w7, #0xCAFE
        mov     x10, x4
        adr     x9, probe
        ldr     w12, =0x96000005       /* Same EL, read, translation L1. */
        mov     w13, #2
probe:
        ldxr    w7, [x4]
        b       failed
fixup:
        mov     w0, #0xCAFE
        cmp     w7, w0
        b.ne    failed
        mov     w0, #1
        b       report
#endif
failed:
        mov     w0, #2
report:
        str     w0, [x1]
2:      wfe
        b       2b

sync:
        mrs     x20, esr_el1
        mrs     x21, far_el1
        mrs     x22, elr_el1
        stp     x21, x22, [x1, #16]
        str     w20, [x1, #32]
#ifdef PHYSICAL
        b       failed
#else
        cmp     w5, w13
        b.ne    failed
        cmp     x21, x10
        b.ne    failed
        cmp     x22, x9
        b.ne    failed
        ldr     w23, =0xFE0004FF       /* EC, IL, FnV, S1PTW, WnR, DFSC. */
        and     w20, w20, w23
        cmp     w20, w12
        b.ne    failed
        cmp     w5, #2
        b.eq    fixup_probe
        cmp     x6, x10
        b.ne    failed
        cbz     w5, 3f
        ldr     w23, [x7]              /* Faulting store did not retire. */
        cbnz    w23, failed
        str     w20, [x1, #36]
        b       4f
3:      str     w20, [x1, #8]
4:      str     x11, [x4, x5, lsl #3]
        add     w5, w5, #1
        str     w5, [x1, #12]
        dsb     ishst
        tlbi    vmalle1
        dsb     ish
        isb
        eret                            /* ELR unchanged, retry exactly once. */
fixup_probe:
        str     w20, [x1, #40]
        adr     x23, fixup
        msr     elr_el1, x23
        eret
#endif
        .ltorg
        .balign 2048
vectors:
        .skip   0x200
        b       sync
