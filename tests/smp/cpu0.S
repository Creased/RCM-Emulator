/* Four A57s sharing a DRAM mailbox. CPU0 runs two complete online/offline
 * cycles, first via SMC64 then via SMC32. On failure return this source line. */
#define FAIL_IF(cond) mov w17, __LINE__; b.cond report
        .equ CPU_ON,   0xC4000003
        .equ AFFINITY, 0xC4000004
        .equ CPU_OFF,  0x84000002
        .equ VTIMER,   27
        .text
        .global _start
_start:
        mov     x0, #0x431              /* SCR_EL3.RW | NS | RES1 */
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
        adr     x0, primary
        msr     elr_el3, x0
        eret

primary:
        bl      init
        cmp     x22, #0
        FAIL_IF(ne)
        mov     w4, #1
        str     w4, [x20]               /* GICD_CTLR */
        ldr     w0, =CPU_ON
        mov     x1, #4                  /* no fifth CPU */
        adr     x2, secondary
        smc     #0
        cmn     w0, #2
        FAIL_IF(ne)
        ldr     w0, =CPU_ON
        mov     x1, #1
        adr     x2, secondary
        add     x2, x2, #1              /* not instruction aligned */
        smc     #0
        cmn     w0, #9
        FAIL_IF(ne)

        mov     w23, #1
round:
        str     w23, [x19, #4]
        stp     xzr, xzr, [x19, #8]
        str     xzr, [x19, #24]
        mov     x27, #0xAA000000
        add     x27, x27, x23
        msr     cntv_cval_el0, x27      /* CPU0 timer stays disabled */
        mov     x24, #1
start_cpu:
        bl      affinity
        cmp     w0, #1                  /* OFF */
        FAIL_IF(ne)
        bl      start
        cmp     w0, #0
        FAIL_IF(ne)
        add     x24, x24, #1
        cmp     x24, #4
        b.lo    start_cpu

        mov     x24, #1
ready:
        add     x4, x19, x24, lsl #3
1:      ldar    x5, [x4]
        cbz     x5, 1b
        orr     x6, x24, x23, lsl #12
        cmp     w23, #1
        b.ne    2f
        orr     x6, x6, #1 << 36        /* SMC32 must truncate this bit */
2:      cmp     x5, x6
        FAIL_IF(ne)
        bl      affinity
        cmp     w0, #0                  /* ON */
        FAIL_IF(ne)
        bl      start
        cmn     w0, #4                  /* ALREADY_ON */
        FAIL_IF(ne)
        add     x24, x24, #1
        cmp     x24, #4
        b.lo    ready

        ldr     w4, =0x000E0005         /* SGI 5 to CPU1, CPU2, CPU3 */
        str     w4, [x20, #0xF00]
        mov     w25, #0xE
acks:
        bl      take
        and     w4, w0, #0x3FF
        cmp     w4, #7                  /* three senders, same SGI */
        FAIL_IF(ne)
        lsr     w4, w0, #10
        mov     w5, #1
        lsl     w5, w5, w4
        tst     w25, w5
        FAIL_IF(eq)
        bic     w25, w25, w5
        str     w0, [x21, #0x10]        /* GICC_EOIR includes sender */
        cbnz    w25, acks
        ldr     w4, [x20, #0x100]
        tst     w4, #1 << VTIMER        /* CPU2's enable is private */
        FAIL_IF(ne)
        mrs     x4, cntv_cval_el0
        cmp     x4, x27                 /* so is its compare register */
        FAIL_IF(ne)
        ldr     w4, =0x000E0006         /* SGI 6 releases the secondaries */
        str     w4, [x20, #0xF00]
        mov     x24, #1
offline:
        wfe
        bl      affinity
        cbz     w0, offline
        cmp     w0, #1
        FAIL_IF(ne)
        add     x24, x24, #1
        cmp     x24, #4
        b.lo    offline
        add     w23, w23, #1
        cmp     w23, #2
        b.ls    round
        mov     w17, #1                 /* complete */
        b       report

start:
        ldr     w0, =CPU_ON
        adr     x2, secondary
        orr     x3, x24, x23, lsl #12
        orr     x3, x3, #1 << 36
        b       invoke
affinity:
        ldr     w0, =AFFINITY
        mov     x2, #0
invoke:
        mov     x1, x24
        cmp     w23, #1
        b.eq    1f
        bic     w0, w0, #1 << 30        /* second round SMC32 */
1:      smc     #0
        ret

secondary:
        mov     x26, x0
        bl      init
        cmp     x22, #0
        FAIL_IF(eq)
        add     x4, x19, x22, lsl #3
        stlr    x26, [x4]               /* signal ready with PSCI context */
        bl      take
        cmp     w0, #5
        FAIL_IF(ne)
        str     w0, [x21, #0x10]
        cmp     x22, #2
        b.ne    reply
        mov     w4, #1 << VTIMER
        str     w4, [x20, #0x100]
        mov     x4, #19200              /* virtual timer fires in 1 ms */
        msr     cntv_tval_el0, x4
        mov     x4, #1
        msr     cntv_ctl_el0, x4
        bl      take
        cmp     w0, #VTIMER
        FAIL_IF(ne)
        msr     cntv_ctl_el0, xzr
        str     w0, [x21, #0x10]
reply:
        ldr     w4, =0x00010007         /* SGI 7 back to CPU0 */
        str     w4, [x20, #0xF00]
        bl      take
        cmp     w0, #6
        FAIL_IF(ne)
        str     w0, [x21, #0x10]
        ldr     w0, =CPU_OFF
        smc     #0
        mov     w17, __LINE__           /* CPU_OFF cannot return */
report:
        str     w17, [x19]
1:      wfe
        b       1b

/* x19 mailbox, x20 GICD, x21 GICC, x22 local CPU ID. Each boot must
 * start with its own interrupt interface reset, including a restarted CPU2. */
init:
        ldr     x19, =0xA0030000
        ldr     x20, =0x50041000
        ldr     x21, =0x50042000
        mrs     x4, CurrentEL
        cmp     x4, #4
        FAIL_IF(ne)
        mrs     x4, daif
        cmp     x4, #0x3C0
        FAIL_IF(ne)
        mrs     x4, sctlr_el1
        tst     x4, #1
        FAIL_IF(ne)
        mrs     x4, mpidr_el1
        eor     x22, x4, #1 << 31
        cmp     x22, #3
        FAIL_IF(hi)
        ldr     w4, [x20, #0x800]
        ldr     w5, =0x01010101
        lsl     w5, w5, w22
        cmp     w4, w5
        FAIL_IF(ne)
        ldr     w4, [x20, #0x100]
        tst     w4, #1 << VTIMER
        FAIL_IF(ne)
        ldr     w4, [x21]
        cmp     w4, #0
        FAIL_IF(ne)
        adr     x4, vectors
        msr     vbar_el1, x4
        isb
        mov     w4, #0xFF
        str     w4, [x21, #4]           /* GICC_PMR */
        mov     w4, #1
        str     w4, [x21]
        ret

/* Unmask for precisely one interrupt. The caller checks and EOIs its token. */
take:
        mov     w0, #0
        msr     daifclr, #2
1:      cbnz    w0, 2f
        wfi
        b       1b
2:      ret
        .ltorg

        .balign 2048
vectors:
        .skip   0x280                  /* EL1h IRQ */
        ldr     w0, [x21, #0x0C]       /* GICC_IAR */
        mrs     x4, spsr_el1
        orr     x4, x4, #0x80
        msr     spsr_el1, x4
        eret
