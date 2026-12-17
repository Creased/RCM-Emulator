/* x19 = BPMP mailbox, x20 = shared counter on a separate DRAM page,
 * x21 = CPU0 phase, x23 = this secondary's acknowledgement slot.
 * Each phase is acknowledged before the next one is published. */
#define FAIL_IF(cond) mov w17, __LINE__; b.cond report
        .equ CPU_ON, 0xC4000003
        .equ N, 256

        .macro await addr, phase
1:      ldar    w7, [\addr]
        cmp     w7, #\phase
        b.ne    1b
        .endm

        .macro signal addr, phase
        mov     w7, #\phase
        stlr    w7, [\addr]
        .endm

        .text
        .global _start
_start:
        mov     x0, #0x431              /* non-secure AArch64 EL1 */
        msr     scr_el3, x0
        mov     x0, #1 << 31
        msr     hcr_el2, x0
        ldr     x0, =0x30C50830
        msr     sctlr_el1, x0
        mov     x0, #0x3C5
        msr     spsr_el3, x0
        adr     x0, primary
        msr     elr_el3, x0
        eret

primary:
        bl      init
        str     xzr, [x20]
        mov     w8, #64
        bl      increment               /* no other core online yet */
        ldr     x4, [x20]
        cmp     x4, #64
        FAIL_IF(ne)

        mov     x24, #1
start:
        ldr     w0, =CPU_ON
        mov     x1, x24
        adr     x2, secondary
        mov     x3, x24
        smc     #0
        cmp     w0, #0
        FAIL_IF(ne)
        add     x24, x24, #1
        cmp     x24, #4
        b.lo    start

        /* CPU1 writes B then restores A while CPU0 holds an exclusive
         * reservation. Observe both values before attempting the store.
         * A comparison of the final value alone would wrongly succeed. */
        add     x23, x19, #8
        /* Let CPU0 run ahead of CPU1's local slice clock. A timestamp
         * published before the release must still be in CPU1's past. */
        mov     w8, #400
1:      subs    w8, w8, #1
        b.ne    1b
        mrs     x5, cntvct_el0
        str     x5, [x19, #32]
        ldxr    w4, [x20]
        signal  x21, 1
        await   x23, 1
        ldr     w5, [x20]
        cmp     w5, #65
        FAIL_IF(ne)
        signal  x21, 2
        await   x23, 2
        ldr     w5, [x20]
        cmp     w5, w4
        FAIL_IF(ne)
        add     w5, w4, #1
        stxr    w6, w5, [x20]
        cmp     w6, #1
        FAIL_IF(ne)
        ldr     w5, [x20]
        cmp     w5, #64
        FAIL_IF(ne)

        /* Force each secondary to reserve zero. CPU0 commits the first
         * increment before any competing STLXR can run. */
        str     xzr, [x20]
        signal  x21, 3
        mov     w9, #3
        bl      barrier
        mov     w8, #1
        bl      increment
        signal  x21, 4
        mov     w8, #(N - 1)
        bl      increment
        mov     w9, #4
        bl      barrier
        ldr     x4, [x20]
        cmp     x4, #(4 * N)
        FAIL_IF(ne)

        adr     x5, message
        ldr     x6, =0x70006040         /* UART B */
1:      ldrb    w4, [x5], #1
        cbz     w4, done
        str     w4, [x6]
        b       1b
done:
        mov     w17, #1
report:
        stlr    w17, [x19]
park:
        wfe
        b       park

secondary:
        bl      init
        add     x23, x19, x0, lsl #3    /* PSCI context = core ID */
        cmp     x0, #1
        b.ne    compete
        await   x21, 1
        ldr     x4, [x19, #32]
        mrs     x5, cntvct_el0
        cmp     x5, x4
        FAIL_IF(lo)
        mov     w4, #65
        str     w4, [x20]
        signal  x23, 1
        await   x21, 2
        mov     w4, #64
        str     w4, [x20]
        signal  x23, 2
compete:
        await   x21, 3
        ldaxr   x4, [x20]
        cmp     x4, #0
        FAIL_IF(ne)
        signal  x23, 3
        await   x21, 4
        add     x4, x4, #1
        stlxr   w6, x4, [x20]
        cmp     w6, #1
        FAIL_IF(ne)
        mov     w8, #N
        bl      increment
        signal  x23, 4
        b       park

increment:
1:      ldaxr   x4, [x20]
        add     x4, x4, #1
        stlxr   w6, x4, [x20]
        cbnz    w6, 1b
        subs    w8, w8, #1
        b.ne    1b
        ret

barrier:
        add     x10, x19, #8
        add     x11, x19, #32
1:      ldar    w7, [x10]
        cmp     w7, w9
        b.ne    1b
        add     x10, x10, #8
        cmp     x10, x11
        b.lo    1b
        ret

init:
        ldr     x19, =0xA0030000
        add     x20, x19, #4096
        add     x21, x19, #4
        ret
        .ltorg
message:
        .asciz  "atomics done\n"
