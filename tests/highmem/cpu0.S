/* CPU0 starts in EL3 with translation disabled. Its first high load
 * must stop here if only the 32-bit physical address range is backed. */
        .text
        .global _start
_start:
        ldr     x0, =0xA0030000
        ldr     x1, =0x100000000
        ldr     x2, =0x14000C000
        ldr     x3, =0x17FFFFFFC
        mov     w4, #1
        str     w4, [x0, #4]           /* tell BPMP CPU0 reached the probe */
        dsb     sy
        ldr     w5, [x1]
        ldr     w6, =0x48474948        /* "HIGH", second half of split load */
        cmp     w5, w6
        b.ne    failed
        ldr     w5, [x1, #4]
        cbnz    w5, failed             /* untouched RAM must be zero */
        ldr     w5, [x2]
        str     w5, [x0, #8]
        ldr     w6, =0x41544144        /* "DATA", little endian */
        cmp     w5, w6
        b.ne    failed

        ldr     w4, =0xCAFE0001
        ldr     w5, =0xCAFE0002
        ldr     w6, =0xCAFE0003
        str     w4, [x1]
        str     w5, [x2]
        str     w6, [x3]
        dsb     sy
        ldr     w7, [x1]
        ldr     w8, [x2]
        ldr     w9, [x3]
        str     w7, [x0, #12]
        stp     w8, w9, [x0, #16]
        cmp     w7, w4
        b.ne    failed
        cmp     w8, w5
        b.ne    failed
        cmp     w9, w6
        b.ne    failed
        mov     w4, #1
        b       finish
failed:
        mov     w4, #2
finish:
        stlr    w4, [x0]
1:      wfe
        b       1b
