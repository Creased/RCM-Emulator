/* BPMP launches the EL0 guest and reports its mailbox even if CPU0 stops. */
typedef unsigned int u32;
#define REG(a) (*(volatile u32 *)(a))
#define CAR(o) REG(0x60006000u + (o))
#define NOW REG(0x60005010u)
#define ENTRY 0xA0000000u
#define MB ((volatile u32 *)0xA0030000u)

extern const unsigned char _binary_cpu0_bin_start[], _binary_cpu0_bin_end[];

static void i2c5(u32 dev, u32 reg, u32 value) {
    REG(0x7000D004u) = dev << 1;
    REG(0x7000D00Cu) = reg | (value << 8);
    REG(0x7000D000u) = 0x202;
}

static void power(u32 part) {
    if (!(REG(0x7000E438u) & (1u << part)))
        REG(0x7000E430u) = (1u << 8) | part;
}

static void text(const char *s) {
    while (*s)
        REG(0x70006040u) = *s++;
}

static void hex(u32 v) {
    for (int n = 28; n >= 0; n -= 4)
        REG(0x70006040u) = "0123456789ABCDEF"[(v >> n) & 15];
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    volatile unsigned char *dst = (volatile unsigned char *)ENTRY;
    for (const unsigned char *p = _binary_cpu0_bin_start; p != _binary_cpu0_bin_end; ++p)
        *dst++ = *p;
    for (unsigned i = 0; i < 10; ++i)
        MB[i] = 0;
    /* Erista power and clocks, as in tests/kernelcpu. */
    i2c5(0x3C, 0x40, 0x1C);
    i2c5(0x3C, 0x3B, 9);
    i2c5(0x1B, 0, 0x80 | 55);
    CAR(0x0E0) = 0x40209C02;
    CAR(0x3B4) = 8;
    CAR(0x440) = 8;
    CAR(0x020) = 0x20008888;
    CAR(0x024) = 1u << 31;
    CAR(0x440) = 1;
    power(0);
    power(15);
    power(14);
    REG(0x60007040u) = 1;
    u32 start = NOW;
    while (!(REG(0x60007040u) & 2) && NOW - start < 10000) {}
    CAR(0x434) = 8;
    REG(0x6000C230u) = ENTRY | 1;
    REG(0x6000C234u) = 0;
    CAR(0x454) = 1u << 29;
    CAR(0x454) = 0x41010001;
    start = NOW;
    while (!MB[0] && NOW - start < 50000) {}
    CAR(0x450) = 0x41010001;
    CAR(0x450) = 1u << 29;
    text("el0 result="); hex(MB[0]);
    text(" svc="); hex(MB[1]);
    text(" irq="); hex(MB[2]);
    text(" read="); hex(MB[3]);
    text(" write="); hex(MB[4]);
    text(" fetch="); hex(MB[5]); text("\n");
    if (MB[0] != 1) {
        text("ELR="); hex(MB[7]); hex(MB[6]);
        text(" FAR="); hex(MB[9]); hex(MB[8]); text("\n");
    }
    i2c5(0x3C, 0x41, 2);
    for (;;) {}
}
