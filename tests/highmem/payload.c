/* BPMP launches the A57 DRAM probe and reports its mailbox even if CPU0 stops. */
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
    for (unsigned i = 0; i < 6; ++i)
        MB[i] = 0;
    /* Alias guards at the same offsets in the low 2 GiB plus the
     * truncated IRAM address of the host-loaded four-byte fixture. */
    REG(0x80000000u) = 0xA5000001;
    REG(0xC000C000u) = 0xA5000002;
    if (REG(0xFFFFFFFCu) == 0x21574F4C)
        text("highmem split LOW!\n");
    REG(0xFFFFFFFCu) = 0xA5000003;
    REG(0x4000C000u) = 0xA5000004;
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
    text("highmem start="); hex(MB[1]);
    text(" result="); hex(MB[0]);
    text(" loaded="); hex(MB[2]);
    text(" first="); hex(MB[3]);
    text(" middle="); hex(MB[4]);
    text(" last="); hex(MB[5]); text("\n");
    if (REG(0x80000000u) == 0xA5000001 && REG(0xC000C000u) == 0xA5000002 &&
        REG(0xFFFFFFFCu) == 0xA5000003 && REG(0x4000C000u) == 0xA5000004)
        text("highmem low guards OK\n");
    else
        text("FAIL highmem low alias\n");
    i2c5(0x3C, 0x41, 2);
    for (;;) {}
}
