/* BPMP launches the EL3 shim and bounds the complete four-core test. */
typedef unsigned int u32;
#define W(addr) (*(volatile u32 *)(addr))
#define CAR(o) W(0x60006000u + (o))
#define NOW W(0x60005010u)
#define ENTRY 0xA0000000u
#define MAIL ((volatile u32 *)0xA0030000u)
extern const unsigned char _binary_cpu0_bin_start[], _binary_cpu0_bin_end[];

static void i2c5(u32 dev, u32 reg, u32 value) {
    W(0x7000D004u) = dev << 1;
    W(0x7000D00Cu) = reg | (value << 8);
    W(0x7000D000u) = 0x202;
}

static void power(u32 part) {
    if (!(W(0x7000E438u) & (1u << part)))
        W(0x7000E430u) = (1u << 8) | part;
}

static void text(const char *s) {
    while (*s)
        W(0x70006040u) = *s++;
}

static void hex(u32 v) {
    for (int n = 28; n >= 0; n -= 4)
        W(0x70006040u) = "0123456789ABCDEF"[(v >> n) & 15];
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    volatile unsigned char *dst = (volatile unsigned char *)ENTRY;
    for (const unsigned char *p = _binary_cpu0_bin_start; p != _binary_cpu0_bin_end; ++p)
        *dst++ = *p;
    for (unsigned i = 0; i < 8; ++i)
        MAIL[i] = 0;
    if (W(0x7000FA40u) & 1) {
        i2c5(0x33, 0x26, 110);  /* Mariko MAX77812 */
        i2c5(0x33, 0x06, 1 << 6);
    } else {
        i2c5(0x3C, 0x40, 0x1C); /* Erista MAX77620 / MAX77621 */
        i2c5(0x3C, 0x3B, 9);
        i2c5(0x1B, 0, 0x80 | 55);
    }
    CAR(0x0E0) = 0x40209C02;
    CAR(0x3B4) = 8;
    CAR(0x440) = 8;
    CAR(0x020) = 0x20008888;
    CAR(0x024) = 1u << 31;
    CAR(0x440) = 1;
    power(0);
    power(15);
    power(14);
    W(0x60007040u) = 1;
    u32 start = NOW;
    while (!(W(0x60007040u) & 2) && NOW - start < 10000) {}
    CAR(0x434) = 8;
    W(0x6000C230u) = ENTRY | 1;
    W(0x6000C234u) = 0;
    CAR(0x454) = 1u << 29;
    CAR(0x454) = 0x41010001;
    start = NOW;
    while (!MAIL[0] && NOW - start < 100000) {}
    CAR(0x450) = 0x41010001;
    CAR(0x450) = 1u << 29;
    if (MAIL[0] == 1) {
        text("smp done\n");
    } else {
        text("FAIL smp line="); hex(MAIL[0]);
        text(" round="); hex(MAIL[1]);
        for (unsigned i = 1; i < 4; ++i) {
            text(" "); hex(MAIL[2*i+1]); hex(MAIL[2*i]);
        }
        text("\n");
    }
    i2c5(0x3C, 0x41, 2);
    for (;;) {}
}
