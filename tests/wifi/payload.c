/* BPMP loader. The A57 performs all downstream PCIe transactions. */
typedef unsigned int u32;
#define REG(a) (*(volatile u32 *)(a))
#define CAR(off) REG(0x60006000u + (off))
#define NOW REG(0x60005010u)
#define ENTRY 0xA0000000u
#define DONE REG(0xA0030000u)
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

static __attribute__((noreturn)) void finish(const char *msg) {
    while (*msg)
        REG(0x70006040u) = *msg++;
    REG(0x70006040u) = '\n';
    i2c5(0x3C, 0x41, 2);
    for (;;) {}
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    volatile unsigned char *dst = (volatile unsigned char *)ENTRY;
    for (const unsigned char *p = _binary_cpu0_bin_start; p != _binary_cpu0_bin_end; ++p)
        *dst++ = *p;
    DONE = 0;
    if (REG(0x7000FA40u) & 1) {       /* ODM28_B01, retail MAX77812 */
        i2c5(0x33, 0x26, 110);        /* M4 CPU, 800 mV */
        i2c5(0x33, 0x06, 1 << 6);
    } else {
        i2c5(0x3C, 0x40, 0x1C);       /* MAX77620 GPIO5 */
        i2c5(0x3C, 0x3B, 9);
        i2c5(0x1B, 0, 0x80 | 55);     /* MAX77621 CPU rail */
    }
    CAR(0x0E0) = 0x40209C02;          /* PLLX */
    CAR(0x3B4) = 8;                   /* MSELECT */
    CAR(0x440) = 8;
    CAR(0x020) = 0x20008888;
    CAR(0x024) = 1u << 31;
    CAR(0x440) = 1;                   /* CPUG */
    power(0);
    power(15);
    power(14);
    REG(0x60007040u) = 1;             /* RAM repair */
    u32 start = NOW;
    while (!(REG(0x60007040u) & 2))
        if (NOW - start > 10000)
            finish("FAIL wifi CPU rail");
    CAR(0x434) = 8;
    if (REG(0x010038F8u) != 0xFFFFFFFFu)
        finish("FAIL BPMP accessed PCIe");
    REG(0x6000C230u) = ENTRY | 1;
    REG(0x6000C234u) = 0;
    CAR(0x454) = 1u << 29;
    CAR(0x454) = 0x41010001;
    start = NOW;
    while (!DONE && NOW - start < 500000) {}
    CAR(0x450) = 0x41010001;
    CAR(0x450) = 1u << 29;
    finish(DONE == 1 ? "wifi guest done" : "FAIL wifi CPU0");
}
