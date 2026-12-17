/* Keep the same physical framebuffer, window registers and palette. Each
 * one-shot frame isolates a writer from the other writers and the UI clock. */
typedef unsigned int u32;
#define W(addr) (*(volatile u32 *)(addr))
#define DC(i) W(0x54200000u + (i) * 4)
#define VIC(o) W(0x54340000u + (o))
#define SD(o) W(0x700B0000u + (o))
#define CAR(o) W(0x60006000u + (o))
#define NOW W(0x60005010u)
#define UART 0x70006040u
#define FB 0xC0400100u /* Start and end on partial 4 KiB pages. */
#define SIZE (720 * 1280 * 4)
#define PANEL ((1280u << 16) | 720)
#define ENTRY 0xA0000000u

static void line(const char *s) {
    while (*s)
        W(UART) = (unsigned char)*s++;
    W(UART) = '\n';
}

static void i2c5(u32 dev, u32 reg, u32 val) {
    W(0x7000D004u) = dev << 1;
    W(0x7000D00Cu) = reg | (val << 8);
    W(0x7000D000u) = 0x202;
}

static __attribute__((noreturn)) void finish(const char *msg) {
    line(msg);
    i2c5(0x3C, 0x41, 2);
    for (;;) {}
}

static void frame(void) {
    DC(0x041) = 1u << 24; /* NC_HOST_TRIG */
    u32 start = NOW;
    while (!(DC(0x037) & 2))
        if (NOW - start > 50000)
            finish("FAIL display frame");
    DC(0x037) = 2;
}

static void vic_setup(void) {
    volatile u32 *cfg = (volatile u32 *)0xC0000000u;
    for (u32 i = 0; i < 0x610 / 4; ++i)
        cfg[i] = 0;
    for (u32 i = 0; i < 256; ++i)
        W(0xC0001000u + i * 4) = 0xFFCA713B;
    /* 16x16 pitch X8R8G8B8 copy to 256 consecutive panel pixels. */
    cfg[0x90 / 4] = 1;
    cfg[0x20 / 4] = cfg[0xD0 / 4] = 36;
    cfg[0x24 / 4] = cfg[0xD4 / 4] = (15 << 14) | 15;
    cfg[0x18 / 4] = cfg[0x1C / 4] = cfg[0xB4 / 4] = cfg[0xBC / 4] =
        cfg[0xC0 / 4] = cfg[0xC4 / 4] = 15 << 16;
    VIC(0x1500) = (u32)cfg >> 8;
    VIC(0x150C) = 0xC0001000u >> 8;
    VIC(0x1880) = (FB + 0xE00) >> 8;
    VIC(0x18A0) = 0x1F05;
}

static void sd_read(void) {
    /* CMD17 from the synthetic card directly to 128 other panel pixels. */
    SD(0x30) = 0xFFFFFFFFu;
    SD(0x58) = FB + 0x2E00;
    SD(0x5C) = 0;
    SD(0x04) = (1 << 16) | 0x7200;
    SD(0x08) = 0;
    SD(0x0C) = (17 << 24) | (0x3A << 16) | 0x13;
    if ((SD(0x30) & 0xFFFF8003u) != 3 || W(FB + 0x2E00) != 0xFF4698B1)
        finish("FAIL SDMMC read");
}

static void power(u32 part) {
    if (!(W(0x7000E438u) & (1u << part)))
        W(0x7000E430u) = (1u << 8) | part;
}

static void cpu0_write(void) {
    /* Erista handoff as in tests/ccplex. The A57 performs a single store
     * to the first panel pixel, which doubles as its completion marker. */
    static const u32 code[] = {
        0x180000A1, 0x180000A2, /* ldr w1, FB_literal; ldr w2, colour_literal */
        0xB9000022,             /* str w2, [x1] */
        0xD503205F, 0x17FFFFFF, /* wfe; b .-4 */
        FB, 0xFFABCDEF
    };
    for (u32 i = 0; i < sizeof(code) / 4; ++i)
        W(ENTRY + i * 4) = code[i];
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
    W(0x60007040u) = 1;
    u32 start = NOW;
    while (!(W(0x60007040u) & 2))
        if (NOW - start > 10000)
            finish("FAIL CPU rail");
    CAR(0x434) = 8;
    W(0x6000C230u) = ENTRY | 1;
    W(0x6000C234u) = 0;
    CAR(0x454) = 1u << 29;
    CAR(0x454) = 0x41010001;
    start = NOW;
    while (W(FB) != 0xFFABCDEF)
        if (NOW - start > 50000)
            finish("FAIL CPU0 store");
    CAR(0x450) = 0x41010001;
    CAR(0x450) = 1u << 29;
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    DC(0x032) = 0;
    for (u32 off = 0; off < SIZE; off += 4)
        W(FB + off) = 0xFF112233;
    vic_setup();
    DC(0x409) = PANEL;
    DC(0x039) = 2;
    DC(0x037) = 2;
    DC(0x042) = 1 << 4;
    DC(0x703) = 0xC;
    DC(0x705) = PANEL;
    DC(0x706) = (1280 << 16) | (720 * 4);
    DC(0x70A) = 720 * 4;
    DC(0x800) = FB;
    DC(0x700) = 1u << 30;
    DC(0x041) = 0x300;
    DC(0x041) = 3;

    line("writes ready");
    u32 start = NOW;
    while (!(W(UART + 0x14) & 1))
        if (NOW - start > 500000)
            finish("FAIL snapshot setup");
    if (W(UART) != 'G')
        finish("FAIL snapshot acknowledgement");

    DC(0x032) = 2 << 5;
    frame();                            /* Initial scanout. */
    frame();                            /* No writes. */
    W(FB + SIZE - 4) = 0xFF771122;
    frame();
    *(volatile unsigned char *)(FB + SIZE - 4) = 0x66;
    frame();                            /* Same page again, single byte. */
    VIC(0x1400) = 1;                   /* Both DMA writes span two pages. */
    frame();
    sd_read();
    frame();
    W(0xC1000000u) = 1;                /* Unrelated RAM stays off-screen. */
    frame();
    cpu0_write();
    frame();
    frame();
    finish("writes done");
}
