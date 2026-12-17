/* Freestanding BPMP checks for the two display heads, legacy scanout and CMU.
 * The host queues its captures before sending 'G'. No host clock is needed. */
typedef unsigned int u32;

#define WORD(addr) (*(volatile u32 *)(addr))
#define NOW WORD(0x60005010u)
#define UART 0x70006040u
#define A ((volatile u32 *)0x54200000u)
#define B ((volatile u32 *)0x54240000u)

enum {
    SYNCPT = 0x028, COMMAND = 0x032, STATUS = 0x037, MASK = 0x038, ENABLE = 0x039,
    STATE = 0x041, SELECT = 0x042, ACTIVE = 0x409,
    STOP = 0, CONTINUOUS = 1 << 5, ONE_SHOT = 2 << 5, TRIGGER = 1 << 24,
    END = 2, BLANK = 4, BOTH = END | BLANK, PANEL = (1280 << 16) | 720
};

static void log_line(const char *s) {
    while (*s)
        WORD(UART) = (unsigned char)*s++;
    WORD(UART) = '\n';
}

static __attribute__((noreturn)) void finish(const char *result) {
    log_line(result);
    /* Power off through the PMIC on I2C5. */
    WORD(0x7000D004u) = 0x78;
    WORD(0x7000D00Cu) = 0x0241;
    WORD(0x7000D000u) = 0x202;
    for (;;) {}
}

static inline void wait_us(u32 us) {
    u32 start = NOW;
    while (NOW - start < us) {}
}

#if SCENARIO != 1
static void arm_captures(void) {
    log_line("p2 ready");
    u32 start = NOW;
    while (!(WORD(UART + 0x14) & 1))
        if (NOW - start > 500000)
            finish("FAIL script did not arm captures");
    if (WORD(UART) != 'G')
        finish("FAIL script acknowledgement");
}
#endif

#if SCENARIO == 1 || SCENARIO == 2
#define VIC_DST ((volatile u32 *)0xC0002000u)
#define VIC_LOAD WORD(0x543418A0u)

static void compose(u32 expected, const char *why) {
    WORD(0x54341400u) = 1;
    for (u32 i = 0; i < 256; ++i)
        if ((VIC_DST[i] & 0xFFFFFFu) != expected)
            finish(why);
}

/* Pitch copy. Case 1 only composes after a valid load. Case 2 first
 * exercises the permissive path, then switches to explicit loads. */
static void vic_copy(void) {
    volatile u32 *cfg = (volatile u32 *)0xC0000000u;
    volatile u32 *src = (volatile u32 *)0xC0001000u;
    for (u32 i = 0; i < 256; ++i)
        src[i] = 0xFFCA713Bu;
    for (u32 i = 0; i < 0x610 / 4; ++i)
        cfg[i] = 0;
    cfg[0x90 / 4] = 1;                 /* Slot 0 enabled. */
    cfg[0x20 / 4] = cfg[0xD0 / 4] = 36; /* X8R8G8B8. */
    cfg[0x24 / 4] = cfg[0xD4 / 4] = (15 << 14) | 15;
    cfg[0x18 / 4] = cfg[0x1C / 4] = cfg[0xB4 / 4] = cfg[0xBC / 4] =
        cfg[0xC0 / 4] = cfg[0xC4 / 4] = 15 << 16; /* Inclusive right/bottom. */
    WORD(0x54341500u) = (u32)cfg >> 8;
    WORD(0x5434150Cu) = (u32)src >> 8;
    WORD(0x54341880u) = (u32)VIC_DST >> 8;
    if (SCENARIO == 2)
        compose(0xCA713Bu, "FAIL VIC without configuration load");

    for (u32 i = 0; i < 256; ++i)
        VIC_DST[i] = 0;
    VIC_LOAD = 0x1F05;
    cfg[0x90 / 4] = 0; /* The loaded slot stays enabled until the next load. */
    compose(0xCA713Bu, "FAIL VIC did not latch configuration");
    for (u32 i = 0; i < 256; ++i)
        VIC_DST[i] = 0;
    VIC_LOAD = 0x1F05;
    compose(0, "FAIL VIC copied from disabled slot");
    cfg[0x90 / 4] = 1;
    VIC_LOAD = 0x1F05;
    compose(0xCA713Bu, "FAIL VIC did not restore slot");
}
#endif

#if SCENARIO == 1
static void clocks(void) {
    enum { CLK = 0x60006000, PLLD = 0xD0, PLLD_MISC = 0xDC };
    const u32 enable = 1u << 30, lock = 1u << 27, cx_lock = 1u << 26;
    u32 d = WORD(CLK + PLLD), misc = WORD(CLK + PLLD_MISC);
    const u32 rate = (3u << 20) | (33u << 11) | 1u;
    if ((d & (enable | lock)) != (enable | lock) || !(d & 0xFF))
        finish("FAIL PLLD boot clock");
    WORD(CLK + PLLD) = rate | lock;
    if (WORD(CLK + PLLD) != rate)
        finish("FAIL disabled PLLD locked");
    WORD(CLK + PLLD_MISC) = misc | (1u << 20);
    WORD(CLK + PLLD) = rate | enable;
    if (WORD(CLK + PLLD) != (rate | enable))
        finish("FAIL PLLD locked in IDDQ");
    WORD(CLK + PLLD_MISC) = misc & ~(1u << 20);
    if (WORD(CLK + PLLD) != (rate | enable | lock))
        finish("FAIL PLLD rate or lock readback");
    WORD(CLK + PLLD) = d;
    WORD(CLK + PLLD_MISC) = misc;

    const u32 bases[] = {0x4E8, 0x4FC, 0x6A4};
    for (u32 i = 0; i < 3; ++i) {
        u32 base = CLK + bases[i];
        u32 freq = WORD(base), reset = WORD(base + 4), iddq = WORD(base + 8);
        WORD(base) = freq | enable | cx_lock;
        if (WORD(base) & cx_lock)
            finish("FAIL PLL locked before reset release");
        WORD(base + 4) = reset & ~enable;
        if (WORD(base) & cx_lock)
            finish("FAIL PLL locked in IDDQ");
        WORD(base + 8) = iddq & ~lock;
        if ((WORD(base) & (lock | cx_lock)) != cx_lock)
            finish("FAIL PLLC2/3 or PLLA1 missing base LOCK");
        WORD(base) = freq;
        if (WORD(base) & cx_lock)
            finish("FAIL disabled PLL still locked");
        WORD(base + 4) = reset;
        WORD(base + 8) = iddq;
    }
    log_line("p2 PLL registers OK");
}

static void dsi_and_syncpoints(void) {
    enum { MIPI = 0x700E3000u, DSI = 0x54300000u, HOST = 0x50000000u };
    WORD(MIPI + 0x38) = 1u << 21; /* DSIA selected. */
    WORD(MIPI + 0x00) = 0x2A000001;
    if (WORD(MIPI + 0x00) != 0x2A000000 || WORD(MIPI + 0x08) != ((1u << 28) | (1u << 16)))
        finish("FAIL DSI pad calibration");
    WORD(MIPI + 0x08) = 1u << 28;
    if (WORD(MIPI + 0x08) != (1u << 16))
        finish("FAIL DSI selective calibration acknowledgement");
    WORD(MIPI + 0x08) = ~0u;
    if (WORD(MIPI + 0x08))
        finish("FAIL DSI stale calibration");

    /* SPI 65 is ID 97 in GICD_ISPENDR3. Use counter 4 as Linux does. */
    const u32 bit = 1u << 4, irq = 1u << 1;
    u32 count = WORD(HOST + 0x3090);
    WORD(HOST + 0x3490) = count + 2;
    WORD(HOST + 0x3020) = bit;
    WORD(DSI + 0x4C) = 2; /* host trigger */
    WORD(DSI) = 0x104;    /* operation done */
    if (WORD(HOST + 0x3090) != count + 1 || (WORD(0x5004120Cu) & irq))
        finish("FAIL DSI completion advanced the wrong counter");
    WORD(DSI) = 4;        /* immediate */
    if (WORD(HOST + 0x3090) != count + 2 || WORD(HOST + 0x2F80) != bit ||
        !(WORD(0x5004120Cu) & irq))
        finish("FAIL missing host1x threshold interrupt");
    WORD(HOST + 0x2F80) = bit;
    if (WORD(HOST + 0x2F80) || (WORD(0x5004120Cu) & irq))
        finish("FAIL host1x threshold acknowledgement");

    WORD(HOST + 0x3000) = bit;
    WORD(HOST + 0x3490) = count + 3;
    WORD(DSI) = 4;
    if (WORD(0x5004120Cu) & irq)
        finish("FAIL masked host1x threshold");
    WORD(HOST + 0x3020) = bit;
    if (!(WORD(0x5004120Cu) & irq))
        finish("FAIL host1x lost completion before enable");
    WORD(HOST + 0x3000) = bit;
    WORD(HOST + 0x2F80) = bit;
    log_line("p2 DSI and host1x OK");
}

static void expect(volatile u32 *dc, u32 bits, const char *why) {
    if ((dc[STATUS] & BOTH) != bits)
        finish(why);
}

static void expect_irq(volatile u32 *dc, int asserted) {
    /* GICD_ISPENDR3, SPI 73 and 74 map to interrupt IDs 105 and 106. */
    enum { IRQ_A = 1 << 9, IRQ_B = 1 << 10 };
    u32 line = dc == A ? IRQ_A : IRQ_B;
    if ((WORD(0x5004120Cu) & (IRQ_A | IRQ_B)) != (asserted ? line : 0))
        finish(asserted ? "FAIL missing or misrouted IRQ" : "FAIL unexpected IRQ");
}

static void acknowledge(volatile u32 *dc) {
    expect(dc, BOTH, "FAIL missing frame");
    expect_irq(dc, 1);
    dc[STATUS] = 0;
    expect(dc, BOTH, "FAIL zero cleared status");
    dc[STATUS] = END;
    dc[STATUS] = END;
    expect(dc, BLANK, "FAIL selective W1C");
    expect_irq(dc, 1);
    dc[STATUS] = BLANK;
    expect_irq(dc, 0);
    expect(dc, 0, "FAIL vblank W1C");
}

static void timing(volatile u32 *dc, volatile u32 *other) {
    u32 id = dc == A ? 9 : 11;
    volatile u32 *syncpoint = (volatile u32 *)(0x50003080u + 4 * id);
    u32 count = *syncpoint;
    dc[ACTIVE] = PANEL;
    dc[COMMAND] = STOP;
    /* A dock driver stages a window before starting the head. This is
     * legal and must not issue a scanout warning while explicitly stopped. */
    dc[SELECT] = 1 << 4;
    dc[0x700] = 1u << 30;
    dc[STATE] = 3;
    dc[0x700] = 0;
    dc[STATE] = 3;
    dc[SYNCPT] = (1 << 8) | id;
    dc[ENABLE] = BOTH;
    dc[MASK] = BOTH;
    dc[STATUS] = BOTH;
    wait_us(20000);
    expect(dc, 0, "FAIL stopped head advanced");
    if (*syncpoint != count)
        finish("FAIL stopped syncpoint");

    dc[COMMAND] = CONTINUOUS;
    expect(dc, 0, "FAIL early frame");
    for (u32 i = 0; i < 2; ++i) {
        wait_us(20000);
        if (*syncpoint != ++count)
            finish("FAIL continuous syncpoint");
        acknowledge(dc);
        expect(other, 0, "FAIL other head advanced");
    }
    dc[MASK] = 0; /* Gate the IRQ, leave the event latched. */
    dc[ENABLE] = END;
    wait_us(20000);
    if (*syncpoint != ++count)
        finish("FAIL masked syncpoint");
    expect(dc, END, "FAIL enable and mask");
    expect_irq(dc, 0);
    dc[MASK] = BLANK;
    expect_irq(dc, 0);
    dc[MASK] = END;
    expect_irq(dc, 1);
    dc[MASK] = 0;
    expect_irq(dc, 0);
    dc[MASK] = BOTH;
    expect_irq(dc, 1);
    dc[STATUS] = BOTH;
    expect_irq(dc, 0);
    dc[COMMAND] = STOP;
    wait_us(20000);
    expect(dc, 0, "FAIL stop after continuous");

    dc[ENABLE] = BOTH;
    dc[COMMAND] = ONE_SHOT;
    for (u32 i = 0; i < 2; ++i) {
        dc[STATE] = TRIGGER;
        if (dc[STATE] & TRIGGER)
            finish("FAIL host trigger did not clear");
        wait_us(20000);
        if (*syncpoint != ++count)
            finish("FAIL one-shot syncpoint");
        acknowledge(dc);
        wait_us(35000);
        expect(dc, 0, "FAIL one-shot repeated");
        if (*syncpoint != count)
            finish("FAIL one-shot syncpoint repeated");
    }
    dc[COMMAND] = STOP;
}

static void run(void) {
    vic_copy();
    log_line("p2 timing A");
    timing(A, B);
    log_line("p2 timing B");
    timing(B, A);
}

#elif SCENARIO == 2
/* Enable the VIC output with no DISPLAY_COMMAND and no active raster.
 * Diagnostics must preserve the window. */
static void run(void) {
    vic_copy();
    A[ACTIVE] = 0;
    log_line((A[STATUS] & BOTH) == BOTH ? "p2 legacy poll" : "p2 timed poll");
    A[SELECT] = 1 << 4;
    A[0x703] = 0xC;                   /* B8G8R8A8 */
    A[0x705] = (16 << 16) | 16;
    A[0x706] = (16 << 16) | 64;
    A[0x70A] = 64;
    A[0x800] = (u32)VIC_DST;
    A[0x700] = 1u << 30;
    A[STATE] = 0x300;
    A[STATE] = 3;
    arm_captures();
    wait_us(40000);
    A[COMMAND] = CONTINUOUS; /* Still no active dimensions. */
    A[STATE] = 3;
    wait_us(20000);
}

#elif SCENARIO == 3
static void frame(void) {
    A[STATE] = 1 << 8; /* GENERAL_UPDATE, then GENERAL_ACT_REQ. */
    A[STATE] = 1;
    u32 start = NOW;
    while (!(A[STATUS] & END))
        if (NOW - start > 50000)
            finish("FAIL no frame boundary");
    A[STATUS] = BOTH;
}

static void run(void) {
    enum { LUT1 = 0x336, LUT2 = 0x337, COLOR = 0x430, BACKGROUND = 0x4E4 };
    A[COMMAND] = STOP;
    A[ACTIVE] = PANEL;
    A[ENABLE] = BOTH;
    A[STATUS] = BOTH;
    A[BACKGROUND] = 0xFF332211u; /* Red in the low byte. */
    A[0x32A] = A[0x32E] = A[0x332] = 0x100; /* Identity CSC. */
    A[0x333] = 0;
    for (u32 i = 0x11; i <= 0x33; i += 0x11)
        A[LUT1] = A[LUT2] = (i << 16) | i;
    A[LUT2] = (0x44 << 16) | 0x11;

    arm_captures();
    A[COMMAND] = CONTINUOUS;
    A[STATE] = 0x1F00;
    A[STATE] = 0x1F; /* Disable all windows, including the boot framebuffer. */
    frame();         /* Default bypass despite a non-identity LUT. */
    A[COLOR] = (1 << 20) | 8;
    frame();
    A[LUT2] = (0xAB << 16) | 0x11; /* Only one LUT entry changed. */
    frame();
    A[COLOR] = 8;
    frame();
    A[BACKGROUND] = 0xFF665544u;
    frame();

    /* A 1-pixel window blended with the background at K1=128. Both
     * endpoints map to themselves, but their blend 0x20 has its own
     * non-linear mapping. This distinguishes post-blend CMU from applying
     * the palette to each window or only to the background. */
    A[COMMAND] = ONE_SHOT;
    A[BACKGROUND] = 0xFF101010u;
    WORD(0xC0000000u) = 0xFF303030u;
    A[SELECT] = 1 << 4;
    A[0x703] = 0xC;
    A[0x705] = (1 << 16) | 1;
    A[0x706] = (1 << 16) | 4;
    A[0x70A] = 64;
    A[0x800] = 0xC0000000u;
    A[0x716] = 128u << 8;
    A[0x717] = 0x72;
    A[0x700] = 1u << 30;
    for (u32 i = 0x10; i <= 0x30; i += 0x10)
        A[LUT1] = A[LUT2] = (i << 16) | i;
    A[LUT2] = (0x80 << 16) | 0x20;
    A[0x333] = 2 << 8; /* LUT2 green only */
    A[LUT2] = (0x70 << 16) | 0x20;
    A[COLOR] = 1 << 20;
    B[BACKGROUND] = 0xFFFFFFFFu;
    B[LUT2] = (0xFF << 16) | 0x20;
    B[COLOR] = 0;
    if (A[BACKGROUND] != 0xFF101010u || B[BACKGROUND] != 0xFFFFFFFFu)
        finish("FAIL shared head background");
    A[STATE] = TRIGGER | 3;
    frame();
    A[0x32A] = 0x300; /* Red = -R + G/2, clamped to zero. */
    A[0x32B] = 0x80;
    wait_us(30000); /* A palette/matrix update cannot retrigger NC. */
    if (A[STATUS] & BOTH)
        finish("FAIL CMU produced an unrequested frame");
    A[STATE] = TRIGGER;
    frame();
}
#else
#error Choose SCENARIO 1, 2 or 3
#endif

__attribute__((section(".text.start"), noreturn))
void _start(void) {
#if SCENARIO == 1
    clocks();
    dsi_and_syncpoints();
#endif
    run();
    finish("p2 done");
}
