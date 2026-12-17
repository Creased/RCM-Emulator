/* BPMP-only check of the four A57 clock-event timers against TIMERUS. */
typedef unsigned int u32;
#define W(a) (*(volatile u32 *)(a))
#define NOW W(0x60005010u)
#define PTV(i) W(0x60005090u + 8 * (i))
#define PCR(i) W(0x60005094u + 8 * (i))
#define TMR8_PTV W(0x60005078u)
#define TMR8_PCR W(0x6000507Cu)
/* SPI 176..179 are IDs 208..211 in GICD_ISPENDR6. */
#define PENDING ((W(0x50041218u) >> 16) & 15u)
#define ENABLE (1u << 31)
#define PERIODIC (1u << 30)
#define INTR (1u << 30)
#define COUNT 0x1FFFFFFFu
#define ONE_MS (19200u - 1)

static void line(const char *s) {
    while (*s)
        W(0x70006040u) = (unsigned char)*s++;
    W(0x70006040u) = '\n';
}

static __attribute__((noreturn)) void finish(const char *s) {
    line(s);
    W(0x7000D004u) = 0x78;
    W(0x7000D00Cu) = 0x0241;
    W(0x7000D000u) = 0x202;
    for (;;) {}
}

#define CHECK(expr) do { if (!(expr)) finish("FAIL " #expr); } while (0)

static void wait_until(u32 start, u32 usec) {
    while (NOW - start < usec) {}
}

static void expect_irq(u32 i, u32 start, u32 due) {
    /* Allow for instructions between reading TIMERUS and accessing PTV/PCR. */
    while (!(PCR(i) & INTR))
        if (NOW - start > due + 25)
            finish("FAIL late timer");
    u32 elapsed = NOW - start;
    CHECK(elapsed >= due - 25 && elapsed <= due + 25);
    CHECK(PENDING == (1u << i));
    PCR(i) = 0;
    CHECK((PCR(i) & INTR) && PENDING == (1u << i));
}

static void ack(u32 i) {
    PCR(i) = INTR;
    CHECK(!(PCR(i) & INTR) && !PENDING);
}

static void one_shot(u32 i) {
    /* The BPMP timer and the clock-event timer use different input clocks. */
    u32 start = NOW;
    TMR8_PTV = ENABLE | 999;
    PTV(i) = ENABLE | ONE_MS;
    wait_until(start, 500);
    u32 remaining = PCR(i) & COUNT;
    CHECK(remaining > 9000 && remaining < 10200);
    remaining = TMR8_PCR & COUNT;
    CHECK(remaining > 470 && remaining < 530 && !PENDING);
    expect_irq(i, start, 1000);
    CHECK(!(PTV(i) & ENABLE));
    ack(i);
    wait_until(start, 2100);
    CHECK(!(PCR(i) & INTR) && !PENDING);
    CHECK(!(TMR8_PTV & ENABLE));
    TMR8_PCR = INTR;
}

static void periodic(u32 i) {
    u32 start = NOW;
    PTV(i) = ENABLE | PERIODIC | ONE_MS;
    expect_irq(i, start, 1000);
    wait_until(start, 1400);
    ack(i);
    expect_irq(i, start, 2000);
    /* Leave two more periods pending. Clearing the latch must preserve the
     * original phase, with a single next edge at 5 ms. */
    wait_until(start, 4500);
    CHECK((PCR(i) & INTR) && PENDING == (1u << i));
    ack(i);
    expect_irq(i, start, 5000);
    PTV(i) = 0;
    CHECK((PCR(i) & INTR) && PENDING == (1u << i));
    ack(i);
    wait_until(start, 6200);
    CHECK(!(PCR(i) & INTR) && !PENDING);
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    for (u32 i = 0; i < 4; ++i)
        one_shot(i);
    line("tmr one-shot OK");
    periodic(2);
    finish("tmr periodic OK");
}
