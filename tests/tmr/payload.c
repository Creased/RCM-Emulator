/* BPMP checks of the A57 clock-event timers and UART-B interrupt lines. */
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
/* UART-B SPI 37 is ID 69 in GICD_ISPENDR2. */
#define UART_PENDING (W(0x50041208u) & (1u << 5))
#define RBR_THR W(0x70006040u)
#define IER W(0x70006044u)
#define IIR_FCR W(0x70006048u)
#define LCR W(0x7000604Cu)
#define MCR W(0x70006050u)

static void line(const char *s) {
    while (*s)
        RBR_THR = (unsigned char)*s++;
    RBR_THR = '\n';
}

static __attribute__((noreturn)) void finish(const char *s) {
    /* Keep failures visible even during the divisor or loopback checks. */
    LCR = 3;
    MCR = 0;
    IER = 0;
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

static void uart_irq(void) {
    LCR = 3;
    IIR_FCR = 1; /* enable FIFOs, IIR bits 7:6 now read 11 */
    IER = 3;
    CHECK(UART_PENDING && IIR_FCR == 0xC2 && !UART_PENDING);
    IER = 3;
    CHECK(IIR_FCR == 0xC1 && !UART_PENDING);

    MCR = 0x10; /* loopback makes RX and THRE pending together */
    RBR_THR = 'a';
    RBR_THR = 'b';
    CHECK(UART_PENDING && IIR_FCR == 0xC4 && IIR_FCR == 0xC4);
    LCR = 0x83; /* DLAB aliases RBR/THR and IER to DLL and DLM */
    RBR_THR = 35;
    IER = 0;
    CHECK(RBR_THR == 35 && IER == 0 && UART_PENDING);
    LCR = 3;
    CHECK(IER == 3 && RBR_THR == 'a' && IIR_FCR == 0xC4);
    CHECK(RBR_THR == 'b' && UART_PENDING && IIR_FCR == 0xC2);
    CHECK(!UART_PENDING && IIR_FCR == 0xC1);

    MCR = 0;
    IER = 1; /* RX only */
    line("UART-B ready");
    u32 start = NOW;
    /* The injected byte must assert the GIC line before any UART read. */
    while (!UART_PENDING)
        CHECK(NOW - start < 500000);
    CHECK(IIR_FCR == 0xC4 && RBR_THR == 'k' && !UART_PENDING);
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    for (u32 i = 0; i < 4; ++i)
        one_shot(i);
    line("tmr one-shot OK");
    periodic(2);
    line("tmr periodic OK");
    uart_irq();
    finish("uart IRQ OK");
}
