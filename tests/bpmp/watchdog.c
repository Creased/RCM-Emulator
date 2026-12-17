/* Freestanding BPMP test. The second boot must be a watchdog reset. */
typedef unsigned int u32;

#define REG(a)       (*(volatile u32 *)(a))
#define UART         REG(0x70006040u)
#define NOW          REG(0x60005010u)
#define HALT_COP     REG(0x60007004u)
#define SCRATCH0     REG(0x7000E450u)
#define RST_STATUS   REG(0x7000E5B4u)
#define TMR9_PTV     REG(0x60005080u)
#define TMR9_PCR     REG(0x60005084u)
#define WDT4_CONFIG  REG(0x60005180u)
#define WDT4_STATUS  REG(0x60005184u)
#define WDT4_COMMAND REG(0x60005188u)
#define WDT4_UNLOCK  REG(0x6000518Cu)

#define ARMED        0x57445431u
#define EXPECT_RESET 0x57445432u
#define ENABLE       (1u << 31)
#define PERIODIC     (1u << 30)
#define SOURCE9      9u
#define PERIOD(n)    ((n) << 4)
#define IRQ          (1u << 12)
#define SYSTEM_RESET (1u << 14)
#define PMC_RESET    (1u << 15)
#define START        1u
#define DISABLE      2u
#define MAGIC        0xC45Au

static void line(const char *s) {
    while (*s)
        UART = *s++;
    UART = '\n';
}

static __attribute__((noreturn)) void finish(const char *s) {
    line(s);
    REG(0x7000D004u) = 0x78; /* I2C5, MAX77620 PWR_OFF */
    REG(0x7000D00Cu) = 0x0241;
    REG(0x7000D000u) = 0x202;
    for (;;) {}
}

static void sleep_ms(u32 delay) {
    HALT_COP = 0x41000000u | delay; /* WAITEVENT, HALT_MSEC */
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    if (SCRATCH0 == EXPECT_RESET) {
        SCRATCH0 = ARMED; /* any subsequent reboot is an error */
        if ((RST_STATUS & 7) != 1)
            finish("watchdog: FAIL reset reason");
        sleep_ms(20);
        if (WDT4_STATUS || WDT4_CONFIG || (TMR9_PTV & ENABLE))
            finish("watchdog: FAIL stale state after reset");
        finish("watchdog: PASS reason=1");
    }
    if (SCRATCH0 == ARMED || (RST_STATUS & 7) == 1)
        finish("watchdog: FAIL unexpected reboot");
    SCRATCH0 = ARMED;

    /* Two 2 ms pulses per stage. Stop halfway between source edges to
     * leave ample margin for instructions between MMIO operations. */
    const u32 config = SOURCE9 | PERIOD(2) | IRQ | PMC_RESET;
    TMR9_PTV = ENABLE | PERIODIC | 1999;
    WDT4_CONFIG = config;
    WDT4_COMMAND = START;
    WDT4_CONFIG = 0; /* protected while running */
    WDT4_STATUS = 0;
    WDT4_UNLOCK = MAGIC ^ 1;
    WDT4_COMMAND = DISABLE;
    if (WDT4_CONFIG != config || WDT4_STATUS != 1)
        finish("watchdog: FAIL register protection");

    sleep_ms(3);
    if (WDT4_STATUS != 0x11) /* one source pulse, no expiration */
        finish("watchdog: FAIL period divider");
    sleep_ms(2);
    if (WDT4_STATUS != 0x1003) /* first expiration, IRQ latched */
        finish("watchdog: FAIL first stage");
    sleep_ms(8);
    if (WDT4_STATUS != 0x3003)
        finish("watchdog: FAIL skipped stages");
    WDT4_COMMAND = START;
    if (WDT4_STATUS != 1)
        finish("watchdog: FAIL service");
    sleep_ms(8); /* past the original 16 ms reset deadline */
    if (WDT4_STATUS != 0x2003)
        finish("watchdog: FAIL reloaded deadline");
    line("watchdog: serviced");

    /* Match watchdog_end() in Hekate. START clears the outstanding IRQ. */
    TMR9_PTV = 0;
    WDT4_UNLOCK = MAGIC;
    WDT4_COMMAND = START;
    WDT4_COMMAND = DISABLE;
    TMR9_PTV = ENABLE | PERIODIC | 1999;
    sleep_ms(20);
    if (WDT4_STATUS || WDT4_UNLOCK)
        finish("watchdog: FAIL disable");
    line("watchdog: disable ok");

    /* A one-shot source must supply only one pulse across a long sleep. */
    TMR9_PTV = ENABLE | 1999;
    WDT4_CONFIG = SOURCE9 | PERIOD(1) | PMC_RESET;
    WDT4_COMMAND = START;
    sleep_ms(20);
    if (WDT4_STATUS != 0x1001)
        finish("watchdog: FAIL one-shot");
    WDT4_UNLOCK = MAGIC;
    WDT4_COMMAND = DISABLE;

    line("watchdog: awaiting reset");
    SCRATCH0 = EXPECT_RESET;
    WDT4_UNLOCK = MAGIC;
#ifdef HALTED_EXPIRY
    /* No IRQ is unmasked. The watchdog must progress while BPMP sleeps. */
    TMR9_PCR = 1u << 30;
    TMR9_PTV = ENABLE | PERIODIC | 1999;
    WDT4_CONFIG = SOURCE9 | PERIOD(1) | SYSTEM_RESET;
    WDT4_COMMAND = START;
    HALT_COP = 0x80000800u; /* STOP_UNTIL_IRQ, HALT_LIC_IRQ */
    finish("watchdog: FAIL woke before reset");
#else
    /* Hekate's watchdog_start(0, TIMER_PMCRESET_EN) uses the shortest
     * periodic interval. The guest keeps executing until the reboot. */
    TMR9_PTV = ENABLE | PERIODIC;
    WDT4_CONFIG = SOURCE9 | PERIOD(1) | PMC_RESET;
    WDT4_COMMAND = START;
    u32 start = NOW;
    while (NOW - start < 10000) {}
    finish("watchdog: FAIL no reset");
#endif
}
