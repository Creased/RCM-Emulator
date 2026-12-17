/* Freestanding ARMv4T guest. See run.sh for the VOL+ pulse train. */
typedef unsigned int u32;

#define REG(a) (*(volatile u32 *)(a))
#define NOW REG(0x60005010u)
#define TMR8_PTV REG(0x60005078u)
#define TMR8_PCR REG(0x6000507Cu)
#define COP_VECTOR REG(0x6000F218u)
#define COP_IRQ (REG(0x6000F220u) & 255)
#define HALT_COP REG(0x60007004u)
#define GPIO_X(off) REG(0x6000D50Cu + (off))
#define ICTLR(id, off) REG(0x60004000u + ((id) / 32) * 0x100 + (off))

enum {
    GPIO6 = 87, TMR8 = 154, G = 1 << (GPIO6 % 32), T = 1 << (TMR8 % 32),
    ISR = 0x10, FIR = 0x14, FORCE = 0x18, UNFORCE = 0x1C,
    IER = 0x30, ENABLE = 0x34, DISABLE = 0x38, CLASS = 0x3C,
    CNF = 0, OE = 0x10, IN = 0x30, STA = 0x40, ENB = 0x50, LVL = 0x60,
    CLR = 0x70, PX6 = 1 << 6, TIMER_ACK = 1 << 30
};

static volatile u32 gpio_hits, timer_hits, bad_irq;

static void line(const char *s) {
    while (*s)
        REG(0x70006040u) = *s++;
    REG(0x70006040u) = '\n';
}

static __attribute__((noreturn)) void finish(const char *result) {
    line(result);
    REG(0x7000D004u) = 0x78; /* I2C5, MAX77620 power off. */
    REG(0x7000D00Cu) = 0x0241;
    REG(0x7000D000u) = 0x202;
    for (;;) {}
}

static inline u32 cpsr(void) {
    u32 value;
    __asm__ volatile ("mrs %0, cpsr" : "=r"(value));
    return value;
}

/* The compiler saves shared registers on SP_irq and returns via
 * SUBS pc, lr, #4, restoring the interrupted CPSR from SPSR_irq. */
static __attribute__((interrupt("IRQ"))) void vector(void) {
    u32 saved;
    __asm__ volatile ("mrs %0, spsr" : "=r"(saved));
    if ((cpsr() & 0xBF) != 0x92 || (saved & 0xBF) != (timer_hits ? 0x33u : 0x13u))
        bad_irq = 1; /* IRQ with I set, from SVC with I clear. Last test is Thumb. */
    u32 id = COP_IRQ;
    if (id == GPIO6) {
        GPIO_X(CLR) = PX6;
        if (++gpio_hits >= 2)
            ICTLR(GPIO6, DISABLE) = G;
    } else if (id == TMR8) {
        TMR8_PCR = TIMER_ACK;
        ++timer_hits;
    } else {
        bad_irq = 1;
    }
    if (bad_irq || timer_hits > 2 || gpio_hits > 2) {
        ICTLR(TMR8, DISABLE) = T;
        ICTLR(GPIO6, DISABLE) = G;
        bad_irq = 1;
    }
}

static void await_irq(volatile u32 *hits, u32 count) {
    u32 start = NOW;
    while (*hits < count && !bad_irq)
        if (NOW - start > 20000)
            finish("FAIL IRQ timeout");
    if (bad_irq || *hits != count || (cpsr() & 0xBF) != 0x13)
        finish("FAIL IRQ entry or return");
}

/* The ARM handler must restore Thumb state and resume the loop. */
static __attribute__((noinline, target("thumb"))) u32 thumb_wait(void) {
    u32 start = NOW;
    TMR8_PTV = (1u << 31) | 999;
    while (timer_hits == 1 && NOW - start < 10000) {}
    return timer_hits;
}

static void check_wake_selection(void) {
    /* A timed WAITEVENT ignores a pending IRQ unless LIC_IRQ is selected.
     * Follow the halt with a mask store as in BDK's irq_wait_event(). */
    ICTLR(TMR8, ENABLE) = T;
    for (u32 lic = 0; lic <= 1; ++lic) {
        u32 start = NOW;
        TMR8_PTV = (1u << 31) | 999;
        HALT_COP = (2u << 29) | (1u << 24) | (lic << 11) | 5;
        ICTLR(TMR8, DISABLE) = T;
        u32 elapsed = NOW - start;
        if (!(ICTLR(TMR8, ISR) & T) || elapsed < 1000 ||
            (lic ? elapsed >= 2000 : elapsed < 5000))
            finish("FAIL timed WAITEVENT selection");
        TMR8_PCR = TIMER_ACK;
        ICTLR(TMR8, ENABLE) = T;
    }
    /* With both conditions requested, neither the timer-alone deadline
     * nor the IRQ-alone deadline is sufficient to let execution resume. */
    for (u32 first_irq = 0; first_irq <= 1; ++first_irq) {
        u32 start = NOW;
        TMR8_PTV = (1u << 31) | (first_irq ? 999 : 2999);
        HALT_COP = (6u << 29) | (1u << 24) | (first_irq ? 3 : 1);
        if (NOW - start < 3000 || COP_IRQ != TMR8)
            finish("FAIL combined wake conditions");
        TMR8_PCR = TIMER_ACK;
    }
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    /* Supply a banked IRQ stack, then return to SVC with I and F set. */
    __asm__ volatile ("msr cpsr_c, #0xd2\n"
                      "ldr sp, =0x4003e000\n"
                      "msr cpsr_c, #0xd3" ::: "memory");
    gpio_hits = timer_hits = bad_irq = 0;
    COP_VECTOR = (u32)vector;
    ICTLR(TMR8, CLASS) = 0;
    ICTLR(GPIO6, CLASS) = 0;
    ICTLR(TMR8, DISABLE) = T;
    ICTLR(TMR8, FORCE) = T;
    if (!(ICTLR(TMR8, FIR) & T) || (ICTLR(TMR8, IER) & T))
        finish("FAIL masked forced source");
    ICTLR(TMR8, ENABLE) = T;
    if (!(ICTLR(TMR8, IER) & T) || COP_IRQ != TMR8)
        finish("FAIL forced IRQ selection");
    ICTLR(TMR8, UNFORCE) = T;
    ICTLR(TMR8, DISABLE) = T;
    if (ICTLR(TMR8, FIR) & T)
        finish("FAIL forced IRQ acknowledge");

    /* A masked 3 ms timer must not wake us before the falling GPIO edge. */
    GPIO_X(CNF) = PX6;
    GPIO_X(OE) = 0;
    GPIO_X(LVL) = PX6 << 8;
    GPIO_X(CLR) = PX6;
    GPIO_X(ENB) = PX6;
    ICTLR(GPIO6, ENABLE) = G;
    TMR8_PTV = (1u << 31) | 2999;
    HALT_COP = 4u << 29;
    if (NOW < 30000 || NOW >= 80000 || (GPIO_X(IN) & PX6))
        finish("FAIL masked timer woke before edge");
    if (!(ICTLR(TMR8, ISR) & T) || !(ICTLR(GPIO6, ISR) & G) ||
        !(GPIO_X(STA) & PX6) || COP_IRQ != GPIO6 || gpio_hits || timer_hits)
        finish("FAIL GPIO wake pending state");
    TMR8_PCR = TIMER_ACK;
    GPIO_X(CLR) = PX6;
    if ((ICTLR(TMR8, ISR) & T) || (ICTLR(GPIO6, ISR) & G) || (GPIO_X(STA) & PX6))
        finish("FAIL edge or timer acknowledge");
    line("bpmp edge wake");

    /* The pin remains low. Only the newly enabled timer can wake this wait. */
    ICTLR(TMR8, ENABLE) = T;
    u32 start = NOW;
    TMR8_PTV = (1u << 31) | 1999;
    HALT_COP = 4u << 29;
    if (NOW - start < 2000 || COP_IRQ != TMR8 || (GPIO_X(STA) & PX6) ||
        !(cpsr() & 0x80) || timer_hits || gpio_hits)
        finish("FAIL duplicate edge or masked CPU entry");
    ICTLR(TMR8, DISABLE) = T;
    TMR8_PCR = TIMER_ACK;
    check_wake_selection();
    ICTLR(TMR8, FORCE) = T;
    HALT_COP = 4u << 29; /* already pending at entry */
    ICTLR(TMR8, DISABLE) = T;
    __asm__ volatile ("msr cpsr_c, #0x53" ::: "memory");
    if (timer_hits || !(ICTLR(TMR8, FIR) & T))
        finish("FAIL disabling source consumed pending IRQ");
    ICTLR(TMR8, UNFORCE) = T;
    line("bpmp timer wake");

    /* Level mode must reassert immediately after the first handler's W1C.
     * The second handler masks it at the controller to allow progress. */
    GPIO_X(LVL) = 0;
    await_irq(&gpio_hits, 2);
    if ((GPIO_X(IN) & PX6) || !(GPIO_X(STA) & PX6) ||
        (ICTLR(GPIO6, IER) & G) || !(ICTLR(GPIO6, ISR) & G))
        finish("FAIL held level did not reassert");
    line("bpmp level retrigger");

    /* Deliver a timer exception during normal execution, outside FLOW. */
    ICTLR(TMR8, ENABLE) = T;
    TMR8_PTV = (1u << 31) | 1499;
    await_irq(&timer_hits, 1);
    if (ICTLR(TMR8, ISR) & T)
        finish("FAIL timer IRQ acknowledge");
    if (thumb_wait() != 2 || bad_irq || (cpsr() & 0xBF) != 0x13)
        finish("FAIL Thumb interrupt return");
    line("bpmp Thumb return");
    while (!(GPIO_X(IN) & PX6))
        if (NOW > 81000)
            finish("FAIL GPIO release timeout");
    GPIO_X(CLR) = PX6;
    if ((ICTLR(GPIO6, ISR) & G) || (GPIO_X(STA) & PX6) ||
        timer_hits != 2 || gpio_hits != 2 || bad_irq)
        finish("FAIL unexpected repeated interrupt");
    /* Two complete pulses while asleep (90..91 and 100..101 ms).
     * The latched IRQ must survive release, even when it cannot wake
     * WAITEVENT or must wait for the other condition in mode 6. */
    __asm__ volatile ("msr cpsr_c, #0xd3" ::: "memory");
    GPIO_X(LVL) = PX6 << 8;
    ICTLR(GPIO6, ENABLE) = G;
    for (u32 mode = 2; mode <= 6; mode += 4) {
        u32 delay = mode == 2 ? 15 : 10;
        start = NOW;
        HALT_COP = (mode << 29) | (1u << 24) | delay;
        u32 elapsed = NOW - start;
        if (elapsed < delay * 1000 || elapsed > delay * 1000 + 100 ||
            !(GPIO_X(IN) & PX6) || !(GPIO_X(STA) & PX6) || COP_IRQ != GPIO6)
            finish("FAIL GPIO pulse during timed wait");
        GPIO_X(CLR) = PX6;
    }
    line("bpmp sleeping pulse");
    finish("bpmp irq done");
}
