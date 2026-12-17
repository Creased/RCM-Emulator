/* BPMP cold entry in IRAM. The PMC points at a separate warm entry in DRAM. */
typedef unsigned int u32;
#define W(addr) (*(volatile u32 *)(addr))
#define PMC(o) W(0x7000E400u + (o))
#define UART 0x70006040u
#define NOW W(0x60005010u)
#define SDMA W(0x700B0000u)
#define ACTIVE W(0x54200000u + 4 * 0x409)
#define STUB 0xC4000000u
#define MARKER W(STUB + 0x1000)
#define POWER (1u << 19)
#define CPU_GATES (1u | (1u << 14) | (1u << 15))

static void line(const char *s) {
    while (*s)
        W(UART) = (unsigned char)*s++;
    W(UART) = '\n';
}

static __attribute__((noreturn)) void finish(const char *msg) {
    line(msg);
    W(0x7000D004u) = 0x78;
    W(0x7000D00Cu) = 0x0241;
    W(0x7000D000u) = 0x202;
    for (;;) {}
}

#define CHECK(expr) do { if (!(expr)) finish("FAIL " #expr); } while (0)

static u32 receive(u32 deadline) {
    while (!(W(UART + 0x14) & 1))
        CHECK(NOW < deadline);
    return W(UART);
}

static __attribute__((noreturn)) void warm(u32 cookie) {
    u32 t = NOW;
    CHECK(cookie == 0x7D);
    CHECK(t >= 50000 && t < 90000);
    CHECK(MARKER == 0xCA11AB1E);
    MARKER = 0;
    CHECK(PMC(0x50) == 1 && PMC(0x54) == STUB && PMC(0x58) == 0x76543210);
    CHECK(PMC(0x1B4) == 4 && PMC(0x24) == 0);
    CHECK(!(PMC(0x38) & CPU_GATES));
    CHECK(SDMA == 0 && ACTIVE == 0);
    CHECK(PMC(0x160) == POWER && (PMC(0x168) & POWER));
    PMC(0x168) = 0;
    CHECK(PMC(0x168) & POWER);
    PMC(0x168) = POWER;
    CHECK(!(PMC(0x168) & POWER));

    /* A rewound script would send the cold-mode selector again. */
    CHECK(receive(150000) == 'G');
    CHECK(NOW >= 100000 && NOW < 150000);
    finish("lp0 done");
}

__attribute__((section(".text.start"), noreturn)) void _start(void) {
    line("lp0 cold");
    u32 mode = receive(20000);
    CHECK(mode == 'A' || mode == 'M' || mode == 'I');

    /* Turn on CRAIL, C0NC and CE0. Leave both controllers programmed. */
    PMC(0x30) = 0x100;
    PMC(0x30) = 0x10F;
    PMC(0x30) = 0x10E;
    CHECK((PMC(0x38) & CPU_GATES) == CPU_GATES);
    SDMA = 0xC1000000;
    ACTIVE = (1280u << 16) | 720;
    CHECK(SDMA == 0xC1000000 && ACTIVE == 0x050002D0);

    W(STUB) = 0xE3A0007D;      /* mov r0, #0x7d */
    W(STUB + 4) = 0xE51FF004;  /* ldr pc, [pc, #-4] */
    W(STUB + 8) = (u32)warm;
    MARKER = 0xCA11AB1E;
    PMC(0x50) = 1;
    PMC(0x54) = mode == 'I' ? 0x30000000 : STUB;
    PMC(0x58) = 0x76543210;
    PMC(0x160) = mode == 'M' ? 0 : POWER;
    CHECK(!(PMC(0x168) & POWER));
    CHECK(NOW < 25000);
    PMC(0x24) = 1;
    finish("FAIL LP0 fell through");
}
