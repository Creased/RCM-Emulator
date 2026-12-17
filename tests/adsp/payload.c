/* Synthetic BPMP host and an ARM-mode ADSP program, built as one payload. */
typedef unsigned int u32;
#define W(a) (*(volatile u32 *)(a))
#define NOW W(0x60005010u)
#define UART W(0x70006040u)
#define CAR(o) W(0x60006000u + (o))
#define ADSP (1u << 7)
#define EVP(o) W(0x702EF700u + (o))
#define MAILBOX 0x702EC058
#define MB(n) W(MAILBOX + (n) * 4)
#define SMP(o) W(0x702EC000u + (o))
#define AGICD(o) W(0x702F9000u + (o))
#define AGIC_BYTE(o) (*(volatile unsigned char *)(0x702F9000u + (o)))
#define AGICC(o) W(0x702FA000u + (o))
#define HOST_IRQ (W(0x50041210u) & (1u << 6)) /* GICD_ISPENDR4, ID 134 */
#define MC(o) W(0x70019000u + (o))

#define CODE 0xA0000000u
#define DATA 0xA0001000
#define ARAM 0x00400000
#define ROOT 0xA0400000u
#define LEAF 0xA0401000u
#define ALT_CODE 0xA0800000u
#define ALT_DATA 0xA0810000u
#define GUARD 0xBAD00BADu

/* PC-relative literals travel with the code. Keep the sequence number in
 * private ARAM. The host can observe the seed, request and count via DRAM. */
#define STR_(x) #x
#define STR(x) STR_(x)
__asm__(
    ".pushsection .rodata.adsp,\"a\",%progbits\n"
    ".balign 4\n"
    ".global adsp_image, adsp_end\n"
    "adsp_image:\n"
    "ldr r0, =" STR(MAILBOX) "\n"
    "ldr r1, =" STR(DATA) "\n"
    "ldr r2, =" STR(ARAM) "\n"
    "ldr r3, [r1]\n"
    "str r3, [r2]\n"
    "str r3, [r1, #4]\n"          /* boot marker */
    "mov r6, #0\n"
    "1: ldr r4, [r0]\n"
    "tst r4, #0x80000000\n"
    "beq 1b\n"
    "str r4, [r1, #8]\n"
    "str r6, [r0]\n"              /* acknowledge mailbox 0 */
    "ldr r5, [r2]\n"
    "add r5, r5, #1\n"
    "str r5, [r2]\n"
    "str r5, [r1, #12]\n"
    "eor r4, r4, r5\n"
    "str r4, [r0, #4]\n"          /* reply on mailbox 1 */
    "b 1b\n"
    /* Separate IRQ test. Only the vector handler reads the private IAR.
     * A store after its return records the restored SVC-mode CPSR. */
    ".global irq_start, irq_handler\n"
    "irq_start:\n"
    "ldr r0, =0x00C00100\n"
    "ldr r1, =" STR(DATA) "\n"
    "ldr r2, =" STR(MAILBOX) "\n"
    "mov r4, #0xFF\n"
    "str r4, [r0, #4]\n"
    "mov r4, #1\n"
    "str r4, [r0]\n"
    "mov r5, #0\n"
    "msr cpsr_c, #0x53\n"
    "str r4, [r1, #16]\n"
    "2: cmp r5, #0\n"
    "beq 2b\n"
    "mrs r3, cpsr\n"
    "str r3, [r1, #24]\n"
    "str r5, [r1, #20]\n"
    "3: b 3b\n"
    "irq_handler:\n"
    "mrs r3, cpsr\n"
    "str r3, [r1, #28]\n"
    "ldr r5, [r0, #12]\n"
    "mov r4, #0\n"
    "str r4, [r2, #8]\n"
    "str r5, [r0, #16]\n"
    "subs pc, lr, #4\n"
    ".ltorg\n"
    "adsp_end:\n"
    ".popsection\n");
extern const u32 adsp_image[], adsp_end[];
extern const u32 irq_start[], irq_handler[];

static void line(const char *s) {
    while (*s)
        UART = (unsigned char)*s++;
    UART = '\n';
}

static __attribute__((noreturn)) void finish(const char *s) {
    line(s);
    W(0x7000D004u) = 0x78;
    W(0x7000D00Cu) = 0x0241;
    W(0x7000D000u) = 0x202;
    for (;;) {}
}

#define CHECK(expr) do { if (!(expr)) finish("FAIL " #expr); } while (0)

static void delay(void) {
    u32 start = NOW;
    while (NOW - start < 2000) {}
}

static void program(u32 code) {
    for (u32 i = 0; i < (u32)adsp_end - (u32)adsp_image; i += 4)
        W(code + i) = adsp_image[i / 4];
    EVP(0) = 0xE59FF018; /* ldr pc, [pc, #0x18] from the mirror at zero */
    EVP(0x20) = CODE;
}

static void boot(u32 code, u32 data, u32 seed) {
    CAR(0x2A8) = ADSP; /* assert reset before changing the reset vector */
    CAR(0x29C) = ADSP; /* clock on */
    program(code);
    W(data) = seed;
    W(data + 4) = W(data + 8) = W(data + 12) = 0;
    delay();
    CHECK(!W(data + 4));
    CAR(0x2AC) = ADSP;
    u32 start = NOW;
    while (W(data + 4) != seed)
        if (NOW - start > 100000)
            finish("FAIL ADSP reset vector");
    CHECK(W(ARAM) == GUARD);

    /* Full 0 goes only to ADSP, full 1 only to the host. Leave empty
     * lines disabled so they cannot keep the host SPI asserted. */
    AGICD(0x820) = 0x00000102;
    AGICD(0x104) = 3;
    AGICD(0) = 1;
    AGICC(4) = 0xFF;
    AGICC(0) = 1;
    CHECK(!HOST_IRQ);
}

static void exchange(u32 data, u32 request, u32 count, int stop) {
    if (stop)
        CAR(0x2A0) = ADSP;
    MB(0) = request;
    if (stop) {
        delay();
        CHECK(MB(0) == request && !MB(1));
        CHECK((AGICD(0x204) & 0x13) == 1 && !HOST_IRQ);
        CAR(0x29C) = ADSP;
    }
    u32 start = NOW;
    while (!(MB(1) & (1u << 31)))
        if (NOW - start > 100000)
            finish("FAIL ADSP mailbox reply");
    CHECK(!MB(0) && MB(1) == (request ^ count));
    CHECK(W(data + 8) == request && W(data + 12) == count);
    CHECK(W(ARAM) == GUARD);
    CHECK((AGICD(0x204) & 0x33) == 0x12 && HOST_IRQ);
    AGICD(0x184) = 2;
    CHECK(!HOST_IRQ && (AGICD(0x204) & 2));
    AGICD(0x104) = 2;
    CHECK(HOST_IRQ);
    CHECK(AGICC(0x0C) == 33);
    CHECK(!HOST_IRQ && AGICC(0x0C) == 1023);
    AGICC(0x10) = 33;
    CHECK(HOST_IRQ); /* EOI while full reasserts the level interrupt */
    MB(1) = 0;
    CHECK((AGICD(0x204) & 0x33) == 0x30 && !HOST_IRQ);
}

static void adma_irq_banks(void) {
    /* AGIC SPIs 24 and 45 are the first and last audio DMA channels.
     * Software-pend both to test the distributor independently of DMA. */
    enum { FIRST = 56, LAST = 77, LOW_BIT = 1u << 24, HIGH_BIT = 1u << 13 };
    CHECK((AGICD(0x004) & 0x1F) == 2 && AGICD(0x800) == 0x01010101);
    AGICD(0x208) = 0xFF000000u; /* Padding in the last bank is unimplemented. */
    CHECK(!(AGICD(0x208) & 0xFF000000u));
    AGIC_BYTE(0x400 + FIRST) = 0xA0;
    AGIC_BYTE(0x400 + LAST) = 0x70;
    AGIC_BYTE(0x800 + FIRST) = 1;
    AGIC_BYTE(0x800 + LAST) = 2;
    AGICD(0x104) = LOW_BIT;
    AGICD(0x108) = HIGH_BIT;
    AGICD(0x208) = HIGH_BIT;
    CHECK((AGICD(0x208) & HIGH_BIT) && !HOST_IRQ);
    AGIC_BYTE(0x800 + LAST) = 1;
    AGICD(0x204) = LOW_BIT;
    CHECK(HOST_IRQ && AGICC(0x0C) == LAST);
    CHECK((AGICD(0x308) & HIGH_BIT) && !(AGICD(0x208) & HIGH_BIT) && !HOST_IRQ);
    AGICC(0x10) = LAST;
    CHECK(!(AGICD(0x308) & HIGH_BIT) && HOST_IRQ);
    AGICD(0x284) = LOW_BIT;
    CHECK(!HOST_IRQ);
    AGICD(0x188) = HIGH_BIT;
    AGICD(0x208) = HIGH_BIT;
    CHECK(!(AGICD(0x108) & HIGH_BIT) && !HOST_IRQ);
    AGICD(0x288) = HIGH_BIT;
    AGICD(0x184) = LOW_BIT;
    CHECK(!(AGICD(0x208) & HIGH_BIT) && !HOST_IRQ);
    line("adsp ADMA interrupt banks OK");
}

static void irq_roundtrip(void) {
    program(CODE);
    EVP(0x20) = CODE + ((u32)irq_start - (u32)adsp_image);
    EVP(0x18) = 0xE59FF018; /* ldr pc, [pc, #0x18] -> literal at 0x38 */
    EVP(0x38) = CODE + ((u32)irq_handler - (u32)adsp_image);
    W(DATA + 16) = W(DATA + 20) = W(DATA + 24) = W(DATA + 28) = 0;
    CAR(0x2AC) = ADSP;
    u32 start = NOW;
    while (!W(DATA + 16))
        if (NOW - start > 100000)
            finish("FAIL ADSP IRQ setup");
    AGICD(0x820) = 2u << 16;
    AGICD(0x104) = 4;
    AGICD(0) = 1;
    MB(2) = 0x80000002;
    start = NOW;
    while (!W(DATA + 20))
        if (NOW - start > 100000)
            finish("FAIL ADSP IRQ return");
    CHECK(W(DATA + 20) == 34 && (W(DATA + 28) & 0xFF) == 0xD2);
    CHECK((W(DATA + 24) & 0xFF) == 0x53 && !MB(2));
    CHECK(!(AGICD(0x304) & 4) && !HOST_IRQ);
    CAR(0x2A8) = ADSP;
    line("adsp IRQ entry and return OK");
}

static void translate(void) {
    /* Only these two pages exist for ASID 7. APE must fetch code and
     * read/write shared data from two non-contiguous physical pages. */
    for (u32 i = 0; i < 8192; i += 4)
        W(ROOT + i) = 0;
    W(ROOT + 4 * (CODE >> 22)) = 0xF0000000u | (LEAF >> 12);
    W(LEAF) = 0xA0000000u | (ALT_CODE >> 12);
    W(LEAF + 4) = 0xA0000000u | (ALT_DATA >> 12); /* initially read-only */
    MC(0x1C) = 7;
    MC(0x20) = 0xE0000000u | (ROOT >> 12);
    MC(0xAB8) = 0x80000007;
    MC(0x234) |= 3u << 26; /* APE clients 122 and 123 */
    MC(0x34) = 0;
    MC(0x30) = 0;
    MC(0x10) = 1;
}

static void denied_store(void) {
    /* A read of DATA is allowed. The first store to DATA+4 must stop the
     * ADSP, leave both buffers intact and report APE's write client. */
    W(ALT_DATA) = 27;
    W(ALT_DATA + 4) = GUARD;
    CAR(0x2AC) = ADSP;
    u32 start = NOW;
    while (!(MC(0) & (1u << 10)))
        if (NOW - start > 100000)
            finish("FAIL ADSP write fault");
    CHECK((MC(8) & 0x703100FFu) == (0x60010000u | 123u));
    CHECK(MC(12) == DATA + 4);
    CHECK(W(ALT_DATA + 4) == GUARD && W(DATA + 4) == GUARD);
    MC(0) = 1u << 10;
    W(LEAF + 4) = 0xE0000000u | (ALT_DATA >> 12);
    MC(0x34) = 0;
    MC(0x30) = 0;
    delay();
    CHECK(W(ALT_DATA + 4) == GUARD && !(MC(0) & (1u << 10)));
    line("adsp write denial OK");
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    W(ARAM) = GUARD; /* BPMP low memory must not alias ADSP ARAM */
    boot(CODE, DATA, 11);
    exchange(DATA, 0x80001234, 12, 0);
    line("adsp physical mailbox and AGIC OK");
    CHECK(!SMP(0x1C));
    SMP(0x20) = 0x105; /* SET only implements the low eight bits. */
    SMP(0x20) = 2;
    CHECK(SMP(0x1C) == 7 && !SMP(0x20) && !SMP(0x24));
    SMP(0x24) = 6;
    CHECK(SMP(0x1C) == 1);
    SMP(0x24) = 1;
    CHECK(!SMP(0x1C));
    adma_irq_banks();
    W(DATA) = 91; /* clock stop must resume the loop, not reload the seed */
    exchange(DATA, 0x80005678, 13, 1);
    CHECK(W(DATA + 4) == 11);
    line("adsp clock stop and private ARAM OK");

    MB(3) = 0x80000003;
    CHECK(AGICD(0x204) & 8);
    CAR(0x2A8) = ADSP;
    CHECK(!MB(3) && !(AGICD(0x204) & 8) && !AGICD(0));
    irq_roundtrip();
    W(CODE) = 0xEAFFFFFE; /* b . if instruction translation is bypassed */
    W(DATA + 4) = W(DATA + 8) = W(DATA + 12) = GUARD;
    program(ALT_CODE);
    translate();
    denied_store();
    boot(ALT_CODE, ALT_DATA, 27);
    exchange(ALT_DATA, 0x80009ABC, 28, 0);
    CHECK(W(DATA + 4) == GUARD && W(DATA + 8) == GUARD && W(DATA + 12) == GUARD);
    CHECK(!(MC(0) & ((1u << 10) | (1u << 6))));
    CAR(0x2A8) = ADSP;
    CAR(0x2A0) = ADSP;
    finish("adsp reset and APE SMMU OK");
}
