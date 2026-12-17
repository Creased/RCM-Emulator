/* AArch64 at EL3, MMU off. A synthetic driver for the offline PCIe radio. */
typedef unsigned int u32;
typedef unsigned short u16;
typedef unsigned char u8;
#define W(a) (*(volatile u32 *)(unsigned long)(a))
#define H(a) (*(volatile u16 *)(unsigned long)(a))
#define B(a) (*(volatile u8 *)(unsigned long)(a))
#define NOW W(0x60005010u)
#define CAR(o) W(0x60006000u + (o))
#define PAD(o) W(0x7009F000u + (o))
#define AFI(o) W(0x01003800u + (o))
#define RP(o) W(0x01001000u + (o))
#define CFG(o) W(0x02010000u + (o))
#define MC(o) W(0x70019000u + (o))
#define BAR 0x14000000u
#define MEM 0x14800000u
#define CHIP(o) W(MEM + (o))
#define PCIE(o) W(BAR + 0x2000 + (o))
#define GICC(o) W(0x50042000u + (o))
#define PENDING (W(0x50041210u) & 12) /* GICD_ISPENDR4, INTIDs 130/131 */
#define ALL 0xFFFFFFFFu

__asm__(".section .text.start,\"ax\"\n"
        ".global _start\n_start:\n"
        "ldr x0, =0xa002fff0\nmov sp, x0\nb wifi\n.ltorg\n.previous");

static void line(const char *s) {
    while (*s)
        W(0x70006040u) = *s++;
    W(0x70006040u) = '\n';
}

static __attribute__((noreturn)) void finish(const char *s, u32 result) {
    line(s);
    W(0xA0030000u) = result;
    for (;;)
        __asm__ volatile ("wfe");
}

#define CHECK(expr) do { if (!(expr)) finish("FAIL " #expr, 2); } while (0)

static void delay(u32 us) {
    u32 start = NOW;
    while (NOW - start < us) {}
}

static void link_up(void) {
    /* MSELECT, PCIe/AFI clocks and PCIe lane 0. */
    CHECK(RP(0) == 0x0FAF10DE);
    W(0x50060000u) &= ~(1 << 5);
    CHECK(RP(0) == ALL);
    W(0x50060000u) |= 1 << 5;
    CAR(0x330) = (1 << 8) | (1 << 6);
    CAR(0x314) = (1 << 8) | (1 << 6);
    CAR(0x43C) = 1 << 14;
    CAR(0x2AC) = 1 << 13;
    CAR(0x4C4) = 1 << 30;
    CAR(0x0E8) = 1u << 31;
    CHECK((CAR(0x4C8) & (1 << 27)) && (CAR(0x0EC) & (1 << 11)));
    PAD(0x28) = 2;
    if (((W(0x70000804u) >> 4) & 15) == 2) {
        /* T210B01 UPHY management clock and indirect Gen1 PLL table. */
        CAR(0x680) |= 1 << 28;
        CAR(0x6D0) = 6;
        CAR(0x6D0) |= 1 << 8;
        static const u32 pll[] = {0x020000, 0x037051, 0x250130, 0x1E0017};
        for (u32 i = 0; i < 4; ++i)
            PAD(0x384) = (1 << 27) | (1 << 24) | pll[i];
        line("wifi mariko");
    } else {
        line("wifi erista");
    }
    PAD(0x364) = 1;
    CHECK(PAD(0x364) & 2);
    PAD(0x364) = 0;
    CHECK(!(PAD(0x364) & 2));
    PAD(0x360) = 8;
    CHECK(PAD(0x360) & (1 << 15));
    PAD(0x37C) = 1 << 12;
    CHECK(PAD(0x37C) & (1u << 31));
    PAD(0x37C) = 0;

    /* Type-1 configuration and downstream memory windows. */
    AFI(0x18) = 0x02000000;
    AFI(0x00) = 0x10000;
    AFI(0x30) = 0xFE100000;
    AFI(0x24) = 0x13000000;
    AFI(0x0C) = 0xD000;
    AFI(0x3C) = 0x130001;
    AFI(0xF8) &= ~4u;
    CAR(0x314) = 1 << 10;
    AFI(0xAC) = 1;
    AFI(0x118) = 8; /* REFCLK, PERST# asserted. */
    delay(11000);
    AFI(0x118) = 9;
    CHECK(!(RP(0xF00) & (1 << 30)));
    W(0x6000D10C) |= 2;
    W(0x6000D11C) |= 2;
    W(0x6000D12C) |= 2; /* PH1, WL_REG_ON */
    delay(50000);
    CHECK(!(RP(0xF00) & (1 << 30)));
    delay(10000);
    int up = !!(RP(0xF00) & (1 << 30));
    CHECK(CFG(0) == ALL); /* No secondary bus yet. */
    H(0x0100101A) = 1;                 /* Subordinate bus, latency. */
    B(0x01001019) = 1;                 /* Secondary bus. */
    CHECK(B(0x01001019) == 1 && H(0x0100101A) == 1);
    CHECK(RP(0x18) == 0x00010100);
    if (!up) {
        CHECK(CFG(0) == ALL);
        finish("wifi absent", 1);
    }
    CHECK((RP(0x90) >> 16) == 0x3011 && CFG(0) == 0x43EC14E4);
}

static void layout(void) {
    CFG(4) = 0;
    CFG(0x10) = ALL;
    CFG(0x18) = ALL;
    CHECK(CFG(0x10) == 0xFFFF8004u && CFG(0x18) == 0xFFC00004u);
    CFG(0x10) = 0x13000000;
    CFG(0x18) = 0x13400000;
    CHECK(W(0x13000000) == ALL);
    CFG(4) = 2; /* MEM only. */
    CFG(0x80) = 0x18000000;
    if (W(0x13000000) == ALL) {
        CHECK(W(0x13580000) == ALL);
        finish("wifi faulty", 1);
    }
    CHECK(W(0x13000000) == 0x14024356);
    W(0x13580000) = 0x13579BDF;
    W(0x1363FFFC) = 0x2468ACE0;
    CFG(0x10) = BAR;
    CFG(0x18) = MEM;
    CHECK(W(0x13000000) == ALL && W(0x13580000) == ALL);
    CHECK(W(BAR) == 0x14024356 && W(BAR + 0x8000) == ALL);
    CHECK(H(BAR) == 0x4356 && B(BAR + 3) == 0x14);
    CFG(0x1C) = 1; /* A 64-bit BAR above 4 GiB cannot alias low memory. */
    CHECK(CHIP(0x180000) == ALL);
    CFG(0x1C) = 0;
    CHIP(0) = 0x11223344;
    B(MEM + 1) = 0x55;
    H(MEM + 2) = 0x6677;
    CHECK(CHIP(0) == 0x66775544);
    CHIP(0x3FFFFC) = 0x99887766;
    CHECK(CHIP(0x3FFFFC) == 0x99887766);
    PCIE(0x120) = 0x80;
    CHECK(PCIE(0x124) == CFG(0x80));
    CHECK(CHIP(0x180000) == 0x13579BDF && CHIP(0x23FFFC) == 0x2468ACE0);
    CHECK(CHIP(0x400000) == ALL);
    W(BAR + 0x7FFC) = 0x11223344;
    CHIP(0x3FFFFC) = 0x55667788;
    CHECK(W(BAR + 0x7FFC) == 0x11223344 && CHIP(0x3FFFFC) == 0x55667788);
    CFG(0x80) = 0x23F000;
    CHECK(W(BAR + 0xFFC) == 0x2468ACE0);
    W(BAR + 0xFFC) = 0;
    CHECK(CHIP(0x23FFFC) == 0);

    /* Follow the ChipCommon EROM pointer and inspect the core descriptors. */
    CFG(0x80) = W(BAR + 0x30FC);
    CHECK(CFG(0x80) == 0x18109000);
    static const u16 id[] = {0x800, 0x812, 0x83E, 0x83C};
    for (u32 i = 0; i < 4; ++i) {
        CHECK(((W(BAR + 16 * i) >> 8) & 0xFFF) == id[i]);
        CHECK((W(BAR + 16 * i + 8) & ~4095u) == 0x18000000 + i * 4096);
    }
    CHECK(W(BAR + 64) == 15);
    CFG(0x80) = 0x18002000;
    CHECK(W(BAR + 4) == 0x42 && W(BAR + 0x44) == 15);
    line("wifi link, BAR relocation and EROM OK");
}

/* The second pass moves all guest DMA, including the indices, behind the
 * AFI SMMU. Keep the identity addresses poisoned to detect bypasses. */
#define VA 0xC1000000u
#define RAM 0xC2000000u
#define ROOT 0xC3000000u
#define PT (ROOT + 4096)
#define RING(r) (RAM + 512 * (r))
#define INPUT (RAM + 0x1000)
#define EVENT(i) (RAM + 0x2000 + 512 * (i))
#define REPLY (RAM + 0x3FF0)
#define TX (RAM + 0x5000)
#define RX (RAM + 0x6000)
#define DONE (1u << 16)
#define MAIL (1u << 8)
enum { CONTROL, RECEIVE, CONTROL_DONE, TX_DONE, RX_DONE, FLOW };
enum { H2D_W, H2D_R, D2H_W, D2H_R };
static const u8 stride[] = {40, 32, 24, 16, 32, 48};
static u32 indices[4], msi;
#define IDX(array, slot) W(indices[array] + 4 * (slot))

static void fill(u32 addr, u32 bytes, u32 pattern) {
    for (u32 i = 0; i < bytes; i += 4)
        W(addr + i) = pattern;
}

static u32 dma(u32 addr) {
    return msi ? VA + (addr - RAM) : addr;
}

static void translate(void) {
    fill(VA, 0x8000, 0xA5A5A5A5);
    fill(ROOT, 8192, 0);
    W(ROOT + 4 * (VA >> 22)) = 0xF0000000 | (PT >> 12);
    for (u32 i = 0; i < 8; ++i)
        W(PT + 4 * i) = 0xE0000000 | ((RAM >> 12) + i);
    MC(0x1C) = 3;
    MC(0x20) = 0xE0000000 | (ROOT >> 12);
    MC(0x238) = 0x80000003;
    MC(0x228) |= 1 << 14;
    MC(0x22C) |= 1 << 17;
    MC(0x10) = 1;
}

static void setup_irq(void) {
    /* Poll IAR with exceptions masked so every notification is counted. */
    W(0x50041000) = 1;
    W(0x50041110) = 12; /* enable INTIDs 130 and 131 */
    W(0x50041880) = 0x01010000;
    GICC(4) = 0xFF;
    GICC(0) = 1;
    if (msi) {
        /* Follow the PCI capability chain from PM through PCIe to MSI. */
        CHECK(CFG(4) & (1 << 20));
        u32 cap = CFG(0x34) & 255;
        CHECK(cap == 0x40 && (CFG(cap) & 255) == 1);
        cap = (CFG(cap) >> 8) & 255;
        CHECK(cap == 0x48 && (CFG(cap) & 255) == 0x10);
        cap = (CFG(cap) >> 8) & 255;
        CHECK(cap == 0xA0 && CFG(cap) == 0x00800005);
        AFI(0x60) = 1;
        AFI(0x64) = 0x90000000u >> 8;
        AFI(0x68) = 0x90000000;
        AFI(0x90) = 1 << 5; /* Vector 37. */
        AFI(0xB4) = 1 << 8;
        CFG(cap + 4) = 0x90000000;
        CFG(cap + 8) = 0;
        CFG(cap + 12) = 37;
        CFG(cap) |= 1 << 16;
    } else {
        AFI(0xB4) = 1;
    }
    PCIE(0x4C) = MAIL | DONE;
    CHECK(!PENDING);
}

static void ack(u32 cause) {
    CHECK(PCIE(0x48) == cause);
    CHECK(PENDING == (msi ? 8 : 4));
    CHECK(!!(CFG(4) & (1 << 19)) == !msi);
    CHECK(AFI(0xB8) == (msi ? 0u : 6u));
    u32 irq = GICC(0x0C);
    CHECK(irq == (msi ? 131u : 130u));
    PCIE(0x48) = cause;
    CHECK(!PCIE(0x48));
    if (msi) {
        CHECK(PENDING == 8 && AFI(0x70) == 32);
        AFI(0x70) = 32;
        CHECK(!AFI(0x70));
    }
    CHECK(!PENDING && !(CFG(4) & (1 << 19)));
    GICC(0x10) = irq;
    CHECK(GICC(0x0C) == 1023);
}

static u32 boot(void) {
    CFG(0x70) = 0x18102000; /* CR4 wrapper */
    CHECK(W(BAR + 0x1800) == 1);
    W(BAR + 0x1408) = 0x21;
    W(BAR + 0x1800) = 0;
    CHECK(!CHIP(0x23FFFC));
    W(BAR + 0x1408) = 1;
    u32 shared = CHIP(0x23FFFC);
    CHECK(shared == 0x230000 && CHIP(shared) == 0x10005);
    u32 info = CHIP(shared + 48), rings = CHIP(info);
    CHECK((CHIP(info + 52) & 65535) == 42);
    for (u32 i = 0; i < 4; ++i) {
        indices[i] = MEM + CHIP(info + 4 + 4 * i);
        if (msi) {
            indices[i] = RAM + 0x7000 + 256 * i;
            CHIP(info + 20 + i * 8) = dma(indices[i]);
            CHIP(info + 24 + i * 8) = 0;
        }
        CHECK(!IDX(i, 0));
    }
    for (u32 i = 0; i < FLOW; ++i) {
        u32 slot = rings + 16 * i;
        CHIP(slot + 4) = 8 | (stride[i] << 16);
        CHIP(slot + 8) = dma(RING(i));
        CHIP(slot + 12) = 0;
    }
    return shared;
}

/* Eight entries per ring. Association alone fills all seven available
 * completion slots. Index 2 on H2D belongs to the first dynamic flow. */
static u32 prepare(u32 ring, u32 type, u32 cookie) {
    u32 slot = ring == FLOW ? 2 : ring;
    u32 wr = IDX(H2D_W, slot);
    CHECK(wr < 8 && wr == IDX(H2D_R, slot));
    u32 item = RING(ring) + wr * stride[ring];
    fill(item, stride[ring], 0);
    W(item) = type;
    W(item + 4) = cookie;
    return item;
}

static void submit(u32 ring, int fault) {
    u32 slot = ring == FLOW ? 2 : ring;
    u32 rd = IDX(H2D_R, slot), wr = IDX(D2H_W, 0);
    IDX(H2D_W, slot) = (rd + 1) & 7;
    if (!(CFG(4) & 4)) {
        PCIE(0x140) = 1;
        CHECK(IDX(H2D_R, slot) == rd && !PCIE(0x48));
        CFG(4) = 6;
    }
    if (fault) {
        /* Deny the second page of an already posted scan response. Neither
         * the first 16 bytes nor even its ACK may be written on failure. */
        u32 done = RING(CONTROL_DONE) + wr * stride[CONTROL_DONE];
        fill(done, 24, 0xDDDDDDDD);
        fill(REPLY, 176, 0xCCCCCCCC);
        W(PT + 4 * 4) &= ~(1u << 30);
        MC(0x34) = 0;
        MC(0x30) = 0;
        PCIE(0x140) = 1;
        CHECK((MC(0) & (1 << 10)) && (MC(8) & 0x700100FF) == 0x60010031);
        CHECK(MC(12) == VA + 0x4000);
        CHECK(IDX(H2D_R, slot) == rd && IDX(D2H_W, 0) == wr);
        CHECK(!PCIE(0x48) && !PENDING);
        for (u32 i = 0; i < 176; i += 4)
            CHECK(W(REPLY + i) == 0xCCCCCCCC);
        for (u32 i = 0; i < 24; i += 4)
            CHECK(W(done + i) == 0xDDDDDDDD);
        W(PT + 4 * 4) |= 1u << 30;
        MC(0x34) = 0;
        MC(0x30) = 0;
        MC(0) = 1 << 10;
    }
    PCIE(0x140) = 1;
    CHECK(IDX(H2D_R, slot) == ((rd + 1) & 7));
    CHECK(!(MC(0) & (1 << 10)));
}

static u32 pop(u32 ring, u32 type, u32 cookie) {
    u32 slot = ring - CONTROL_DONE;
    u32 rd = IDX(D2H_R, slot);
    CHECK(rd < 8 && rd != IDX(D2H_W, slot));
    u32 item = RING(ring) + rd * stride[ring];
    CHECK(B(item) == type && W(item + 4) == cookie);
    IDX(D2H_R, slot) = (rd + 1) & 7;
    return item;
}

static void buffer(u32 type, u32 cookie, u32 dest) {
    u32 p = prepare(CONTROL, type, cookie);
    W(p + 8) = 512;
    W(p + 16) = dma(dest);
    submit(CONTROL, 0);
    CHECK(!PCIE(0x48));
}

static void command(u32 cmd, u32 input, int status, u32 output,
                    const u8 *events, u32 count) {
    buffer(11, 0x1000 + cmd, REPLY);
    for (u32 i = 0; i < count; ++i)
        buffer(13, 0x2000 + i, EVENT(i));
    u32 id = 0x3000 + cmd;
    u32 p = prepare(CONTROL, 9, id);
    W(p + 8) = cmd;
    W(p + 12) = id | (input << 16);
    W(p + 16) = 512;
    W(p + 24) = dma(INPUT);
    submit(CONTROL, msi && cmd == 51);
    p = pop(CONTROL_DONE, 10, id);
    CHECK(W(p + 12) == cmd);
    p = pop(CONTROL_DONE, 12, 0x1000 + cmd);
    CHECK(H(p + 8) == (u16)status && H(p + 12) == output);
    CHECK(H(p + 14) == id && W(p + 16) == cmd);
    for (u32 i = 0; i < count; ++i) {
        p = pop(CONTROL_DONE, 14, 0x2000 + i);
        u32 e = EVENT(i);
        CHECK(H(p + 12) >= 74 && H(e + 12) == 0x6C88);
        CHECK(__builtin_bswap32(W(e + 28)) == events[i] && !W(e + 32));
        if (events[i] == 16)
            CHECK(B(e + 27) == (cmd == 26));
    }
    CHECK(IDX(D2H_W, 0) == IDX(D2H_R, 0));
    ack(DONE);
}

static void loopback(void) {
    u32 p = prepare(CONTROL, 3, 0x4000);
    W(p + 20) = 2 << 16;
    W(p + 28) = 8 | (stride[FLOW] << 16);
    W(p + 32) = dma(RING(FLOW));
    submit(CONTROL, 0);
    p = pop(CONTROL_DONE, 4, 0x4000);
    CHECK(W(p + 8) == (2 << 16));
    ack(DONE);

    p = prepare(RECEIVE, 17, 0x4001);
    W(p + 8) = 512 << 16;
    W(p + 24) = dma(RX);
    submit(RECEIVE, 0);
    CHECK(!PCIE(0x48));
    static const u8 header[] = {2, 0x43, 0x56, 0, 0, 1, 2, 0x43, 0x56, 0, 0, 2, 0x88, 0xB5};
    p = prepare(FLOW, 15, 0x4002);
    for (u32 i = 0; i < sizeof(header); ++i)
        B(p + 8 + i) = B(TX + i) = header[i];
    for (u32 i = sizeof(header); i < 64; ++i)
        B(TX + i) = i ^ 0x5A;
    W(p + 32) = dma(TX + 14);
    W(p + 40) = 50 << 16;
    submit(FLOW, 0);
    p = pop(TX_DONE, 16, 0x4002);
    CHECK(W(p + 8) == (2 << 16));
    p = pop(RX_DONE, 18, 0x4001);
    CHECK(H(p + 14) == 64 && H(p + 18) == 1);
    for (u32 i = 0; i < 64; ++i)
        CHECK(B(RX + i) == B(TX + i));
    ack(DONE);
}

static void session(u32 use_msi) {
    msi = use_msi;
    fill(RAM, 0x8000, 0);
    if (msi)
        translate();
    u32 shared = boot();
    setup_irq();
    command(2, 0, 0, 0, (u8[]){54}, 1);          /* UP */
    command(50, 0, 0, 0, (u8[]){26}, 1);         /* SCAN */
    command(51, 0, 0, 176, 0, 0);                /* SCAN_RESULTS */
    CHECK(W(REPLY) == 176 && W(REPLY + 4) == 109 && W(REPLY + 8) == 1);
    CHECK(W(REPLY + 20) == 0x00564302 && H(REPLY + 24) == 0x0100);
    CHECK(H(REPLY + 84) == 0x1006 && B(REPLY + 30) == 11);
    if (msi)
        line("wifi AFI fault repaired");
    W(INPUT) = 11;
    for (u32 i = 0; i < 11; ++i) {
        CHECK(B(REPLY + 31 + i) == "RCM-Offline"[i]);
        B(INPUT + 4 + i) = B(REPLY + 31 + i);
    }
    command(26, 36, 0, 0, (u8[]){3, 7, 1, 16, 0}, 5);
    command(23, 0, 0, 6, 0, 0);                  /* GET_BSSID */
    CHECK(W(REPLY) == 0x00564302 && H(REPLY + 4) == 0x0100);
    loopback();
    command(52, 0, 0, 0, (u8[]){11, 16}, 2);    /* DISASSOC */
    command(23, 0, -17, 0, 0, 0);
    /* 14 control descriptors + 9 events + one flow wrap both rings. */
    CHECK(!IDX(H2D_R, 0) && !IDX(D2H_W, 0));
    PCIE(0x140) = 1;
    CHECK(!PCIE(0x48) && !PENDING);
    CHIP(CHIP(shared + 40)) = 1;
    PCIE(0x144) = 1;                             /* D3 inform */
    CHECK(CHIP(CHIP(shared + 44)) == 1);
    ack(MAIL);
    if (msi)
        for (u32 i = 0; i < 0x8000; i += 4)
            CHECK(W(VA + i) == 0xA5A5A5A5);
    line(msi ? "wifi MSI scan join echo disconnect OK" : "wifi INTx scan join echo disconnect OK");
}

void wifi(void) {
    link_up();
    layout();
    session(0);
    W(BAR + 0x3080) = 1; /* ChipCommon watchdog */
    CHECK(!CHIP(0x23FFFC) && !PCIE(0x48) && !PCIE(0x4C));
    session(1);
    /* Mask vector 37, then unmask it with a D3 ACK still latched. Dropping
     * WL_REG_ON must retire the interrupt and invalidate the old mappings. */
    AFI(0x90) = 0;
    CHIP(CHIP(0x230000 + 40)) = 1;
    PCIE(0x144) = 1;
    CHECK(!PENDING && AFI(0x70) == 32);
    AFI(0x90) = 32;
    CHECK(PENDING == 8);
    W(0x6000D12C) &= ~2u;
    CHECK(!PENDING && !AFI(0x70) && CFG(0) == ALL);
    CHECK(CHIP(0x23FFFC) == ALL && W(BAR) == ALL);
    finish("wifi healthy", 1);
}
