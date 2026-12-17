/* BPMP guest. VIC reads interleaved even pages, writes the odd pages, and
 * window A on DC-A scans out the result under an independent ASID. */
typedef unsigned int u32;
#define W(addr) (*(volatile u32 *)(addr))
#define MC(o) W(0x70019000u + (o))
#define VIC(o) W(0x54340000u + (o))
#define DC(i) W(0x54200000u + 4 * (i))
#define UART 0x70006040u
#define NOW W(0x60005010u)
#define FAULT (1u << 10)
#define MC_IRQ (W(0x5004120Cu) & (1u << 13)) /* GICD_ISPENDR3, ID 109 */
#define WIDTH 720u
#define HEIGHT 1280u
#define BYTES (WIDTH * HEIGHT * 4)
#define PG 4096u
#define CFG 0xC0000F00u
#define SRC 0xC0400000u
#define DST 0xC0800000u
#define IMAGE 0xC4000000u
#define CONFIG 0xC5000000u
#define ROOT 0xC6000000u
#define DC_ROOT (ROOT + PG)
#define CFG_PT (ROOT + 2 * PG)
#define SRC_PT (ROOT + 3 * PG)
#define DST_PT (ROOT + 4 * PG)
#define DC_PT (ROOT + 5 * PG)
#define RO 0xA0000000u
#define WO 0x60000000u
#define RW 0xE0000000u
#define BYPASS 0xFF2468ACu
#define POISON 0xDEADBEEFu

static void line(const char *s) {
    while (*s)
        W(UART) = (unsigned char)*s++;
    W(UART) = '\n';
}

static __attribute__((noreturn)) void finish(const char *s) {
    line(s);
    W(0x7000D004u) = 0x78;
    W(0x7000D00Cu) = 0x0241;
    W(0x7000D000u) = 0x202;
    for (;;) {}
}

#define CHECK(expr) do { if (!(expr)) finish("FAIL " #expr); } while (0)

static void flush(void) {
    MC(0x34) = 0; /* PTC then TLB, all ASIDs. */
    MC(0x30) = 0;
}

static void fault(u32 client, u32 addr) {
    u32 expected = 0x60000000u | (client == 109 ? 1u << 16 : 0) | client;
    if (client == 1)
        expected |= 1u << 20; /* DC-A address bits 33:32 */
    CHECK(MC(0) & FAULT);
    CHECK((MC(8) & 0x703100FFu) == expected && MC(12) == addr);
    CHECK(MC_IRQ);
    MC(0) = FAULT;
    CHECK(!(MC(0) & FAULT) && !MC_IRQ);
}

/* The 0x610-byte configuration starts 256 bytes before a page boundary.
 * Slot 1 lives on the next page, two physical pages away under translation. */
static void config(u32 first, u32 second) {
    for (u32 i = 0; i < 0x100; i += 4)
        W(first + i) = 0;
    for (u32 i = 0; i < 0x510; i += 4)
        W(second + i) = 0;
    u32 slot = second + 0x40; /* 0x90 + 0xB0 */
    W(slot) = 1;
    W(first + 0x20) = W(slot + 0x40) = 36; /* X8R8G8B8, pitch */
    W(first + 0x24) = W(slot + 0x44) = ((HEIGHT - 1) << 14) | (WIDTH - 1);
    W(first + 0x18) = W(slot + 0x24) = W(slot + 0x30) = (WIDTH - 1) << 16;
    W(first + 0x1C) = W(slot + 0x2C) = W(slot + 0x34) = (HEIGHT - 1) << 16;
}

static u32 even(u32 offset) {
    return IMAGE + (offset & ~(PG - 1)) * 2 + (offset & (PG - 1));
}

static void setup(void) {
    for (u32 i = 0; i < 6 * PG; i += 4)
        W(ROOT + i) = 0;
    W(ROOT + 4 * (CFG >> 22)) = 0xF0000000u | (CFG_PT >> 12);
    W(ROOT + 4 * (SRC >> 22)) = 0xF0000000u | (SRC_PT >> 12);
    W(ROOT + 4 * (DST >> 22)) = 0xF0000000u | (DST_PT >> 12);
    W(DC_ROOT + 4 * (DST >> 22)) = 0xF0000000u | (DC_PT >> 12);
    W(CFG_PT) = RO | (CONFIG >> 12);
    W(CFG_PT + 4) = RO | ((CONFIG + 2 * PG) >> 12);
    config(CONFIG + 0xF00, CONFIG + 2 * PG);
    for (u32 i = 0; i < BYTES / PG; ++i) {
        u32 page = (IMAGE >> 12) + 2 * i;
        W(SRC_PT + 4 * i) = RO | page;
        W(DST_PT + 4 * i) = WO | (page + 1);
        W(DC_PT + 4 * i) = RO | (page + 1);
    }

    /* tests/display/check.py scenario 1 checks every pixel independently. */
    u32 off = 0;
    for (u32 y = 0; y < HEIGHT; ++y) {
        for (u32 x = 0; x < WIDTH; ++x, off += 4) {
            W(even(off)) = 0xFF000000u | ((x * 7 & 255) << 16) |
                           ((y * 3 & 255) << 8) | ((x ^ y) & 255);
            W(even(off) + PG) = POISON;
            W(SRC + off) = BYPASS;
            W(DST + off) = POISON;
        }
    }

    MC(0x1C) = 3;
    MC(0x20) = RW | (ROOT >> 12);
    MC(0x284) = 0x80000003; /* VIC */
    MC(0x1C) = 4;
    MC(0x20) = RW | (DC_ROOT >> 12);
    MC(0x240) = 0x80000400; /* DC-A, ASID 4 only for IOVAs in the second 4 GiB */
    MC(0x228) |= 1 << 1;
    MC(0x234) |= (1 << 12) | (1 << 13);
    MC(0x14) = 0x20000030;
    MC(0x18) = 0x2000003F;
    MC(4) = FAULT;
    flush();
    MC(0x10) = 1;
}

static void check_unwritten(void) {
    for (u32 off = 0; off < BYTES; off += 4)
        CHECK(W(even(off) + PG) == POISON && W(DST + off) == POISON);
}

static void compose(void) {
    VIC(0x1500) = CFG >> 8;
    VIC(0x1510) = SRC >> 8; /* Slot 1 */
    VIC(0x1880) = DST >> 8;
    VIC(0x18A0) = 0x1F05;
    CHECK(!(MC(0) & FAULT));

    /* A failed reload invalidates the previously latched configuration.
     * Even with the mapping repaired, compose must wait for another load. */
    u32 config_page = W(CFG_PT + 4);
    W(CFG_PT + 4) = 0;
    flush();
    VIC(0x18A0) = 0x1F05;
    fault(108, CFG + 0x100);
    W(CFG_PT + 4) = config_page;
    flush();
    VIC(0x1400) = 1;
    CHECK(!(MC(0) & FAULT));
    check_unwritten();

    VIC(0x18A0) = 0x1F05;
    u32 source = W(SRC_PT + 4);
    W(SRC_PT + 4) = 0;
    flush();
    VIC(0x1400) = 1;
    fault(108, SRC + PG);
    check_unwritten();
    W(SRC_PT + 4) = source;

    u32 target = W(DST_PT + 4);
    W(DST_PT + 4) = RO | (target & 0x3FFFFF);
    flush();
    VIC(0x1400) = 1;
    fault(109, DST + PG);
    check_unwritten();
    W(DST_PT + 4) = target;
    flush();
    VIC(0x1400) = 1;
    CHECK(!(MC(0) & FAULT));
    for (u32 off = 0; off < BYTES; off += 4) {
        CHECK(W(even(off) + PG) == W(even(off)));
        CHECK(W(DST + off) == POISON);
    }
    line("display dma VIC OK");
}

static void frame(void) {
    DC(0x041) = 1u << 24; /* NC_HOST_TRIG */
    u32 t = NOW;
    while (!(DC(0x037) & 2))
        CHECK(NOW - t < 50000);
    DC(0x037) = 2;
}

static void scanout(void) {
    DC(0x409) = (HEIGHT << 16) | WIDTH;
    DC(0x039) = 2;
    DC(0x037) = 2;
    DC(0x042) = 1 << 4;
    DC(0x703) = 0xC;
    DC(0x705) = (HEIGHT << 16) | WIDTH;
    DC(0x706) = (HEIGHT << 16) | (WIDTH * 4);
    DC(0x70A) = WIDTH * 4;
    DC(0x800) = DST;
    DC(0x80D) = 1; /* DC_WINBUF_START_ADDR_HI */
    DC(0x700) = 1u << 30;
    DC(0x041) = 0x300;
    DC(0x041) = 3;

    line("display dma ready");
    u32 t = NOW;
    while (!(W(UART + 0x14) & 1))
        CHECK(NOW - t < 500000);
    CHECK(W(UART) == 'G');

    /* No window or framebuffer writes between frames. The missing page
     * hides the whole window, including pixels on the preceding page. */
    u32 page = W(DC_PT + 4);
    W(DC_PT + 4) = 0;
    flush();
    DC(0x032) = 2 << 5;
    frame();
    fault(1, DST + PG);
    W(DC_PT + 4) = page;
    flush();
    frame();
    CHECK(!(MC(0) & FAULT));
    W(DC_PT + 4) = WO | (page & 0x3FFFFF);
    flush();
    frame();
    fault(1, DST + PG);

    /* Keep DC's failed mapping in place while returning both clients to
     * identity addressing. The direct source is a distinct solid colour. */
    MC(0x10) = 0;
    config(CFG, CFG + 0x100);
    VIC(0x18A0) = 0x1F05;
    VIC(0x1400) = 1;
    for (u32 off = 0; off < BYTES; off += 4) {
        CHECK(W(DST + off) == BYPASS);
        CHECK(W(even(off) + PG) == W(even(off)));
    }
    DC(0x80D) = 0;
    DC(0x041) = 0x300;
    DC(0x041) = 3;
    frame();
    CHECK(!(MC(0) & FAULT) && !MC_IRQ);
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    DC(0x032) = 0;
    setup();
    compose();
    scanout();
    finish("display dma done");
}
