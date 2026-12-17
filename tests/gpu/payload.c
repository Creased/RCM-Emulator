/* GM20B guest. No firmware or renderer. Drive the USERD rings from the BPMP
 * and use a separate GMMU address space for each channel. */
typedef unsigned int u32;
#define W(addr) (*(volatile u32 *)(addr))
#define GPU(off) W(0x57000000u + (off))
#define CCSR(c) GPU(0x800000 + 8 * (c))
#define GET(c) GPU(0x1000088 + 512 * (c))
#define PUT(c) GPU(0x100008C + 512 * (c))
#define FAULT (1u << 28)
#define STALL (W(0x50041214u) & (1u << 29)) /* GICD_ISPENDR5, SPI 157 */
#define ID(c) (40u + (c))
#define SYNC(c) W(0x50003080u + 4 * ID(c))
#define EARLY(c) W(0x50003080u + 4 * (ID(c) + 2))

#define INST(c) (0xC4000000u + (c) * 0x400000)
#define PDB(c) (INST(c) + 0x10000)
#define SPT(c) (INST(c) + 0x40000)
#define PTE(c, i) W(SPT(c) + 8 * (i))
#define PAGE(c, i) (INST(c) + 0x80000 + (i) * 0x2000)
#define VALID 1u
#define RO 4u

/* Both channels use these same addresses, well above the 4 GiB mark.
 * The FIFO and pushbuffers occupy pages 0 and 1. Each transfer starts
 * 32 bytes before a page boundary and touches two nonadjacent RAM pages. */
#define HI 0x11u
#define LO 0xC0000000u
#define SRC 2u
#define DST 4u
#define SEM(c) W(PAGE(c, DST) + 4)
#define VA(i) (LO + (i) * 4096u)
#define START 0xFE0u
#define INC(m, n) (0x20000000u | ((n) << 16) | (4u << 13) | (m))
#define IMM(m, v) (0x80000000u | ((v) << 16) | (4u << 13) | (m))
#define GUARD 0x55555555u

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

static void bind(u32 c) {
    /* 4 KiB PTEs in both channels. The 64K/128K large-page selector
     * changes the number of small pages addressed by each PDE. */
    u32 shift = c ? 26 : 27;
    u32 index = (HI << (32 - shift)) | (LO >> shift);
    u32 pde = PDB(c) + index * 8;
    W(pde) = 0;
    W(pde + 4) = (SPT(c) >> 8) | 5;
    for (u32 i = 0; i < 6; ++i) {
        PTE(c, i) = (PAGE(c, i) >> 8) | VALID | (i < DST ? RO : 0);
        W(SPT(c) + i * 8 + 4) = 0;
    }
    W(INST(c) + 0x48) = VA(0);
    W(INST(c) + 0x4C) = HI | (2u << 16); /* Four FIFO entries. */
    W(INST(c) + 0x200) = PDB(c) | (c << 11);
    W(INST(c) + 0x204) = 0;
    CCSR(c) = 0x80000000u | (INST(c) >> 12);
    GPU(0x800004 + 8 * c) = 1 << 10;
    CHECK(GET(c) == 0 && PUT(c) == 0);
}

static u32 ram(u32 c, u32 page, u32 off) {
    u32 pos = START + off;
    return PAGE(c, page + (pos >> 12)) + (pos & 4095);
}

static void prepare(u32 c, u32 slot, int pitched, u32 seed) {
    for (u32 i = 0; i < 256; i += 4) {
        W(ram(c, SRC, i)) = seed + i;
        W(ram(c, DST, i)) = GUARD;
    }
    W(ram(c, DST, 0) - 4) = W(ram(c, DST, 256)) = GUARD;
    W(PAGE(c, DST) + 4096) = GUARD;  /* Gap in the physical allocation. */
    SEM(c) = GUARD;

    volatile u32 *pb = (volatile u32 *)(PAGE(c, 1) + 128 * slot);
    u32 n = 0;
    pb[n++] = INC(0, 1);
    pb[n++] = 0xB0B5;                /* MAXWELL_DMA_COPY_A */
    pb[n++] = INC(0x1D, 1);          /* Must not be replayed after a fault. */
    pb[n++] = ((ID(c) + 2) << 8) | 1;
    pb[n++] = INC(0x90, 3);          /* Four-byte DMA semaphore release. */
    pb[n++] = HI;
    pb[n++] = VA(DST) + 4;
    pb[n++] = seed;
    pb[n++] = INC(0x100, 8);
    pb[n++] = HI;
    pb[n++] = VA(SRC) + START;
    pb[n++] = HI;
    pb[n++] = VA(DST) + START;
    pb[n++] = 80;
    pb[n++] = 96;
    pb[n++] = pitched ? 64 : 256;
    pb[n++] = pitched ? 3 : 1;
    pb[n++] = IMM(0xC0, (pitched ? 0x386u : 0x186u) | 8);
    pb[n++] = INC(0x1D, 1);          /* Host syncpoint increment. */
    pb[n++] = (ID(c) << 8) | 1;
    W(PAGE(c, 0) + slot * 8) = VA(1) + 128 * slot;
    W(PAGE(c, 0) + slot * 8 + 4) = HI | (n << 10);
}

static void verify(u32 c, int pitched, u32 seed) {
    CHECK(SEM(c) == (seed ? seed : GUARD));
    for (u32 i = 0; i < 256; i += 4) {
        u32 row = i < 96 ? 0 : i < 192 ? 1 : 2;
        u32 x = i - row * 96;
        u32 want = GUARD;
        if (seed && (!pitched || x < 64))
            want = seed + (pitched ? row * 80 + x : i);
        CHECK(W(ram(c, DST, i)) == want);
    }
    CHECK(W(ram(c, DST, 0) - 4) == GUARD);
    CHECK(W(ram(c, DST, 256)) == GUARD);
    CHECK(W(PAGE(c, DST) + 4096) == GUARD);
}

static void blocked(u32 slot, u32 before) {
    u32 early = EARLY(0);
    PUT(0) = slot + 1;
    CHECK(GET(0) == slot && SYNC(0) == before && EARLY(0) == early);
    CHECK((GPU(0x2100) & FAULT) && STALL);
    GPU(0x2140) = 0;
    CHECK((GPU(0x2100) & FAULT) && !STALL);
    GPU(0x2140) = FAULT;
    CHECK(STALL);
    verify(0, 0, 0);
    GPU(0x2100) = FAULT;
    CHECK(!(GPU(0x2100) & FAULT) && !STALL);
}

static void complete(u32 c, u32 put, u32 before, int pitched, u32 seed) {
    u32 early = EARLY(c);
    PUT(c) = put;
    CHECK(GET(c) == put && SYNC(c) == before + 1 && EARLY(c) == early + 1);
    CHECK(!(GPU(0x2100) & FAULT));
    verify(c, pitched, seed);
    PUT(c) = put;                    /* No replay of a retired entry. */
    CHECK(GET(c) == put && SYNC(c) == before + 1 && EARLY(c) == early + 1);
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    int mariko = ((W(0x70000804u) >> 4) & 15) == 2;
    CHECK(GPU(0) == (mariko ? 0x12E000A1u : 0x12B000A1u));
    line(mariko ? "gpu mariko" : "gpu erista");
    GPU(0x2254) = 0x10000000;        /* BAR1 USERD at offset zero. */
    GPU(0x2140) = FAULT;
    CHECK(!STALL);
    bind(0);
    bind(1);
    u32 a = SYNC(0), b = SYNC(1);

    /* A missing second input page cannot commit even the first 32 bytes.
     * Channel 1 can still access its own mapping for exactly the same VA. */
    prepare(0, 0, 1, 0xA000);
    u32 saved = PTE(0, SRC + 1);
    PTE(0, SRC + 1) = 0;
    blocked(0, a);
    prepare(1, 0, 0, 0xB000);
    complete(1, 1, b, 0, 0xB000);
    verify(0, 0, 0);
    CHECK(GET(0) == 0 && SYNC(0) == a);
    PTE(0, SRC + 1) = saved;
    complete(0, 1, a++, 1, 0xA000);
    line("gpu isolated channels and input retry OK");

    /* A read-only second output page also leaves all destinations and
     * the syncpoint untouched. Retrying uses the identical GP_PUT value. */
    prepare(0, 1, 0, 0xA100);
    PTE(0, DST + 1) |= RO;
    blocked(1, a);
    PTE(0, DST + 1) &= ~RO;
    complete(0, 2, a++, 0, 0xA100);
    line("gpu output retry OK");

    for (u32 seq = 2; seq <= 4; ++seq) {
        u32 seed = 0xA000 + 256 * seq;
        prepare(0, seq & 3, seq & 1, seed);
        complete(0, (seq + 1) & 3, a++, seq & 1, seed);
    }
    CCSR(0) = 0;
    CHECK(GET(0) == 0 && PUT(0) == 0 && SYNC(0) == a);
    CHECK(GET(1) == 1 && SYNC(1) == b + 1);
    verify(1, 0, 0xB000);
    finish("gpu ring wrap and unbind OK");
}
