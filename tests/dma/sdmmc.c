/* Freestanding BPMP guest. Both controllers use the same IOVAs with
 * different ASIDs. The two sectors and two ADMA2 descriptors each cross
 * a page boundary with a physical gap between the backing pages. */
typedef unsigned int u32;

#define REG(a) (*(volatile u32 *)(a))
#define MC(off) REG(0x70019000u + (off))
#define VA 0xC1000000u
#define DESC (VA + 0x0FF8)
#define DATA (VA + 0x2E00)
#define FAULT (1u << 10)
#define RW 0xE0000000u

struct card {
    u32 host, ram, asid_reg, asid, read_id, letter;
};
static const struct card sd = {0x700B0000, 0xC0400000, 0xA94, 5, 96, 'A'};
static const struct card emmc = {0x700B0600, 0xC0410000, 0xAA0, 7, 99, 'C'};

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

static void setup(const struct card *c) {
    u32 root = c->ram, pt = root + 0x1000;
    for (u32 i = 0; i < 8192; i += 4)
        REG(root + i) = 0;
    REG(root + 4 * (VA >> 22)) = RW | (1 << 28) | (pt >> 12);
    for (u32 i = 0; i < 4; ++i)
        REG(pt + 4 * i) = RW | ((root + (i + 1) * 0x2000) >> 12);
    REG(root + 0x2FF8) = (512 << 16) | 0x21; /* Valid, transfer. */
    REG(root + 0x2FFC) = DATA;
    REG(root + 0x4000) = (512 << 16) | 0x23; /* Also end. */
    REG(root + 0x4004) = DATA + 512;
    MC(0x01C) = c->asid;
    MC(0x020) = RW | (root >> 12);
    MC(c->asid_reg) = (1u << 31) | c->asid;
}

enum fault { OK, DATA_DENIED, DESC_MISSING };

static void transfer(const struct card *c, int adma, int to_card, enum fault fault) {
    u32 host = c->host;
    MC(0x034) = 0; /* Flush page table and translation caches. */
    MC(0x030) = 0;
    REG(host + 0x30) = 0xFFFFFFFFu;
    REG(host + 0x28) = adma ? 0x10 : 0;
    REG(host + 0x58) = adma ? DESC : DATA;
    REG(host + 0x04) = (2 << 16) | 512;
    REG(host + 0x08) = 0;
    REG(host + 0x0C) = (to_card ? 25u : 18u) << 24 | (0x3A << 16) |
                       (to_card ? 0x27 : 0x37);
    u32 status = REG(host + 0x30) & 0xFFFF8003u;
    if (fault == OK) {
        if (status != 3 || (MC(0) & FAULT))
            finish("FAIL translated transfer");
        return;
    }

    /* A card read writes RAM. Descriptor fetches always read RAM. */
    int desc = fault == DESC_MISSING;
    int write = !desc && !to_card;
    u32 client = c->read_id + (write ? 4 : 0);
    u32 error = 0x60000000u | ((u32)write << 16) | client;
    if (status != (0x8001u | (1u << (desc ? 25 : 20))))
        finish("FAIL SDMMC error or unexpected transfer complete");
    if (!(MC(0) & FAULT) || (MC(8) & 0x703100FFu) != error ||
        MC(12) != VA + (desc ? 0x1000 : 0x3000))
        finish("FAIL wrong SDMMC fault address, client or direction");
    MC(0) = FAULT;
    if (MC(0) & FAULT)
        finish("FAIL fault acknowledge");
}

/* Each sector is filled with a different repeating byte. */
static void buffer(const struct card *c, u32 letter, int fill) {
    for (u32 i = 0; i < 2; ++i) {
        u32 base = c->ram + (i ? 0x8000 : 0x6E00);
        u32 word = (letter + i) * 0x01010101u;
        for (u32 off = 0; off < 512; off += 4) {
            if (fill)
                REG(base + off) = word;
            else if (REG(base + off) != word)
                finish("FAIL wrong or partially transferred sector");
        }
    }
}

/* A 12-byte ADMA2 descriptor straddles the page boundary. Only ASID slot
 * one is mapped, so dropping either high address word must fail. */
static void response(const struct card *c) {
    u32 host = c->host;
    u32 size = c == &sd ? 8 : 512;
    u32 dst = c->ram + 0x6E00;
    MC(c->asid_reg) = (1u << 31) | (c->asid << 8);
    REG(c->ram + 0x2FF8) = (size << 16) | 0x23;
    REG(c->ram + 0x2FFC) = DATA;
    REG(c->ram + 0x4000) = 1;
    REG(host + 0x28) = 0x18;
    REG(host + 0x58) = DESC;
    REG(host + 0x5C) = 1;
    REG(host + 0x04) = (1 << 16) | size;
    for (int deny = 1; deny >= 0; --deny) {
        u32 pte = c->ram + 0x1008;
        if (deny)
            REG(pte) &= ~(1u << 30);
        else
            REG(pte) |= 1u << 30;
        MC(0x034) = 0;
        MC(0x030) = 0;
        REG(dst) = REG(dst + 212) = 0xCCCCCCCC;
        if (c == &sd)
            REG(host + 0x0C) = 55u << 24;
        REG(host + 0x30) = 0xFFFFFFFFu;
        /* ACMD51 returns the SCR. eMMC CMD8 returns EXT_CSD. */
        REG(host + 0x0C) = ((c == &sd ? 51u : 8u) << 24) | (0x3A << 16) | 0x13;
        u32 status = REG(host + 0x30) & 0xFFFF8003u;
        if (deny) {
            if (status != 0x108001 || !(MC(0) & FAULT) || MC(12) != DATA ||
                (MC(8) & 0x703100FFu) != 0x60110000u + c->read_id + 4 ||
                REG(dst) != 0xCCCCCCCC || REG(dst + 212) != 0xCCCCCCCC)
                finish("FAIL denied card response");
            MC(0) = FAULT;
        } else if (status != 3 || MC(0) ||
                   (c == &sd ? REG(dst) != 0x00803502 : REG(dst + 212) != 2)) {
            finish("FAIL translated SCR or EXT_CSD");
        }
    }
}

static void exercise(const struct card *c) {
    transfer(c, 0, 0, OK);
    buffer(c, c->letter, 0); /* Verify the synthetic media before writing. */
    buffer(c, c->letter + 4, 1);
    transfer(c, 1, 1, OK);
    buffer(c, 'X', 1);
    transfer(c, 1, 0, OK);
    buffer(c, c->letter + 4, 0);

    /* Deny the second data page for SDMA and ADMA, then unmap only the
     * second descriptor. No failure may commit the first sector. */
    for (int test = 0; test < 3; ++test) {
        int adma = test != 0;
        enum fault fault = test == 2 ? DESC_MISSING : DATA_DENIED;
        u32 pte = c->ram + 0x1000 + (test == 2 ? 4 : 12);
        u32 saved = REG(pte);
        buffer(c, 'X', 1);
        REG(pte) = test == 2 ? 0 : saved & ~(1u << 30);
        transfer(c, adma, 0, fault);
        buffer(c, 'X', 0);
        REG(pte) = test == 2 ? 0 : saved & ~(1u << 31);
        transfer(c, adma, 1, fault);
        REG(pte) = saved;
        transfer(c, 0, 0, OK);
        buffer(c, c->letter + 4, 0);
    }
    response(c);
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    MC(0x200) = 0x204;
    MC(0x970) = 0x12;
    MC(0x204) = 0;  /* status is read-only */
    if (MC(0x204) != 0x204 || MC(0x974) != 0x12)
        finish("FAIL MC client flush");
    MC(0x200) &= ~4u;
    MC(0x970) = 0;
    if (MC(0x204) != 0x200 || MC(0x974) != 0)
        finish("FAIL MC client resume");
    MC(0x200) = 0;
    for (u32 i = 0; i < 4 * 4096; i += 4)
        REG(VA + i) = 0xA5A5A5A5u;
    setup(&sd);
    setup(&emmc);
    MC(0x234) |= 0x99; /* Translation for clients 96, 99, 100 and 103. */
    MC(0x010) = 1;
    exercise(&sd);
    line("dma SDMMC1 OK");
    exercise(&emmc);
    line("dma SDMMC4 OK");
    for (u32 i = 0; i < 4 * 4096; i += 4)
        if (REG(VA + i) != 0xA5A5A5A5u)
            finish("FAIL SDMMC identity write");
    finish("dma sdmmc done");
}
