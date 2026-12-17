/* Freestanding BPMP storage regression. Require every fixture marker to
 * match before writing anything. See fixtures.py for the disk layout. */
typedef unsigned int u32;

#define REG(a) (*(volatile u32 *)(a))
#define UART REG(0x70006040u)
#define NOW REG(0x60005010u)
#define SCRATCH0 REG(0x7000E450u)
#define RESTARTED 0x53544F52u
#define SDMMC1 0x700B0000u
#define SDMMC4 0x700B0600u
#define BUF ((volatile u32 *)0xC0000000u)
#define DESC ((volatile u32 *)0xC0001000u)

enum { GPP, BOOT0, BOOT1, SD };

static void line(const char *s) {
    while (*s)
        UART = *s++;
    UART = '\n';
}

static __attribute__((noreturn)) void finish(const char *result) {
    line(result);
    /* Power off through I2C5 and the MAX77620. */
    REG(0x7000D004u) = 0x78;
    REG(0x7000D00Cu) = 0x0241;
    REG(0x7000D000u) = 0x202;
    for (;;) {}
}

static void command(u32 host, u32 cmd, u32 arg, u32 mode) {
    u32 done = mode ? 3 : 1; /* Command complete, plus transfer complete for data. */
    REG(host + 0x30) = 0xFFFFFFFFu;
    REG(host + 0x08) = arg;
    REG(host + 0x0C) = (cmd << 24) | ((mode ? 0x3Au : 0x1Bu) << 16) | mode;
    u32 start = NOW;
    for (;;) {
        u32 status = REG(host + 0x30);
        if (status & 0xFFFF8000u)
            finish("FAIL SDMMC command error");
        if ((status & done) == done)
            return;
        if (NOW - start > 100000)
            finish("FAIL SDMMC command timeout");
    }
}

static void transfer(u32 part, u32 lba, u32 blocks, int write) {
    u32 host = part == SD ? SDMMC1 : SDMMC4;
    if (part != SD)
        command(host, 6, (3u << 24) | (179 << 16) | (part << 8), 0);

    /* A single-block command must ignore a stale multi-block count. */
    REG(host + 0x04) = ((blocks == 1 ? 2 : blocks) << 16) | 512;
    if (write && part == SD) {
        /* ADMA2 splits a single sector across two descriptors. The second
         * partial write must preserve the first 200 bytes in the overlay. */
        DESC[0] = (200 << 16) | 0x21;
        DESC[1] = (u32)BUF;
        DESC[2] = (312 << 16) | 0x23;
        DESC[3] = (u32)BUF + 200;
        REG(host + 0x28) = 0x10;
        REG(host + 0x58) = (u32)DESC;
    } else {
        REG(host + 0x28) = 0;
        REG(host + 0x58) = (u32)BUF;
    }
    u32 mode = 3 | (write ? 0 : 0x10) | (blocks > 1 ? 0x24 : 0);
    command(host, (write ? 24 : 17) + (blocks > 1), lba, mode);
}

/* Each word encodes its medium, sector and position within the sector.
 * The top bit changes only on written sectors. */
static u32 marker(u32 part, u32 lba, u32 i, int changed) {
    return ((part + 1) << 24) | (lba << 8) | i | ((u32)changed << 31);
}

static void verify(u32 part, u32 start, u32 blocks, int written) {
    static const char *const errors[] = {
        "FAIL GPP marker", "FAIL BOOT0 marker", "FAIL BOOT1 marker", "FAIL SD marker"
    };
    for (u32 i = 0; i < 128 * blocks; ++i)
        BUF[i] = 0;
    transfer(part, start, blocks, 0);
    for (u32 i = 0; i < 128 * blocks; ++i) {
        u32 lba = start + i / 128;
        int changed = written && (lba == 3 || (part == GPP && lba == 4));
        if (BUF[i] != marker(part, lba, i % 128, changed))
            finish(errors[part]);
    }
}

/* A failed two-sector ADMA write must leave even its first sector alone.
 * Also check that an unsupported partition cannot fall through to GPP. */
static void reject_write(u32 part, u32 start) {
    command(SDMMC4, 6, (3u << 24) | (179 << 16) | (part << 8), 0);
    DESC[0] = (512 << 16) | 0x21;
    DESC[1] = (u32)BUF;
    DESC[2] = (512 << 16) | 0x23;
    DESC[3] = (u32)BUF + 512;
    REG(SDMMC4 + 0x28) = 0x10;
    REG(SDMMC4 + 0x58) = (u32)DESC;
    REG(SDMMC4 + 0x04) = (2 << 16) | 512;
    REG(SDMMC4 + 0x30) = 0xFFFFFFFFu;
    REG(SDMMC4 + 0x08) = start;
    REG(SDMMC4 + 0x0C) = (25 << 24) | (0x3A << 16) | 0x27;
    if ((REG(SDMMC4 + 0x30) & 0xFFFF8003u) != 0x00108001u)
        finish("FAIL expected data timeout");
}

static void verify_all(int written) {
    /* EXT_CSD.SEC_COUNT describes only the GPP, even on a combined dump. */
    REG(SDMMC4 + 0x28) = 0;
    REG(SDMMC4 + 0x58) = (u32)BUF;
    REG(SDMMC4 + 0x04) = (1 << 16) | 512;
    command(SDMMC4, 8, 0, 0x13);
    if (BUF[212 / 4] != 8 || ((BUF[226 / 4] >> 16) & 255) != 32)
        finish("FAIL EXT_CSD capacity");
    for (u32 part = GPP; part <= SD; ++part) {
        verify(part, 0, 8, written);
        if (part == BOOT0 || part == BOOT1)
            verify(part, 8191, 1, written);
    }
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    if (SCRATCH0 == RESTARTED) {
        verify_all(1);
        finish("storage warm reset OK");
    }
    if (SCRATCH0 != 0)
        finish("FAIL unexpected scratch value");
    verify_all(0);
    line("storage original OK");
    reject_write(BOOT0, 8191);
    reject_write(BOOT1, 8191);
    reject_write(GPP, 7);
    reject_write(3, 0);
    verify_all(0);

    /* Use the same LBA everywhere to expose medium or partition aliases.
     * GPP CMD25 crosses from part .00 to .01 in a single SDMA transfer. */
    for (u32 part = GPP; part <= SD; ++part) {
        u32 blocks = part == GPP ? 2 : 1;
        for (u32 i = 0; i < 128 * blocks; ++i)
            BUF[i] = marker(part, 3 + i / 128, i % 128, 1);
        transfer(part, 3, blocks, 1);
    }
    verify_all(1);
    line("storage reread OK");
    SCRATCH0 = RESTARTED;
    REG(0x7000E400u) = 1 << 4; /* PMC MAIN_RST retains SCRATCH0. */
    for (;;) {}
}
