/* BPMP normal and packet transfers on empty and populated controllers. */
typedef unsigned int u32;
#define W(a) (*(volatile u32 *)(a))
#define I2C1 0x7000C000u
#define I2C3 0x7000C500u
#define I2C4 0x7000C700u
#define I2C5 0x7000D000u
#define I2C6 0x7000D100u
#define UART W(0x70006040u)
#define PENDING3 (W(0x5004120Cu) & (1u << 28)) /* GIC SPI 92, ID 124 */
#define PENDING4 (W(0x50041210u) & (1u << 24)) /* GIC SPI 120, ID 152 */
#define PENDING6 (W(0x50041208u) & (1u << 31)) /* GIC SPI 63, ID 95 */

enum {
    CNFG = 0, ADDR = 4, DATA = 0x0C, STATUS = 0x1C, TX = 0x50, RX = 0x54,
    XFER = 0x58, FIFO_CTL = 0x5C, FIFO_STS = 0x60, MASK = 0x64, INT = 0x68,
    SOURCE = 0x70, LOAD = 0x8C, SEND = 1 << 9, PACKET = 1 << 10,
    RX_REQ = 1, TX_REQ = 2, NACK = 1 << 3, ALL_DONE = 1 << 6, DONE = 1 << 7,
    DEVICE = 0x52 << 1, RESTART = 1 << 16, IE = 1 << 17, READ = 1 << 19
};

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

static void setup(u32 base, u32 triggers) {
    W(base + MASK) = 0;
    W(base + FIFO_CTL) = triggers | 3;
    CHECK(W(base + FIFO_CTL) == triggers);
    CHECK((W(base + FIFO_STS) & 0xFF) == 0x80);
    W(base + ADDR) = DEVICE;
    W(base + DATA) = 0xAB;
    W(base + CNFG) = 0x2800; /* New master FSM, one-byte normal write. */
    W(base + LOAD) = 0x25;
    CHECK(W(base + LOAD) == 0);
    W(base + CNFG) |= SEND;
    CHECK(W(base + CNFG) == 0x2800);
    CHECK(!(W(base + STATUS) & 0x100) && (W(base + STATUS) & 15));
    W(base + INT) = ~0u;
    W(base + CNFG) |= PACKET;
}

/* Linux-style protocol header with packet ID 1 and controller ID. */
static void read_reg(u32 base, u32 id, u32 spi, u32 dev, u32 reg, u32 expected) {
    u32 h0 = 0x10010 | (id << 12);
    u32 bit = 1u << (spi - 32); /* SPI 38 and 53 both use GICD_ISPENDR2. */
    W(base + CNFG) = 0x2800 | PACKET;
    W(base + FIFO_CTL) = 0xE3;
    W(base + LOAD) = 1;
    W(base + MASK) = 0;
    W(base + TX) = h0;
    W(base + TX) = 0; /* one register index, then repeated START */
    W(base + TX) = RESTART | (dev << 1);
    W(base + TX) = reg;
    CHECK(!(W(base + INT) & NACK));
    W(base + INT) = ~0u;
    W(base + TX) = h0;
    W(base + TX) = 0;
    W(base + TX) = IE | READ | (dev << 1);
    CHECK((W(base + INT) & (DONE | RX_REQ | NACK)) == (DONE | RX_REQ));
    CHECK((W(base + FIFO_STS) & 15) == 1 && !(W(0x50041208u) & bit));

    /* Late enable must deliver an already completed transaction. */
    W(base + MASK) = DONE;
    CHECK(W(0x50041208u) & bit);
    W(base + INT) = DONE;
    CHECK(!(W(base + INT) & DONE) && !(W(0x50041208u) & bit));
    W(base + MASK) = RX_REQ;
    CHECK(W(0x50041208u) & bit);
    CHECK((W(base + RX) & 255) == expected);
    CHECK(!(W(base + FIFO_STS) & 15) && !(W(base + INT) & RX_REQ));
    CHECK(!(W(0x50041208u) & bit));
    W(base + MASK) = 0;
    W(base + CNFG) = 0;
}

static void touch_header(u32 id, u32 count, u32 flags) {
    W(I2C3 + TX) = (id << 16) | (2 << 12) | 0x10;
    W(I2C3 + TX) = count - 1;
    W(I2C3 + TX) = flags | (0x49 << 1);
}

static void touchscreen(void) {
    setup(I2C3, 0);
    /* BDK-style normal write to reset the STMFTS, then a normal event read. */
    W(I2C3 + ADDR) = 0x49 << 1;
    W(I2C3 + DATA) = 0x802800B6;
    W(I2C3 + CNFG) = 0x2806 | SEND;
    CHECK(!W(I2C3 + STATUS) && W(I2C3 + CNFG) == 0x2806);
    W(I2C3 + DATA) = 0x85;
    W(I2C3 + CNFG) = 0x2800 | SEND;
    W(I2C3 + ADDR) = (0x49 << 1) | 1;
    W(I2C3 + CNFG) = 0x284E | SEND;
    CHECK(W(I2C3 + DATA) == 0x10 && W(I2C3 + DATA + 4) == 0);

    /* Interleave a second controller's NACK with a register selection. */
    W(I2C3 + CNFG) = 0x2800 | PACKET;
    W(I2C3 + MASK) = TX_REQ | DONE;
    touch_header(5, 3, RESTART);
    CHECK(PENDING3 && W(I2C3 + SOURCE) == TX_REQ);
    W(I2C4 + TX) = 0x10;
    W(I2C4 + TX) = 0;
    W(I2C4 + TX) = IE | DEVICE;
    W(I2C3 + TX) = 0x0400B6;
    CHECK(!PENDING3 && W(I2C3 + XFER) == 0x01050020);
    W(I2C4 + TX) = 0xEF;
    CHECK(PENDING4 && !W(I2C3 + INT));
    touch_header(6, 7, READ | IE);
    CHECK(PENDING3 && PENDING4 && W(I2C3 + XFER) == 0x01060060);
    CHECK(W(I2C3 + INT) == (DONE | ALL_DONE | RX_REQ));
    W(I2C3 + INT) = DONE;
    CHECK(!PENDING3 && PENDING4);
    W(I2C4 + INT) = NACK;
    W(I2C3 + MASK) = RX_REQ;
    W(I2C3 + INT) = ~0u;
    CHECK(PENDING3 && !PENDING4 && W(I2C3 + FIFO_STS) == 0x82);
    CHECK(W(I2C3 + RX) == 0x00703600 && PENDING3); /* chip ID 0x3670 */
    CHECK(W(I2C3 + RX) == 1 && !PENDING3);          /* firmware 0x0001 */

    /* A packet write queues exactly one READY event. A long read refills
     * the eight-word FIFO and completes when the last bytes fit in it. */
    W(I2C3 + MASK) = DONE;
    touch_header(7, 1, IE);
    W(I2C3 + TX) = 0xA0;
    CHECK(PENDING3);
    W(I2C3 + INT) = ~0u;
    touch_header(0, 1, RESTART);
    W(I2C3 + TX) = 0x86;
    touch_header(8, 40, IE | READ);
    CHECK(!PENDING3 && W(I2C3 + FIFO_STS) == 0x88);
    CHECK(W(I2C3 + RX) == 0x10 && !PENDING3);
    CHECK(!W(I2C3 + RX) && PENDING3);
    CHECK(W(I2C3 + XFER) == 0x01080270);
    for (u32 i = 0; i < 8; ++i)
        CHECK(!W(I2C3 + RX));
    W(I2C3 + INT) = ~0u;
    CHECK(!W(I2C3 + INT) && !PENDING3);
    W(I2C3 + MASK) = 0;
    line("i2c STMFTS normal and packet OK");
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    setup(I2C4, 0xAC);
    setup(I2C6, 0x48);
    CHECK(W(I2C4 + FIFO_CTL) == 0xAC && W(I2C6 + FIFO_CTL) == 0x48);
    CHECK(!PENDING4 && !PENDING6);
    line("i2c normal and FIFO OK");

    /* Discard a partial header and interleave two new packets. */
    W(I2C4 + TX) = 0x10;
    W(I2C4 + TX) = 3;
    W(I2C4 + FIFO_CTL) = 0xAC | 2;
    CHECK(W(I2C4 + FIFO_CTL) == 0xAC);
    W(I2C6 + MASK) = NACK;
    W(I2C4 + TX) = 0x10;
    W(I2C6 + TX) = 0x10010 | (5 << 12);
    W(I2C4 + TX) = 3; /* four bytes to read */
    W(I2C6 + TX) = 1; /* two bytes to write */
    W(I2C6 + TX) = IE | DEVICE;
    CHECK(!(W(I2C4 + INT) & NACK) && !(W(I2C6 + INT) & NACK));
    CHECK(!PENDING4 && !PENDING6);

    W(I2C4 + TX) = READ | IE | DEVICE;
    CHECK((W(I2C4 + INT) & NACK) && !PENDING4);
    CHECK((W(I2C4 + FIFO_STS) & 0xFF) == 0x80);
    W(I2C4 + MASK) = NACK;
    CHECK(PENDING4 && !PENDING6);
    W(I2C6 + TX) = 0xABCD;
    CHECK((W(I2C6 + INT) & NACK) && PENDING4 && PENDING6);
    CHECK((W(I2C6 + FIFO_STS) & 0xFF) == 0x80);
    line("i2c independent packet NACKs OK");

    W(I2C4 + INT) = 1u << 7; /* W1C of another status must leave NACK set. */
    CHECK(PENDING4);
    W(I2C4 + INT) = NACK;
    CHECK(!(W(I2C4 + INT) & NACK) && !PENDING4 && PENDING6);
    W(I2C6 + MASK) = 0;
    CHECK(!PENDING6 && (W(I2C6 + INT) & NACK));
    W(I2C6 + MASK) = NACK;
    CHECK(PENDING6);
    W(I2C6 + INT) = NACK;
    CHECK(!(W(I2C6 + INT) & NACK) && !PENDING6);
    line("i2c masking and W1C OK");

    touchscreen();
    read_reg(I2C1, 0, 38, 0x4C, 0, 35);     /* TMP451 PCB temperature */
    read_reg(I2C5, 4, 53, 0x3C, 0x5B, 0x5B); /* MAX77620 CID3 */
    finish("i2c TMP451 and MAX77620 OK");
}
