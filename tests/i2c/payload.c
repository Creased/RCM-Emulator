/* BPMP packet transfers on empty buses and two populated controllers. */
typedef unsigned int u32;
#define W(a) (*(volatile u32 *)(a))
#define I2C1 0x7000C000u
#define I2C4 0x7000C700u
#define I2C5 0x7000D000u
#define I2C6 0x7000D100u
#define UART W(0x70006040u)
#define PENDING4 (W(0x50041210u) & (1u << 24)) /* GIC SPI 120, ID 152 */
#define PENDING6 (W(0x50041208u) & (1u << 31)) /* GIC SPI 63, ID 95 */

enum {
    CNFG = 0, ADDR = 4, DATA = 0x0C, STATUS = 0x1C, TX = 0x50, RX = 0x54,
    FIFO_CTL = 0x5C, FIFO_STS = 0x60, MASK = 0x64, INT = 0x68, LOAD = 0x8C,
    SEND = 1 << 9, PACKET = 1 << 10, RX_REQ = 1, NACK = 1 << 3, DONE = 1 << 7,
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

    read_reg(I2C1, 0, 38, 0x4C, 0, 35);     /* TMP451 PCB temperature */
    read_reg(I2C5, 4, 53, 0x3C, 0x5B, 0x5B); /* MAX77620 CID3 */
    finish("i2c TMP451 and MAX77620 OK");
}
