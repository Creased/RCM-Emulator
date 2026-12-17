/* Freestanding BPMP test. Drive the same rail packets as a wired driver and
 * inspect replies through UART registers only. UART-A remains the console. */
typedef unsigned char u8;
typedef unsigned int u32;

#define REG(a) (*(volatile u32 *)(a))
#define NOW REG(0x60005010u)
#define UART_A 0x70006000u
#define LEFT   0x70006200u  /* UART-C */
#define RIGHT  0x70006040u  /* UART-B */
#define RDR(u) (REG((u) + 0x14) & 1)

static void print(u32 uart, const char *s) {
    while (*s)
        REG(uart) = *s++;
}

static __attribute__((noreturn)) void stop(void) {
    /* I2C5 normal-mode write to MAX77620 ONOFFCNFG1, PWR_OFF. */
    REG(0x7000D004u) = 0x3C << 1;
    REG(0x7000D00Cu) = 0x0241;
    REG(0x7000D000u) = (1 << 1) | (1 << 9);
    for (;;) {}
}

static void check(int ok, const char *what) {
    if (!ok) {
        print(UART_A, "FAIL ");
        print(UART_A, what);
        print(UART_A, "\n");
        stop();
    }
}

static void delay(u32 us) {
    u32 start = NOW;
    while (NOW - start < us) {}
}

/* Active-low PE6 and PH6, with the respective GPIO output enables clear. */
static u32 attached(void) {
    return (REG(0x6000D130u) & 64 ? 0u : 1u) |
           (REG(0x6000D13Cu) & 64 ? 0u : 2u);
}

static void wait_rails(u32 mask) {
    u32 start = NOW;
    while (attached() != mask)
        check(NOW - start < 500000, "rail detect timeout");
}

/* Fixed host packets keep the test independent of the model's serializer.
 * The 0x92 poll and the initialization sequence follow the BDK driver. */
static const u8 wake[] = {0xA1, 0xA2, 0xA3, 0xA4};
static const u8 hello[] = {0x19,1,3,7,0, 0xA5,2,1,0x7E,0,0,0};
static const u8 info[] = {0x19,1,3,7,0, 0x91,1,0,0,0,0,0x24};
static const u8 baud[] = {0x19,1,3,15,0, 0x91,0x20,8,0,0,0xBD,0xB1,
                          0xC0,0xC6,0x2D,0,0,0,0,0};
static const u8 disconnect[] = {0x19,1,3,7,0, 0x91,0x11,0,0,0,0,0x0E};
static const u8 connect[] = {0x19,1,3,7,0, 0x91,0x10,0,0,0,0,0x3D};
static const u8 rate[] = {0x19,1,3,11,0, 0x91,0x12,4,0,0,0x12,0xA6, 15,0,0,0};
static const u8 poll[] = {0x19,1,3,8,0, 0x92,0,1,0,0,0x69,0x2D, 0x1F};

static void send(u32 port, const u8 *p, u32 count) {
    while (count--)
        REG(port) = *p++;
}

static u8 crc8(const u8 *p, u32 count) {
    u8 crc = 0;
    while (count--) {
        crc ^= *p++;
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc << 1) ^ ((crc & 128) ? 0x8D : 0);
    }
    return crc;
}

static const u8 *exchange(u32 port, const u8 *req, u32 len, u8 status) {
    static u8 rx[12 + 49];
    check(!RDR(port), "unexpected RX before request");
    send(port, req, 5 + req[3]);
    u32 start = NOW;
    for (u32 i = 0; i < 12 + len; ++i) {
        while (!RDR(port))
            check(NOW - start < 10000, "UART reply timeout");
        rx[i] = REG(port);
    }
    check(rx[0] == 0x19 && rx[1] == 0x81 && rx[2] == 3 &&
          rx[3] == 7 + len && rx[4] == 0, "reply framing");
    check(rx[5] == (req[5] == 0x91 ? 0x94 : req[5]) &&
          rx[6] == req[6] && rx[9] == status, "command or status");
    if (req[5] == 0xA5)
        check(rx[7] == 2 && rx[8] == 0x7E, "handshake");
    else {
        check(rx[7] == len && !rx[8], "payload size");
        check(rx[10] == crc8(rx + 12, len) && rx[11] == crc8(rx + 5, 6), "reply CRC");
    }
    return rx + 12;
}

static void loopback(u32 port) {
    REG(port + 0x10) = 0x10; /* MCR.LOOP */
    send(port, hello, sizeof(hello));
    for (u32 i = 0; i < sizeof(hello); ++i)
        check(RDR(port) && REG(port) == hello[i], "UART loopback");
    REG(port + 0x10) = 0;
    delay(2000);
    check(!RDR(port), "loopback reached controller");
}

static u32 xy(const u8 *p) {
    return p[0] | (p[1] << 8) | (p[2] << 16);
}

static void calibration(u32 port) {
    /* HID output 01, packet number, muted rumble, SPI read 10, LE address
     * and length. Like hwtest, omit the optional CRCs on this HID output. */
    u8 request[] = {0x19,1,3,23,0, 0x92,0,16,0,0,0,0,
                    1,0, 0,1,0x40,0x40, 0,1,0x40,0x40,
                    0x10, port == LEFT ? 0x3D : 0x46,0x60,0,0,9};
    const u8 *p = exchange(port, request, 49, 0);
    check(p[0] == 0x21 && p[13] == 0x90 && p[14] == 0x10, "SPI read ack");
    for (int i = 0; i < 5; ++i)
        check(p[15 + i] == request[23 + i], "SPI address and length");
    for (int i = 0; i < 3; ++i) {
        int centre = i == (port == LEFT ? 1 : 0);
        check(xy(p + 20 + i * 3) == (centre ? 0x800800u : 0x500500u),
              "factory stick calibration");
    }
    request[23] = 0x50;
    request[27] = 6;
    p = exchange(port, request, 49, 0);
    check(p[13] == 0x90 && xy(p + 20) == (port == LEFT ? 0xE3C300u : 0x4E45FFu),
          "factory case colour");
}

static int report(u32 port, u32 buttons, u32 x, u32 y, u32 battery) {
    const u8 *p = exchange(port, poll, 49, 0);
    check(p[0] == 0x30, "input report ID");
    check(xy(p + (port == LEFT ? 9 : 6)) == 0x800800, "opposite stick moved");
    return xy(p + 3) == buttons && (p[2] >> 5) == battery &&
           xy(p + (port == LEFT ? 6 : 9)) == (x | (y << 12));
}

static int neutral(u32 port) {
    return report(port, 0, 2048, 2048, 4);
}

static void bring_up(u32 port) {
    print(UART_A, port == LEFT ? "left handshake\n" : "right handshake\n");
    loopback(port);
    send(port, wake, sizeof(wake));
    exchange(port, hello, 0, 0);
    const u8 *p = exchange(port, info, 12, 0);
    check(p[0] == (port == LEFT ? 1 : 2), "controller type");
    exchange(port, baud, 0, 0);
    exchange(port, disconnect, 0, 0x0F);
    exchange(port, connect, 0, 0);
    exchange(port, rate, 0, 0);
    /* No status read between the due time and FCR.RX_CLR. */
    send(port, poll, sizeof(poll));
    delay(2000);
    REG(port + 8) = 3;
    check(!RDR(port), "RX clear left a due reply behind");
    /* A corrupted byte with the original CRC must not trigger a response
     * or prevent the next well-formed transfer. */
    send(port, poll, sizeof(poll) - 1);
    REG(port) = 0x1E;
    delay(2000);
    check(!RDR(port), "accepted invalid poll CRC");
    calibration(port);
    check(neutral(port), "initial input report");
    print(UART_A, port == LEFT ? "left calibrated and neutral\n" :
                                "right calibrated and neutral\n");
}

static void wait_input(int pressed) {
    u32 start = NOW;
    for (;;) {
        int left = pressed ? report(LEFT, 1 << 16, 1291, 3345, 1) : neutral(LEFT);
        int right = pressed ? report(RIGHT, 1 << 3, 2000, 2300, 3) : neutral(RIGHT);
        if (left && right)
            return;
        check(NOW - start < 400000, left ? "right input timeout" : "left input timeout");
        delay(15000);
    }
}

static void reconnect(u32 port) {
    /* Leave a whole reply unread. Unplugging must clear it without flushing
     * or resetting the other side. Do not clear the FIFO in the guest. */
    send(port, poll, sizeof(poll));
    delay(2000);
    check(RDR(port), "missing unread reply");
    wait_rails(port == LEFT ? 2 : 1);
    check(!RDR(port), "stale RX on detached rail");
    check(neutral(port == LEFT ? RIGHT : LEFT), "other rail interrupted");
    wait_rails(3);
    check(!RDR(port), "stale RX on reattach");
    send(port, poll, sizeof(poll));
    delay(2000);
    check(!RDR(port), "HID session survived detach");
    bring_up(port);
}

__attribute__((section(".text.start"), noreturn))
void _start(void) {
    REG(0x6000D110u) &= ~64u;
    REG(0x6000D11Cu) &= ~64u;
    u32 initial = attached();
    static const char *const names[] = {"none\n", "left\n", "right\n", "both\n"};
    print(UART_A, "initial ");
    print(UART_A, names[initial]);
    if (initial) {
        if (initial & 1) bring_up(LEFT);
        if (initial & 2) bring_up(RIGHT);
    } else {
        loopback(LEFT);
        loopback(RIGHT);
        print(RIGHT, "rail ready\n");
        wait_rails(1);
        bring_up(LEFT);
        wait_rails(3);
        bring_up(RIGHT);
        wait_input(1);
        print(UART_A, "both pressed, sticks and batteries changed\n");
        wait_input(0);
        print(UART_A, "both released and neutral\n");
        reconnect(LEFT);
        reconnect(RIGHT);
        wait_rails(0);
        delay(1000);
        check(RDR(RIGHT) && REG(RIGHT) == 'Z', "UART-B console RX not restored");
        print(RIGHT, "rail console restored\n");
    }
    print(UART_A, "joycon test done\n");
    stop();
}
