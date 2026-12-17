/* AArch64 Linux PID 1 for the optional boot smoke test. No libc or startup
 * objects. The same built-ins handle /etc/rc and lines from the console. */
enum {
    SYS_openat = 56, SYS_close = 57, SYS_read = 63, SYS_write = 64,
    SYS_nanosleep = 101, SYS_reboot = 142, SYS_uname = 160, SYS_getpid = 172,
    AT_FDCWD = -100, EINTR = 4, LINE = 256
};

int fb_cmd(int out, int fd);
int pcm_cmd(int out);

long call6(long nr, long a, long b, long c, long d, long e, long f) {
    register long x8 __asm__("x8") = nr;
    register long x0 __asm__("x0") = a;
    register long x1 __asm__("x1") = b;
    register long x2 __asm__("x2") = c;
    register long x3 __asm__("x3") = d;
    register long x4 __asm__("x4") = e;
    register long x5 __asm__("x5") = f;
    __asm__ volatile("svc #0" : "+r"(x0)
                     : "r"(x8), "r"(x1), "r"(x2), "r"(x3), "r"(x4), "r"(x5)
                     : "memory", "cc");
    return x0;
}

static long call(long nr, long a, long b, long c, long d) {
    return call6(nr, a, b, c, d, 0, 0);
}

static int open_file(const char *path, int flags) {
    return call(SYS_openat, AT_FDCWD, (long)path, flags, 0);
}

static long read_bytes(int fd, char *p, long len) {
    long n;
    do {
        n = call(SYS_read, fd, (long)p, len, 0);
    } while (n == -EINTR);
    return n;
}

static void write_bytes(int fd, const char *p, long len) {
    while (len > 0) {
        long n = call(SYS_write, fd, (long)p, len, 0);
        if (n == -EINTR)
            continue;
        if (n <= 0)
            return;
        p += n;
        len -= n;
    }
}

void put(int fd, const char *s) {
    const char *end = s;
    while (*end) ++end;
    write_bytes(fd, s, end - s);
}

static int equal(const char *a, const char *b) {
    while (*a && *a == *b) { ++a; ++b; }
    return *a == *b;
}

static char *append(char *dst, const char *src) {
    while (*src) *dst++ = *src++;
    return dst;
}

static int uname_cmd(int out) {
    /* struct new_utsname: six 64-character fields plus terminators. */
    char u[6][65], buf[3 * 65 + 1];
    if (call(SYS_uname, (long)u, 0, 0, 0) || !equal(u[0], "Linux"))
        return -1;
    char *p = append(buf, u[0]);
    *p++ = ' ';
    p = append(p, u[2]);
    *p++ = ' ';
    p = append(p, u[4]);
    *p++ = '\n';
    write_bytes(out, buf, p - buf);
    return 0;
}

static int cat_cmd(int out, const char *path) {
    int fd = open_file(path, 0);
    if (fd < 0)
        return -1;
    char buf[LINE];
    long n;
    while ((n = read_bytes(fd, buf, sizeof(buf))) > 0)
        write_bytes(out, buf, n);
    call(SYS_close, fd, 0, 0, 0);
    return n < 0 ? -1 : 0;
}

static int command(int out, char *cmd) {
    while (*cmd == ' ' || *cmd == '\t') ++cmd;
    if (!*cmd) return 0;
    char *arg = cmd;
    while (*arg && *arg != ' ' && *arg != '\t') ++arg;
    if (*arg) *arg++ = 0;
    while (*arg == ' ' || *arg == '\t') ++arg;
    if (equal(cmd, "uname"))
        return uname_cmd(out);
    if (equal(cmd, "cat"))
        return cat_cmd(out, arg);
    if (equal(cmd, "fb")) {
        int fd = open_file("/dev/fb0", 2);
        int result = fb_cmd(out, fd);
        if (fd >= 0) call(SYS_close, fd, 0, 0, 0);
        return result;
    }
    if (equal(cmd, "pcm"))
        return pcm_cmd(out);
    if (equal(cmd, "echo")) {
        put(out, arg);
        put(out, "\n");
    } else if (equal(cmd, "help")) {
        put(out, "help | echo TEXT | uname | cat FILE | halt | exit | fb | pcm\n");
    } else if (equal(cmd, "halt") || equal(cmd, "exit")) {
        /* Exiting PID 1 would panic Linux. Request POWER_OFF instead. */
        call(SYS_reboot, 0xFEE1DEAD, 0x28121969, 0x4321FEDC, 0);
        return -1;
    } else {
        return -1;
    }
    return 0;
}

/* Return 1 for a line, 0 at EOF, -1 on read error, -2 for an overlong
 * command. Drain a long line without executing any of its fragments. */
static int read_line(int fd, char *buf) {
    unsigned n = 0;
    for (;;) {
        char c;
        long got = read_bytes(fd, &c, 1);
        if (got < 0) return -1;
        if (!got && !n) return 0;
        if (!got || c == '\n' || c == '\r') break;
        if (n < LINE) buf[n++] = c;
    }
    if (n == LINE) return -2;
    buf[n] = 0;
    return 1;
}

static int startup(int out) {
    if (call(SYS_getpid, 0, 0, 0, 0) != 1)
        return -1;
    put(out, "RCM_INIT pid=1\n");
    int fd = open_file("/etc/rc", 0);
    if (fd < 0) return -1;
    char line[LINE], log[LINE + 6];
    int status, count = 0;
    while ((status = read_line(fd, line)) == 1) {
        char *p = append(append(log, "rcm# "), line);
        *p++ = '\n';
        write_bytes(out, log, p - log);
        if (command(out, line)) break;
        ++count;
    }
    call(SYS_close, fd, 0, 0, 0);
    return !status && count == 2 ? 0 : -1;
}

__attribute__((noreturn)) void _start(void) {
    /* Boot logs go through printk even when an early console is the only
     * visible output. Interactive I/O uses the kernel's console device. */
    int console = open_file("/dev/console", 2);
    int log = open_file("/dev/kmsg", 1);
    if (log < 0) log = console;
    put(log, startup(log) ? "RCM_INIT rc FAILED\n" : "RCM_INIT rc complete\n");
    put(log, "rcm# \n");
    if (console >= 0) {
        char line[LINE];
        for (;;) {
            put(console, "rcm# ");
            int status = read_line(console, line);
            if (!status || status == -1) break;
            if (status == -2)
                put(console, "command too long\n");
            else if (command(console, line))
                put(console, "Command failed. Try help.\n");
        }
    }
    /* A headless kernel may have no tty driver. Keep PID 1 alive. */
    const long delay[2] = {3600, 0};
    for (;;) call(SYS_nanosleep, (long)delay, 0, 0, 0);
}
