/* Optional PID 1 command. Use only the Linux arm64 fbdev ABI, including
 * on bare-metal cross toolchains without Linux headers or libc. */
long call6(long nr, long a, long b, long c, long d, long e, long f);
void put(int fd, const char *s);

enum {
    SYS_ioctl = 29, SYS_munmap = 215, SYS_mmap = 222,
    PROT_READ = 1, PROT_WRITE = 2, MAP_SHARED = 1,
    FBIOGET_VSCREENINFO = 0x4600, FBIOGET_FSCREENINFO = 0x4602,
    FBIOPAN_DISPLAY = 0x4606, FBIOBLANK = 0x4611, FB_BLANK_UNBLANK = 0,
    FB_TYPE_PACKED_PIXELS = 0, FB_VISUAL_TRUECOLOR = 2,
    WIDTH = 720, HEIGHT = 1280
};

struct bitfield { unsigned offset, length, msb_right; };
struct fb_var {
    unsigned xres, yres, xres_virtual, yres_virtual, xoffset, yoffset;
    unsigned bits_per_pixel, grayscale;
    struct bitfield red, green, blue, transp;
    unsigned nonstd, activate, timings_and_reserved[18];
};
struct fb_fix {
    char id[16];
    unsigned long smem_start;
    unsigned smem_len, type, type_aux, visual;
    unsigned short xpanstep, ypanstep, ywrapstep;
    unsigned line_length;
    unsigned long mmio_start;
    unsigned mmio_len, accel;
    unsigned short capabilities, reserved[2];
};
_Static_assert(sizeof(struct fb_var) == 160 && sizeof(struct fb_fix) == 80,
               "arm64 fbdev ioctl layout");

static long fb_ioctl(int fd, int request, long arg) {
    return call6(SYS_ioctl, fd, request, arg, 0, 0, 0);
}

static int fail(int out, const char *step, long value) {
    char buf[24], *p = buf + sizeof(buf);
    unsigned long n = value < 0 ? 0UL - (unsigned long)value : (unsigned long)value;
    *--p = 0;
    *--p = '\n';
    do {
        *--p = '0' + n % 10;
        n /= 10;
    } while (n);
    if (value < 0) *--p = '-';
    *--p = ' ';
    put(out, "RCM_FB FAIL ");
    put(out, step);
    put(out, p);
    return -1;
}

static int channel(struct bitfield field, unsigned offset) {
    return field.offset == offset && field.length == 8 && !field.msb_right;
}

int fb_cmd(int out, int fd) {
    if (fd < 0) return fail(out, "open", fd);
    struct fb_var v;
    struct fb_fix f;
    long rc = fb_ioctl(fd, FBIOGET_VSCREENINFO, (long)&v);
    if (rc < 0) return fail(out, "var", rc);
    rc = fb_ioctl(fd, FBIOGET_FSCREENINFO, (long)&f);
    if (rc < 0) return fail(out, "fix", rc);
    if (v.xres != WIDTH || v.xres_virtual < WIDTH) return fail(out, "width", v.xres);
    if (v.yres != HEIGHT || v.yres_virtual < HEIGHT) return fail(out, "height", v.yres);
    if (v.bits_per_pixel != 32 || v.grayscale || v.nonstd ||
        f.type != FB_TYPE_PACKED_PIXELS || f.visual != FB_VISUAL_TRUECOLOR ||
        !channel(v.red, 16) || !channel(v.green, 8) || !channel(v.blue, 0) ||
        (v.transp.length && !channel(v.transp, 24)))
        return fail(out, "format", v.bits_per_pixel);
    /* The Odin panel DT allocates 4 MiB. Tegra can allocate lazily on mmap,
     * so smem_len may still be zero at the first GET_FSCREENINFO. */
    unsigned stride = f.line_length;
    if (stride < WIDTH * 4 || (stride & 3) || stride > 0x400000 / HEIGHT)
        return fail(out, "stride", stride);
    unsigned length = stride * HEIGHT;
    if (f.smem_len && length > f.smem_len) return fail(out, "size", f.smem_len);
    long base = call6(SYS_mmap, 0, length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (base < 0) return fail(out, "mmap", base);

    const char *step = "unblank";
    rc = fb_ioctl(fd, FBIOBLANK, FB_BLANK_UNBLANK);
    if (rc >= 0) {
        for (unsigned y = 0; y < HEIGHT; ++y) {
            volatile unsigned *row = (volatile unsigned *)(base + y * stride);
            unsigned left = y < HEIGHT / 2 ? 0xffff0000 : 0xff0000ff;
            unsigned right = y < HEIGHT / 2 ? 0xff00ff00 : 0xffffffff;
            for (unsigned x = 0; x < WIDTH / 2; ++x) row[x] = left;
            for (unsigned x = WIDTH / 2; x < WIDTH; ++x) row[x] = right;
        }
        __asm__ volatile("dsb sy" ::: "memory");
        /* Tegra pan programs and synchronizes window A even at offset zero. */
        v.xoffset = v.yoffset = v.activate = 0;
        step = "pan";
        rc = fb_ioctl(fd, FBIOPAN_DISPLAY, (long)&v);
    }
    long unmap = call6(SYS_munmap, base, length, 0, 0, 0, 0);
    if (rc < 0) return fail(out, step, rc);
    if (unmap < 0) return fail(out, "munmap", unmap);
    put(out, "RCM_FB painted 720x1280\n");
    return 0;
}
