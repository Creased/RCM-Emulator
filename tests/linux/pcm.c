/* Optional PID 1 command using the native arm64 ALSA ioctl ABI. The bare
 * metal cross toolchain has no Linux headers. See include/uapi/sound/asound.h. */
long call6(long nr, long a, long b, long c, long d, long e, long f);
void put(int fd, const char *s);

enum {
    SYS_fcntl = 25, SYS_ioctl = 29, SYS_mount = 40, SYS_openat = 56, SYS_close = 57,
    AT_FDCWD = -100, O_RDWR = 2, O_NONBLOCK = 0x800, F_SETFL = 4,
    EBUSY = 16, EINVAL = 22, ENOENT = 2,
    PCM_ACCESS = 0, PCM_FORMAT = 1, PCM_SUBFORMAT = 2,
    PCM_FIRST_INTERVAL = 8, PCM_CHANNELS = 10, PCM_RATE = 11,
    PCM_PERIOD_SIZE = 13, PCM_BUFFER_SIZE = 17,
    PCM_RW_INTERLEAVED = 3, PCM_S16_LE = 2, PCM_SUBFORMAT_STD = 0,
    CTL_IFACE_MIXER = 2, CTL_TYPE_BOOLEAN = 1, CTL_TYPE_ENUMERATED = 3,
    RATE = 48000, CHANNELS = 2, PERIOD = 1024, BUFFER = PERIOD * 4,
    FRAMES = PERIOD * 3
};

struct interval {
    unsigned min, max, flags;
};

struct hw_params {
    unsigned flags, masks[3][8], reserved_masks[5][8];
    struct interval intervals[12], reserved_intervals[9];
    unsigned rmask, cmask, info, msbits, rate_num, rate_den;
    unsigned long fifo_size;
    unsigned char reserved[64];
};

struct sw_params {
    int tstamp_mode;
    unsigned period_step, sleep_min;
    unsigned long avail_min, xfer_align, start_threshold, stop_threshold;
    unsigned long silence_threshold, silence_size, boundary;
    unsigned char reserved[64];
};

struct xfer {
    long result;
    const short *data;
    unsigned long frames;
};

struct ctl_id {
    unsigned numid, iface, device, subdevice;
    char name[44];
    unsigned index;
};

struct ctl_info {
    struct ctl_id id;
    unsigned type, access, count;
    int owner;
    union {
        struct {
            unsigned items, item;
            char name[64];
        } enumerated;
        unsigned long reserved[16];
    } value;
    unsigned char reserved[64];
};

struct ctl_value {
    struct ctl_id id;
    unsigned indirect;
    union {
        unsigned item[128];
        long integer[128];
    } value;
    unsigned char reserved[128];
};

_Static_assert(sizeof(struct hw_params) == 608 && sizeof(struct sw_params) == 136 &&
               sizeof(struct xfer) == 24 && sizeof(struct ctl_id) == 64 &&
               sizeof(struct ctl_info) == 272 && sizeof(struct ctl_value) == 1224,
               "arm64 ALSA ioctl layout");

#define IO(type, nr) (((unsigned)(type) << 8) | (nr))
#define IOW(type, nr, data) ((1u << 30) | ((unsigned)sizeof(data) << 16) | IO(type, nr))
#define IOWR(type, nr, data) ((3u << 30) | ((unsigned)sizeof(data) << 16) | IO(type, nr))

static long pcm_ioctl(int fd, unsigned request, void *arg) {
    return call6(SYS_ioctl, fd, request, (long)arg, 0, 0, 0);
}

static int open_rw(const char *path, int flags) {
    return call6(SYS_openat, AT_FDCWD, (long)path, O_RDWR | flags, 0, 0, 0);
}

static void close_fd(int fd) {
    call6(SYS_close, fd, 0, 0, 0, 0, 0);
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
    put(out, "RCM_PCM FAIL ");
    put(out, step);
    put(out, p);
    return -1;
}

static void clear(void *data, unsigned len) {
    volatile unsigned char *p = data;
    while (len--) *p++ = 0;
}

static long lookup_control(int ctl, struct ctl_info *info, const char *name) {
    clear(info, sizeof(*info));
    info->id.iface = CTL_IFACE_MIXER;
    for (unsigned i = 0; name[i] && i + 1 < sizeof(info->id.name); ++i)
        info->id.name[i] = name[i];
    return pcm_ioctl(ctl, IOWR('U', 0x11, *info), info);
}

/* Route the ADMAIF1 playback PCM to I2S1 through the Tegra AHUB mux. Use
 * names reported by ALSA so the enum's ordering can vary by kernel. */
static long route_audio(int ctl) {
    struct ctl_info info;
    long rc = lookup_control(ctl, &info, "I2S1 Mux");
    if (rc < 0) return rc;
    if (info.type != CTL_TYPE_ENUMERATED || info.count != 1) return -EINVAL;
    unsigned items = info.value.enumerated.items;
    for (unsigned i = 0; i < items && i < 256; ++i) {
        info.value.enumerated.item = i;
        rc = pcm_ioctl(ctl, IOWR('U', 0x11, info), &info);
        if (rc < 0) return rc;
        const char source[] = "ADMAIF1";
        unsigned j = 0;
        while (j < sizeof(source) && source[j] == info.value.enumerated.name[j]) ++j;
        if (j != sizeof(source)) continue;
        struct ctl_value value;
        clear(&value, sizeof(value));
        value.id.numid = info.id.numid;
        value.value.item[0] = i;
        return pcm_ioctl(ctl, IOWR('U', 0x13, value), &value);
    }
    return -ENOENT;
}

static int enable_speakers(int out, int ctl) {
    /* Odin routes the RT5639's SPOL/SPOR pins to x Int Spk. Connect
     * AIF1 to both stereo DACs and select the direct DAC1 speaker path. */
    static const char *const switches[] = {
        "x DAC MIXL INF1 Switch", "x DAC MIXR INF1 Switch",
        "x Stereo DAC MIXL DAC L1 Switch", "x Stereo DAC MIXR DAC R1 Switch",
        "x SPOL MIX DAC L1 Switch", "x SPOR MIX DAC R1 Switch",
        "x Speaker L Playback Switch", "x Speaker R Playback Switch",
    };
    for (unsigned i = 0; i < sizeof(switches) / sizeof(switches[0]); ++i) {
        struct ctl_info info;
        long rc = lookup_control(ctl, &info, switches[i]);
        if (rc < 0) return fail(out, switches[i], rc);
        if (info.type != CTL_TYPE_BOOLEAN || !info.count || info.count > 2)
            return fail(out, switches[i], -EINVAL);
        struct ctl_value value;
        clear(&value, sizeof(value));
        value.id.numid = info.id.numid;
        for (unsigned j = 0; j < info.count; ++j) value.value.integer[j] = 1;
        rc = pcm_ioctl(ctl, IOWR('U', 0x13, value), &value);
        if (rc < 0) return fail(out, switches[i], rc);
    }
    return 0;
}

static int open_pcm(int out) {
    static int mounted;
    if (!mounted) {
        /* Initramfs boots do not get the normal automatic devtmpfs mount. */
        static const char type[] = "devtmpfs";
        long rc = call6(SYS_mount, (long)type, (long)"/dev", (long)type, 0, 0, 0);
        if (rc < 0 && rc != -EBUSY) return fail(out, "mount devtmpfs", rc);
        mounted = 1;
    }
    char control[] = "/dev/snd/controlC0";
    char pcm[] = "/dev/snd/pcmC0D0p";
    for (unsigned card = 0; card < 8; ++card) {
        control[sizeof(control) - 2] = '0' + card;
        int ctl = open_rw(control, 0);
        if (ctl == -ENOENT) continue;
        if (ctl < 0) return fail(out, "open control", ctl);
        long rc = route_audio(ctl);
        int speakers = rc >= 0 ? enable_speakers(out, ctl) : 0;
        close_fd(ctl);
        if (rc == -ENOENT) continue;
        if (rc < 0) return fail(out, "I2S1 Mux", rc);
        if (speakers) return -1;
        pcm[sizeof(pcm) - 5] = '0' + card;
        int fd = open_rw(pcm, O_NONBLOCK);
        if (fd < 0) return fail(out, "open PCM", fd);
        return fd;
    }
    return fail(out, "find Tegra sound card", -ENOENT);
}

static void exact(struct hw_params *params, unsigned number, unsigned value) {
    struct interval *iv = &params->intervals[number - PCM_FIRST_INTERVAL];
    iv->min = iv->max = value;
    iv->flags = 1u << 2; /* integer */
}

static long configure_hw(int fd) {
    struct hw_params params;
    clear(&params, sizeof(params));
    for (unsigned i = 0; i < 12; ++i) params.intervals[i].max = ~0u;
    params.rmask = params.info = ~0u;
    params.masks[PCM_ACCESS][0] = 1u << PCM_RW_INTERLEAVED;
    params.masks[PCM_FORMAT][0] = 1u << PCM_S16_LE;
    params.masks[PCM_SUBFORMAT][0] = 1u << PCM_SUBFORMAT_STD;
    exact(&params, PCM_CHANNELS, CHANNELS);
    exact(&params, PCM_RATE, RATE);
    exact(&params, PCM_PERIOD_SIZE, PERIOD);
    exact(&params, PCM_BUFFER_SIZE, BUFFER);
    return pcm_ioctl(fd, IOWR('A', 0x11, params), &params);
}

int pcm_cmd(int out) {
    int fd = open_pcm(out);
    if (fd < 0) return -1;

    const char *step = "HW_PARAMS";
    long rc = configure_hw(fd);
    if (rc < 0) goto done;
    struct sw_params sw;
    clear(&sw, sizeof(sw));
    sw.period_step = 1;
    sw.avail_min = PERIOD;
    sw.start_threshold = BUFFER; /* fill three periods before explicit START */
    sw.stop_threshold = BUFFER;
    step = "SW_PARAMS";
    rc = pcm_ioctl(fd, IOWR('A', 0x13, sw), &sw);
    if (rc < 0) goto done;
    step = "PREPARE";
    rc = pcm_ioctl(fd, IO('A', 0x40), 0);
    if (rc < 0) goto done;

    /* Every period has distinct data, so duplicate or reordered periods
     * cannot pass the host capture check. Each channel has a different ramp. */
    /* Keep the initramfs ELF's writable load segment page-aligned. */
    static _Alignas(4096) short samples[FRAMES][CHANNELS];
    for (unsigned i = 0; i < FRAMES; ++i) {
        samples[i][0] = (int)((i * 23u) & 0x3fff) - 8192;
        samples[i][1] = 8192 - (int)((i * 17u) & 0x3fff);
    }
    struct xfer transfer = {0, &samples[0][0], FRAMES};
    step = "WRITEI_FRAMES";
    rc = pcm_ioctl(fd, IOW('A', 0x50, transfer), &transfer);
    if (rc < 0) goto done;
    if (transfer.result != FRAMES) {
        fail(out, "short WRITEI_FRAMES", transfer.result);
        close_fd(fd);
        return -1;
    }
    step = "clear O_NONBLOCK";
    rc = call6(SYS_fcntl, fd, F_SETFL, 0, 0, 0, 0);
    if (rc < 0) goto done;
    step = "START";
    rc = pcm_ioctl(fd, IO('A', 0x42), 0);
    if (rc < 0) goto done;
    put(out, "RCM_PCM started 48000 Hz stereo S16_LE\n");
    /* DRAIN waits for ALSA's periods to complete. Let the kernel's normal
     * wait timeout apply, with a wall-clock backstop in the smoke runner. */
    step = "DRAIN";
    rc = pcm_ioctl(fd, IO('A', 0x44), 0);
done:
    close_fd(fd);
    if (rc < 0) return fail(out, step, rc);
    put(out, "RCM_PCM complete\n");
    return 0;
}
