/*
 * pigeon_sdr_daemon.c — High-speed async USB 3.0 bulk Pigeon (ZV900 / Goggles 2)
 * 5.8 GHz Analog FPV SDR receiver + NTSC/PAL FM-CVBS demodulator + 640x360 ARGB
 * SHM publisher + analog.status / analog.cmd IPC.
 *
 * Claims Pigeon's free USB 3.0 SuperSpeed bulk interface 10 (ep_in 0x8b,
 * /dev/usb-ffs/bulk10 on Pigeon), drains continuous 15.36 MSPS FM_S8 streams
 * using an 8-deep async USBDEVFS URB ring so USB RX never stalls while
 * fm_cvbs_push_phase_i8() demodulates, and publishes 640x360 ARGB frames into
 * /data/local/tmp/odji/sdr-canvas.shm (for mod_g2_video0.so VIDEO0 or
 * mod_sdr_view.so).
 *
 * Build (freestanding static ARM64):
 *   clang --target=aarch64-linux-gnu -mcpu=cortex-a53 -mtune=cortex-a55 -O3 \
 *     -fno-stack-protector -ffreestanding -fno-builtin -nostdlib -static \
 *     -fuse-ld=lld -Wl,--build-id=none -Wl,-z,noseparate-code -Wl,-z,max-page-size=4096 \
 *     -Isdr -o sdr/pigeon_sdr_daemon sdr/pigeon_sdr_daemon.c sdr/fm_cvbs_demod.c
 */

#include <stdint.h>
#include <stddef.h>
#include "fm_cvbs_demod.h"
#include "canvas_shm.h"

typedef uint8_t  u8;
typedef int8_t   i8;
typedef uint32_t u32;
typedef int32_t  i32;
typedef uint64_t u64;
typedef int64_t  i64;

/* Linux aarch64 syscalls */
#define SYS_ioctl         29
#define SYS_renameat      38
#define SYS_ftruncate     46
#define SYS_openat        56
#define SYS_close         57
#define SYS_read          63
#define SYS_write         64
#define SYS_exit_group    94
#define SYS_nanosleep     101
#define SYS_clock_gettime 113
#define SYS_sched_yield   124
#define SYS_setsid        157
#define SYS_munmap        215
#define SYS_clone         220
#define SYS_mmap          222

#define AT_FDCWD (-100)
#define O_RDONLY 0
#define O_WRONLY 1
#define O_RDWR   2
#define O_CREAT  0100
#define O_TRUNC  01000
#define PROT_RW  3
#define MAP_SHARED 1
#define CLOCK_MONOTONIC 1
#define SIGCHLD  17
#define EAGAIN_  11
#define EINTR_   4

/* usbfs ioctl numbers (aarch64) */
#define USBDEVFS_SUBMITURB        0x8038550aUL
#define USBDEVFS_DISCARDURB       0x0000550bUL
#define USBDEVFS_REAPURBNDELAY    0x4008550dUL
#define USBDEVFS_CLAIMINTERFACE   0x8004550fUL
#define USBDEVFS_RELEASEINTERFACE 0x80045510UL
#define USBDEVFS_URB_TYPE_BULK    3U

struct usbdevfs_urb {
    u8   type;
    u8   endpoint;
    int  status;
    u32  flags;
    void *buffer;
    int  buffer_length;
    int  actual_length;
    int  start_frame;
    int  number_of_packets;
    int  error_count;
    u32  signr;
    void *usercontext;
};

struct timespec { i64 tv_sec; i64 tv_nsec; };

#define PIGEON_BULK_IFACE 10U   /* f10 -> ffs.bulk10 */
#define PIGEON_BULK_EP_IN 0x8bU /* Bulk IN 1024 B SuperSpeed */
#define USB_NBUFS         32U
#define USB_URB_SZ        15360U
#define USB_COAL_TARGET   61440U   /* 4 x 1 ms URB: amortize worker drain */
#define USB_COAL_BUF      122880U

static inline i64 sc1(i64 n, i64 a0) {
    register i64 x8 __asm__("x8") = n;
    register i64 x0 __asm__("x0") = a0;
    __asm__ volatile("svc #0" : "+r"(x0) : "r"(x8) : "memory");
    return x0;
}

static inline i64 sc2(i64 n, i64 a0, i64 a1) {
    register i64 x8 __asm__("x8") = n;
    register i64 x0 __asm__("x0") = a0;
    register i64 x1 __asm__("x1") = a1;
    __asm__ volatile("svc #0" : "+r"(x0) : "r"(x8), "r"(x1) : "memory");
    return x0;
}

static inline i64 sc3(i64 n, i64 a0, i64 a1, i64 a2) {
    register i64 x8 __asm__("x8") = n;
    register i64 x0 __asm__("x0") = a0;
    register i64 x1 __asm__("x1") = a1;
    register i64 x2 __asm__("x2") = a2;
    __asm__ volatile("svc #0" : "+r"(x0) : "r"(x8), "r"(x1), "r"(x2) : "memory");
    return x0;
}

static inline i64 sc4(i64 n, i64 a0, i64 a1, i64 a2, i64 a3) {
    register i64 x8 __asm__("x8") = n;
    register i64 x0 __asm__("x0") = a0;
    register i64 x1 __asm__("x1") = a1;
    register i64 x2 __asm__("x2") = a2;
    register i64 x3 __asm__("x3") = a3;
    __asm__ volatile("svc #0" : "+r"(x0) : "r"(x8), "r"(x1), "r"(x2), "r"(x3) : "memory");
    return x0;
}

static inline i64 sc5(i64 n, i64 a0, i64 a1, i64 a2, i64 a3, i64 a4) {
    register i64 x8 __asm__("x8") = n;
    register i64 x0 __asm__("x0") = a0;
    register i64 x1 __asm__("x1") = a1;
    register i64 x2 __asm__("x2") = a2;
    register i64 x3 __asm__("x3") = a3;
    register i64 x4 __asm__("x4") = a4;
    __asm__ volatile("svc #0" : "+r"(x0) : "r"(x8), "r"(x1), "r"(x2), "r"(x3), "r"(x4) : "memory");
    return x0;
}

static inline i64 sc6(i64 n, i64 a0, i64 a1, i64 a2, i64 a3, i64 a4, i64 a5) {
    register i64 x8 __asm__("x8") = n;
    register i64 x0 __asm__("x0") = a0;
    register i64 x1 __asm__("x1") = a1;
    register i64 x2 __asm__("x2") = a2;
    register i64 x3 __asm__("x3") = a3;
    register i64 x4 __asm__("x4") = a4;
    register i64 x5 __asm__("x5") = a5;
    __asm__ volatile("svc #0" : "+r"(x0) : "r"(x8), "r"(x1), "r"(x2), "r"(x3), "r"(x4), "r"(x5) : "memory");
    return x0;
}

void *memset(void *s, int c, size_t n) {
    u8 *p = (u8 *)s;
    u8 b = (u8)c;
    while (n && (((uintptr_t)p & 7U) != 0U)) { *p++ = b; n--; }
    if (n >= 8U) {
        u64 w = b;
        w |= w << 8;
        w |= w << 16;
        w |= w << 32;
        u64 *p64 = (u64 *)p;
        while (n >= 8U) { *p64++ = w; n -= 8U; }
        p = (u8 *)p64;
    }
    while (n--) *p++ = b;
    return s;
}

void *memcpy(void *dst, const void *src, size_t n) {
    u8 *d = (u8 *)dst;
    const u8 *s = (const u8 *)src;
    if ((((uintptr_t)d ^ (uintptr_t)s) & 7U) == 0U) {
        while (n && (((uintptr_t)d & 7U) != 0U)) { *d++ = *s++; n--; }
        u64 *d64 = (u64 *)d;
        const u64 *s64 = (const u64 *)s;
        while (n >= 8U) { *d64++ = *s64++; n -= 8U; }
        d = (u8 *)d64;
        s = (const u8 *)s64;
    }
    while (n--) *d++ = *s++;
    return dst;
}

static u64 xstrlen(const char *s) { u64 n = 0; while (s[n]) n++; return n; }

static int xstreq(const char *a, const char *b) {
    while (*a && *a == *b) { a++; b++; }
    return *a == '\0' && *b == '\0';
}

static char *append_str(char *dst, const char *end, const char *s) {
    while (*s && dst < end) *dst++ = *s++;
    return dst;
}

static char *append_u32(char *dst, const char *end, u32 v) {
    char tmp[12];
    int t = 0;
    if (v == 0) {
        if (dst < end) *dst++ = '0';
        return dst;
    }
    while (v > 0) { tmp[t++] = (char)('0' + (v % 10U)); v /= 10U; }
    while (t > 0 && dst < end) *dst++ = tmp[--t];
    return dst;
}

static char *append_i32(char *dst, const char *end, i32 v) {
    if (v < 0) {
        if (dst < end) *dst++ = '-';
        return append_u32(dst, end, (u32)(-v));
    }
    return append_u32(dst, end, (u32)v);
}

static void log_str(const char *s) { sc3(SYS_write, 2, (i64)s, (i64)xstrlen(s)); }

static void log_u32(u32 v) {
    char b[16];
    char *e = append_u32(b, b + sizeof(b), v);
    sc3(SYS_write, 2, (i64)b, (i64)(e - b));
}

static u32 parse_u32(const char *s) {
    u32 v = 0;
    while (*s >= '0' && *s <= '9') v = v * 10U + (u32)(*s++ - '0');
    return v;
}

static const char *find_substr(const char *hay, const char *needle) {
    u64 nlen = xstrlen(needle);
    if (nlen == 0) return hay;
    for (const char *p = hay; *p; p++) {
        u64 i = 0;
        while (i < nlen && p[i] == needle[i]) i++;
        if (i == nlen) return p;
    }
    return NULL;
}

/* Whole-line command match: "goodhold on" must not match the "hold on"
 * substring inside it. */
static const char *find_cmd(const char *buf, const char *cmd) {
    u64 nlen = xstrlen(cmd);
    const char *p = buf;
    while ((p = find_substr(p, cmd)) != NULL) {
        int before = (p == buf) || p[-1] == '\n' || p[-1] == '\r';
        int after = (p[nlen] == '\0' || p[nlen] == '\n' || p[nlen] == '\r' ||
                     p[nlen] == ' ' || p[nlen] == '\t');
        if (before && after) return p;
        p += nlen;
    }
    return NULL;
}

static void path_join(char *out, u32 cap, const char *dir, const char *name) {
    char *p = out, *end = out + cap - 1U;
    p = append_str(p, end, dir);
    if (p > out && p[-1] != '/' && p < end) *p++ = '/';
    p = append_str(p, end, name);
    *p = '\0';
}

static const char *pq_mode_str(cvbs_pq_mode_t m) {
    if (m == CVBS_PQ_SHARP) return "sharp";
    if (m == CVBS_PQ_RESCUE) return "rescue";
    return "auto";
}

/* Low 32 bits of CLOCK_MONOTONIC in microseconds (same unit as the
 * canvas_shm ready_us field and mod_sdr_view cadence). */
static u32 mono_us(void) {
    struct timespec ts = {0, 0};
    sc2(SYS_clock_gettime, CLOCK_MONOTONIC, (i64)&ts);
    return (u32)((u64)ts.tv_sec * 1000000ULL + (u64)ts.tv_nsec / 1000ULL);
}

static u32 g_min_rows = 180U; /* analog.cmd "rows N" overrides (AMT partial fields) */
/* G2 SEARCH AGC cycles through weak/clipped gain states about once per
 * second.  Only publish full fields whose measured post-PQ SNR clears the
 * threshold; otherwise keep the last good canvas so the display holds a clean
 * image instead of flashing noise/tearing.  Runtime controls in analog.cmd:
 *   goodhold off|on   disable/enable the gate (default on)
 *   goodsnr N         minimum pq_snr_db (default 22)
 *   goodtimeout MS    publish even a bad field after MS without a good one
 *                     (default 3000; 0 = hold forever)
 */
static u32 g_good_gate = 1U;
static i32 g_good_min_pq_snr = 22;
static u32 g_good_hold_ms = 3000U;
static u32 g_good_last_pub_us;
static u32 g_good_dropped;

static int demod_quality_good(const fm_cvbs_demod_t *d) {
    if (!d->hsync_locked || d->rows_last_field < g_min_rows) return 0;
    if (!g_good_gate) return 1;
    /* --pq sharp skips the sync-tip noise meter, so pq_snr_db stays 0: the
     * gate would withhold every field, and its timeout never starts because
     * it counts from the last publication.  No measurement, no gate. */
    if (d->pq_mode == CVBS_PQ_SHARP) return 1;
    return d->pq_snr_db >= (float)g_good_min_pq_snr;
}

static int demod_should_publish(const fm_cvbs_demod_t *d, u32 now_us) {
    if (!d->hsync_locked || d->rows_last_field < g_min_rows) return 0;
    /* Hard geometry gate: only publish a field whose detected line count and
     * produced active rows match a complete standard field.  A missed V-sync
     * gives a multi-field span (e.g. 417-494 lines), while a sender chunk gap
     * gives a shortened field (231-233 lines / 210-213 rows).  Publishing
     * either flashes a vertically rolled frame or a black bottom/top band;
     * hold the previous good field instead. */
    {
        int pal = (d->detected_std == CVBS_STD_PAL);
        int sl = pal ? 312 : 262;
        int out_h = pal ? 288 : 240;
        if (d->lines_last_field < sl - 6 || d->lines_last_field > sl + 6)
            return 0;
        /* More than one deletion in the field, or a field that started on an
         * unexplained V-sync deficit: its row placement is not known. */
        if (d->gap_events_last > 1u) return 0;
        if (d->gap_events_last == 1u) {
            /* One bounded mid-field gap was placed and its hole filled from
             * same-parity history: allow only the missing decoded rows, with
             * the remainder present as repaired rows (fail closed otherwise). */
            int covered = (int)d->rows_last_field + (int)d->rows_interp +
                          (int)d->rows_blank;
            if (d->rows_last_field < out_h - 44) return 0;
            if (d->rows_interp > 40u) return 0;
            if (covered < out_h - 4) return 0;
        } else if (d->rows_last_field < out_h - 4) {
            return 0;
        }
    }
    if (demod_quality_good(d)) return 1;
    if (g_good_gate && g_good_hold_ms && g_good_last_pub_us &&
        (u32)(now_us - g_good_last_pub_us) >= g_good_hold_ms * 1000U)
        return 1;
    return 0;
}

static void write_status_file(const char *dir, u32 freq_mhz, cvbs_std_t std,
                              u32 fps, u32 kbps, int color, u32 rows,
                              i32 snr_db, int locked, u32 published, u32 epoch,
                              u32 lock_duty_pct,
                              const fm_cvbs_demod_t *demod) {
    char path[256], tmp[256], buf[512];
    path_join(path, sizeof(path), dir, "analog.status");
    path_join(tmp, sizeof(tmp), dir, "analog.status.tmp");
    const char *std_s = (std == CVBS_STD_NTSC) ? "ntsc" : (std == CVBS_STD_PAL) ? "pal" : "auto";
    char *p = buf, *end = buf + sizeof(buf) - 1U;
    p = append_str(p, end, "mode=ANALOG\ndie=pigeon\nfreq_mhz=");
    p = append_u32(p, end, freq_mhz);
    p = append_str(p, end, "\nstd=");
    p = append_str(p, end, std_s);
    p = append_str(p, end, "\nfps=");
    p = append_u32(p, end, fps);
    p = append_str(p, end, "\nmbps=");
    p = append_u32(p, end, kbps / 1000U);
    p = append_str(p, end, ".");
    p = append_u32(p, end, (kbps % 1000U) / 100U);
    p = append_str(p, end, "\ncolor=");
    p = append_u32(p, end, (u32)(color ? 1 : 0));
    p = append_str(p, end, "\nrows=");
    p = append_u32(p, end, rows);
    p = append_str(p, end, "\nsnr_db=");
    p = append_i32(p, end, snr_db);
    p = append_str(p, end, "\nlocked=");
    p = append_u32(p, end, (u32)(locked ? 1 : 0));
    p = append_str(p, end, "\npq=");
    p = append_str(p, end, pq_mode_str(demod->pq_mode));
    p = append_str(p, end, "\npq_level=");
    p = append_u32(p, end, (u32)demod->pq_level);
    p = append_str(p, end, "\npq_snr_db=");
    p = append_i32(p, end, (i32)demod->pq_snr_db);
    p = append_str(p, end, "\npq_clicks=");
    p = append_u32(p, end, demod->pq_last_clicks);
    p = append_str(p, end, "\nfields=");
    p = append_u32(p, end, demod->frames_completed);
    p = append_str(p, end, "\npublished=");
    p = append_u32(p, end, published);
    p = append_str(p, end, "\nrows_interp=");
    p = append_u32(p, end, demod->rows_interp);
    p = append_str(p, end, "\nrows_held=");
    p = append_u32(p, end, demod->rows_held);
    p = append_str(p, end, "\nepoch=");
    p = append_u32(p, end, epoch);
    p = append_str(p, end, "\nlock_duty_pct=");
    p = append_u32(p, end, lock_duty_pct);
    p = append_str(p, end, "\ngood_gate=");
    p = append_u32(p, end, g_good_gate);
    p = append_str(p, end, "\ngood_snr=");
    p = append_i32(p, end, g_good_min_pq_snr);
    p = append_str(p, end, "\ngood_dropped=");
    p = append_u32(p, end, g_good_dropped);
    p = append_str(p, end, "\n");
    *p = '\0';

    int fd = (int)sc4(SYS_openat, AT_FDCWD, (i64)tmp, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd >= 0) {
        sc3(SYS_write, fd, (i64)buf, (i64)(p - buf));
        sc1(SYS_close, fd);
        sc4(SYS_renameat, AT_FDCWD, (i64)tmp, AT_FDCWD, (i64)path);
    }
}

static void write_nf_req(const char *dir, u32 freq_mhz) {
    if (freq_mhz < 5470U || freq_mhz > 5969U) return;
    u32 nf = 2284U + (freq_mhz - 5470U);
    char path[256], buf[32];
    path_join(path, sizeof(path), dir, "pigeon_nf.req");
    char *p = append_u32(buf, buf + sizeof(buf) - 2U, nf);
    *p++ = '\n';
    int fd = (int)sc4(SYS_openat, AT_FDCWD, (i64)path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd >= 0) {
        sc3(SYS_write, fd, (i64)buf, (i64)(p - buf));
        sc1(SYS_close, fd);
    }
}

static void poll_cmd_file(const char *dir, fm_cvbs_demod_t *demod, u32 *freq_mhz, int *stop_req) {
    char path[256], buf[256];
    path_join(path, sizeof(path), dir, "analog.cmd");
    int fd = (int)sc4(SYS_openat, AT_FDCWD, (i64)path, O_RDWR, 0);
    if (fd < 0) return;
    i64 n = sc3(SYS_read, fd, (i64)buf, (i64)(sizeof(buf) - 1U));
    if (n > 0) {
        sc2(SYS_ftruncate, fd, 0);
    }
    sc1(SYS_close, fd);
    if (n <= 0) return;
    buf[n] = '\0';

    const char *fp = find_substr(buf, "freq ");
    if (fp) {
        u32 f = parse_u32(fp + 5);
        if (f >= 5470U && f <= 5969U && f != *freq_mhz) {
            *freq_mhz = f;
            write_nf_req(dir, f);
            log_str("[pigeon_sdr] cmd freq="); log_u32(f); log_str("\n");
        }
    }
    if (find_substr(buf, "std ntsc")) {
        fm_cvbs_set_std(demod, CVBS_STD_NTSC);
    } else if (find_substr(buf, "std pal")) {
        fm_cvbs_set_std(demod, CVBS_STD_PAL);
    } else if (find_substr(buf, "std auto")) {
        fm_cvbs_set_std(demod, CVBS_STD_AUTO);
    }
    const char *rp = find_substr(buf, "rows ");
    if (rp) {
        u32 r = parse_u32(rp + 5);
        if (r >= 32U && r <= 240U) g_min_rows = r;
        log_str("[pigeon_sdr] cmd rows>="); log_u32(g_min_rows); log_str("\n");
    }
    if (find_substr(buf, "pq auto")) {
        fm_cvbs_set_pq_mode(demod, CVBS_PQ_AUTO);
        log_str("[pigeon_sdr] cmd pq=auto\n");
    } else if (find_substr(buf, "pq sharp")) {
        fm_cvbs_set_pq_mode(demod, CVBS_PQ_SHARP);
        log_str("[pigeon_sdr] cmd pq=sharp\n");
    } else if (find_substr(buf, "pq rescue")) {
        fm_cvbs_set_pq_mode(demod, CVBS_PQ_RESCUE);
        log_str("[pigeon_sdr] cmd pq=rescue\n");
    }
    const char *cp = find_substr(buf, "chroma ");
    if (cp) {
        u32 pct = parse_u32(cp + 7);
        fm_cvbs_set_chroma_pct(demod, pct);
        log_str("[pigeon_sdr] cmd chroma="); log_u32(pct); log_str("\n");
    }
    if (find_substr(buf, "deemph off")) {
        fm_cvbs_set_deemph(demod, CVBS_DEEMPH_OFF);
        log_str("[pigeon_sdr] cmd deemph=off\n");
    } else if (find_substr(buf, "deemph ntsc")) {
        fm_cvbs_set_deemph(demod, CVBS_DEEMPH_NTSC);
        log_str("[pigeon_sdr] cmd deemph=ntsc\n");
    } else if (find_substr(buf, "deemph pal")) {
        fm_cvbs_set_deemph(demod, CVBS_DEEMPH_PAL);
        log_str("[pigeon_sdr] cmd deemph=pal\n");
    } else if (find_substr(buf, "deemph auto")) {
        fm_cvbs_set_deemph(demod, CVBS_DEEMPH_AUTO);
        log_str("[pigeon_sdr] cmd deemph=auto\n");
    }
    if (find_substr(buf, "despiker off")) {
        fm_cvbs_set_despiker(demod, CVBS_DESPIKER_OFF);
        log_str("[pigeon_sdr] cmd despiker=off\n");
    } else if (find_substr(buf, "despiker legacy")) {
        fm_cvbs_set_despiker(demod, CVBS_DESPIKER_LEGACY);
        log_str("[pigeon_sdr] cmd despiker=legacy\n");
    } else if (find_substr(buf, "despiker neighbor")) {
        fm_cvbs_set_despiker(demod, CVBS_DESPIKER_NEIGHBOR);
        log_str("[pigeon_sdr] cmd despiker=neighbor\n");
    } else if (find_substr(buf, "despiker impulse")) {
        fm_cvbs_set_despiker(demod, CVBS_DESPIKER_IMPULSE);
        log_str("[pigeon_sdr] cmd despiker=impulse\n");
    }
    if (find_substr(buf, "vbi off")) {
        fm_cvbs_set_vbi_blank(demod, 0);
        log_str("[pigeon_sdr] cmd vbi=off\n");
    } else if (find_substr(buf, "vbi on")) {
        fm_cvbs_set_vbi_blank(demod, 1);
        log_str("[pigeon_sdr] cmd vbi=on\n");
    }
    if (find_substr(buf, "temporal off")) {
        fm_cvbs_set_temporal(demod, 0);
        log_str("[pigeon_sdr] cmd temporal=off\n");
    } else if (find_substr(buf, "temporal on")) {
        fm_cvbs_set_temporal(demod, 1);
        log_str("[pigeon_sdr] cmd temporal=on\n");
    }
    if (find_cmd(buf, "hold off")) {
        fm_cvbs_set_hold_lost(demod, 0);
        log_str("[pigeon_sdr] cmd hold=off\n");
    } else if (find_cmd(buf, "hold on")) {
        fm_cvbs_set_hold_lost(demod, 1);
        log_str("[pigeon_sdr] cmd hold=on\n");
    }
    if (find_cmd(buf, "goodhold off")) {
        g_good_gate = 0U;
        log_str("[pigeon_sdr] cmd goodhold=off\n");
    } else if (find_cmd(buf, "goodhold on")) {
        g_good_gate = 1U;
        log_str("[pigeon_sdr] cmd goodhold=on\n");
    }
    if (find_cmd(buf, "gaprepair off")) {
        fm_cvbs_set_gap_repair(demod, 0);
        log_str("[pigeon_sdr] cmd gaprepair=off\n");
    } else if (find_cmd(buf, "gaprepair on")) {
        fm_cvbs_set_gap_repair(demod, 1);
        log_str("[pigeon_sdr] cmd gaprepair=on\n");
    }
    const char *gp = find_substr(buf, "goodsnr ");
    if (gp) {
        i32 v = (i32)parse_u32(gp + 8);
        if (v >= 0 && v <= 60) g_good_min_pq_snr = v;
        log_str("[pigeon_sdr] cmd goodsnr>="); log_u32((u32)g_good_min_pq_snr); log_str("\n");
    }
    const char *tp = find_substr(buf, "goodtimeout ");
    if (tp) {
        u32 v = parse_u32(tp + 12);
        if (v <= 60000U) g_good_hold_ms = v;
        log_str("[pigeon_sdr] cmd goodtimeout="); log_u32(g_good_hold_ms); log_str("\n");
    }
    if (find_substr(buf, "stop")) {
        *stop_req = 1;
    }
}

static void render_unlocked_snow(u32 *dst, const i8 *phase, u32 n_samps, u32 tick) {
    if (n_samps < 256U) return;
    u32 idx = (tick * 131U) % n_samps;
    u32 stride = 7U;
    for (u32 p = 0; p < ODJI_CANVAS_PIXELS; p++) {
        i32 s = (i32)phase[idx];
        i32 y = 96 + (s / 2);
        if (y < 12) y = 12; else if (y > 220) y = 220;
        u32 g = (u32)y;
        dst[p] = 0xFF000000U | (g << 16) | (g << 8) | g;
        idx += stride;
        if (idx >= n_samps) idx -= n_samps;
    }
}

static fm_cvbs_demod_t g_demod;
/* Two-field ARGB history for the motion-adaptive temporal filter / lost-line
 * hold (same-parity previous frame).  Static because the freestanding daemon
 * has no heap. */
static u32 g_temporal_prev[2 * CVBS_OUT_H_MAX * CVBS_OUT_W];
static u32 g_canvas_px[ODJI_CANVAS_PIXELS];
static u8  g_urb_buf[USB_NBUFS][USB_URB_SZ] __attribute__((aligned(4096)));
static u8  g_coal_buf[USB_COAL_BUF] __attribute__((aligned(4096)));
static struct usbdevfs_urb g_urbs[USB_NBUFS];
static u8  g_urb_state[USB_NBUFS];  /* 0=free, 1=inflight, 2=done */
static u32 g_urb_seq[USB_NBUFS];
static u32 g_urb_actual[USB_NBUFS];

static int submit_urb(int ufd, u32 slot, u32 seq) {
    struct usbdevfs_urb *u = &g_urbs[slot];
    memset(u, 0, sizeof(*u));
    u->type = USBDEVFS_URB_TYPE_BULK;
    u->endpoint = PIGEON_BULK_EP_IN;
    u->buffer = g_urb_buf[slot];
    u->buffer_length = (int)USB_URB_SZ;
    u->usercontext = (void *)(u64)slot;
    g_urb_seq[slot] = seq;
    g_urb_actual[slot] = 0U;
    if (sc3(SYS_ioctl, ufd, (i64)USBDEVFS_SUBMITURB, (i64)u) < 0) return -1;
    g_urb_state[slot] = 1U;
    return 0;
}

static void xdup3(int oldfd, int newfd) {
    register i64 x8 __asm__("x8") = 24;
    register i64 x0 __asm__("x0") = oldfd;
    register i64 x1 __asm__("x1") = newfd;
    register i64 x2 __asm__("x2") = 0;
    __asm__ volatile("svc #0" : "+r"(x0) : "r"(x8), "r"(x1), "r"(x2) : "memory");
}

static void daemonize_self(const char *log_path) {
    i64 pid = sc5(SYS_clone, SIGCHLD, 0, 0, 0, 0);
    if (pid < 0) return;
    if (pid > 0) sc1(SYS_exit_group, 0);
    sc1(SYS_setsid, 0);
    int nfd = (int)sc4(SYS_openat, AT_FDCWD, (i64)"/dev/null", O_RDWR, 0);
    if (nfd >= 0) {
        xdup3(nfd, 0);
        xdup3(nfd, 1);
        if (nfd > 2) sc1(SYS_close, nfd);
    }
    int lfd = (int)sc4(SYS_openat, AT_FDCWD, (i64)log_path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (lfd >= 0) {
        xdup3(lfd, 2);
        if (lfd > 2) sc1(SYS_close, lfd);
    }
}

#include "pigeon_raw_path.h"

static u8  g_bench_buf[USB_URB_SZ] __attribute__((aligned(4096)));
static odji_canvas_shm_t g_bench_shm;

static int run_bench_stdin(u32 freq_mhz, u32 sample_rate, int enable_color, cvbs_std_t std,
                           cvbs_pq_mode_t pq_mode, u32 chroma_pct, int ntsc_setup,
                           cvbs_deemph_t deemph_mode, cvbs_despiker_t despiker_mode) {
    fm_cvbs_init(&g_demod, sample_rate, enable_color);
    fm_cvbs_set_std(&g_demod, std);
    fm_cvbs_set_pq_mode(&g_demod, pq_mode);
    fm_cvbs_set_chroma_pct(&g_demod, chroma_pct);
    fm_cvbs_set_deemph(&g_demod, deemph_mode);
    fm_cvbs_set_despiker(&g_demod, despiker_mode);
    fm_cvbs_set_ntsc_setup(&g_demod, ntsc_setup);
    fm_cvbs_set_gap_repair(&g_demod, 1);
#ifdef ODJI_CVBS_WORKER
    int worker_ok = cvbs_start_worker();
    log_str("[pigeon_sdr] bench-stdin worker=");
    log_u32((u32)(worker_ok ? 1 : 0));
    log_str("\n");
#endif
    struct timespec t0 = {0, 0}, t1 = {0, 0};
    sc2(SYS_clock_gettime, CLOCK_MONOTONIC, (i64)&t0);
    u32 demod_seq = 1U, pub_frames = 0U, last_completed = 0U;
    u32 field_epoch = mono_us() | 1U;
    u64 total_bytes = 0U;
    for (;;) {
        i64 n = sc3(SYS_read, 0, (i64)g_bench_buf, (i64)USB_URB_SZ);
        if (n < 0) {
            if (n == -EINTR_) continue;
            break;
        }
        if (n == 0) break;
        total_bytes += (u64)n;
        fm_cvbs_push_phase_i8(&g_demod, (const i8 *)g_bench_buf, (u32)n, demod_seq++);
        if (g_demod.frames_completed != last_completed) {
            last_completed = g_demod.frames_completed;
            if (g_demod.hsync_locked && g_demod.rows_last_field >= g_min_rows) {
                fm_cvbs_blit_640x360(&g_demod, g_canvas_px, ODJI_CANVAS_W);
                odji_canvas_shm_publish_field(&g_bench_shm, 1U, freq_mhz,
                                              (odji_i32)g_demod.est_snr_db, 0U,
                                              g_demod.color_locked ? 100U : 80U,
                                              g_canvas_px, g_demod.frames_completed,
                                              mono_us(), field_epoch);
                pub_frames++;
            }
        }
    }
    sc2(SYS_clock_gettime, CLOCK_MONOTONIC, (i64)&t1);
    i64 dt_ns = (t1.tv_sec - t0.tv_sec) * 1000000000LL + (t1.tv_nsec - t0.tv_nsec);
    u32 dt_ms = (dt_ns > 1000000LL) ? (u32)(dt_ns / 1000000LL) : 1U;
    u32 fps = (pub_frames * 1000U) / dt_ms;
    log_str("[pigeon_sdr] fields="); log_u32(g_demod.frames_completed);
    log_str(" pub="); log_u32(pub_frames);
    log_str(" color="); log_u32((u32)(g_demod.color_locked ? 1 : 0));
    log_str(" rows="); log_u32(g_demod.rows_last_field);
    log_str(" lock="); log_u32((u32)(g_demod.hsync_locked ? 1 : 0));
    log_str(" pq="); log_str(pq_mode_str(g_demod.pq_mode));
    log_str(" pq_lvl="); log_u32((u32)g_demod.pq_level);
    log_str(" pq_snr="); {
        char tb[16]; char *te = append_i32(tb, tb + sizeof(tb), (i32)g_demod.pq_snr_db);
        sc3(SYS_write, 2, (i64)tb, (i64)(te - tb));
    }
    log_str(" bytes="); log_u32((u32)total_bytes);
    log_str(" ms="); log_u32(dt_ms);
    log_str(" fps="); log_u32(fps);
    log_str("\n");
    return (pub_frames > 0U && g_demod.hsync_locked) ? 0 : 1;
}

int c_main(int argc, char **argv) {
    const char *usb_path = NULL;
    const char *odji_dir = ".";
    u32 freq_mhz = 5804U;
    u32 bench_sec = 0U;
    int do_daemon = 0;
    int bench_stdin = 0;
    u32 sample_rate = 15360000U;
    int enable_color = 1;
    int force_color = 0;
    int raw_iq8 = 0;
    int phase_i8 = 0;
    u32 raw_strip_bands = 0U; /* full-frame default; strips are opt-in */
    int ntsc_setup = 0;
    u32 chroma_pct = 100U;
    cvbs_pq_mode_t pq_mode = CVBS_PQ_AUTO;
    cvbs_std_t std = CVBS_STD_AUTO;
    cvbs_deemph_t deemph_mode = CVBS_DEEMPH_AUTO;
    cvbs_despiker_t despiker_mode = CVBS_DESPIKER_NEIGHBOR;

    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (xstreq(a, "-d") || xstreq(a, "--daemon")) {
            do_daemon = 1;
        } else if (xstreq(a, "--raw-iq8")) {
            raw_iq8 = 1;
        } else if (xstreq(a, "--phase-i8") || xstreq(a, "--phase-stream")) {
            phase_i8 = 1;
        } else if (xstreq(a, "--no-strips")) {
            raw_strip_bands = 0U;
        } else if (xstreq(a, "--strips") && i + 1 < argc) {
            raw_strip_bands = parse_u32(argv[++i]);
            if (raw_strip_bands < 4U) raw_strip_bands = 0U;
            if (raw_strip_bands > 8U) raw_strip_bands = 8U;
        } else if (xstreq(a, "--bench-stdin")) {
            bench_stdin = 1;
        } else if (xstreq(a, "--ntsc")) {
            std = CVBS_STD_NTSC;
        } else if (xstreq(a, "--pal")) {
            std = CVBS_STD_PAL;
        } else if (xstreq(a, "--auto")) {
            std = CVBS_STD_AUTO;
        } else if (xstreq(a, "--7m68")) {
            sample_rate = 7680000U;
            enable_color = 0;
        } else if (xstreq(a, "--color")) {
            force_color = 1;
        } else if (xstreq(a, "--ntsc-setup")) {
            ntsc_setup = 1;
        } else if (xstreq(a, "--pq") && i + 1 < argc) {
            const char *m = argv[++i];
            if (xstreq(m, "sharp")) pq_mode = CVBS_PQ_SHARP;
            else if (xstreq(m, "rescue")) pq_mode = CVBS_PQ_RESCUE;
            else pq_mode = CVBS_PQ_AUTO;
        } else if (xstreq(a, "--chroma") && i + 1 < argc) {
            chroma_pct = parse_u32(argv[++i]);
        } else if (xstreq(a, "--deemph") && i + 1 < argc) {
            const char *m = argv[++i];
            if (xstreq(m, "off")) deemph_mode = CVBS_DEEMPH_OFF;
            else if (xstreq(m, "ntsc")) deemph_mode = CVBS_DEEMPH_NTSC;
            else if (xstreq(m, "pal")) deemph_mode = CVBS_DEEMPH_PAL;
            else deemph_mode = CVBS_DEEMPH_AUTO;
        } else if (xstreq(a, "--despiker") && i + 1 < argc) {
            const char *m = argv[++i];
            if (xstreq(m, "off")) despiker_mode = CVBS_DESPIKER_OFF;
            else if (xstreq(m, "legacy")) despiker_mode = CVBS_DESPIKER_LEGACY;
            else if (xstreq(m, "impulse")) despiker_mode = CVBS_DESPIKER_IMPULSE;
            else despiker_mode = CVBS_DESPIKER_NEIGHBOR;
        } else if (xstreq(a, "--freq") && i + 1 < argc) {
            freq_mhz = parse_u32(argv[++i]);
        } else if (xstreq(a, "--bench") && i + 1 < argc) {
            bench_sec = parse_u32(argv[++i]);
        } else if (xstreq(a, "--dir") && i + 1 < argc) {
            odji_dir = argv[++i];
        } else if (!usb_path && a[0] == '/') {
            usb_path = a;
        } else if (usb_path && a[0] >= '0' && a[0] <= '9') {
            u32 v = parse_u32(a);
            if (v >= 5470U && v <= 5969U) freq_mhz = v;
        }
    }
    if (force_color) enable_color = 1;

    if (bench_stdin) {
        return run_bench_stdin(freq_mhz, sample_rate, enable_color, std, pq_mode, chroma_pct,
                               ntsc_setup, deemph_mode, despiker_mode);
    }

    if (!usb_path) {
        log_str("usage: pigeon_sdr_daemon [-d] [--ntsc|--pal|--auto] [--7m68] [--color] [--pq auto|sharp|rescue] [--chroma pct] [--deemph off|ntsc|pal|auto] [--despiker off|legacy|neighbor|impulse] [--ntsc-setup] [--raw-iq8|--phase-i8] [--strips 4|6|8|0] [--freq MHz] [--bench sec|--bench-stdin] [--dir path] <usb_devnode>\n");
        return 1;
    }

    if (do_daemon) {
        char logp[256];
        path_join(logp, sizeof(logp), odji_dir, "pigeon-daemon.log");
        daemonize_self(logp);
    }
    {
        /* A previous --stop leaves "stop" in analog.cmd; clear stale commands
         * so a fresh launcher start is not stopped by the previous session. */
        char cmdp[256];
        path_join(cmdp, sizeof(cmdp), odji_dir, "analog.cmd");
        int cfd = (int)sc4(SYS_openat, AT_FDCWD, (i64)cmdp,
                           O_WRONLY | O_CREAT | O_TRUNC, 0666);
        if (cfd >= 0) sc1(SYS_close, cfd);
    }

    if (raw_iq8 || phase_i8) {
        if (!usb_path) {
            log_str("usage: --raw-iq8/--phase-i8 requires <usb_devnode>\n");
            return 1;
        }
        if (raw_iq8 && phase_i8) {
            log_str("usage: --raw-iq8 and --phase-i8 are mutually exclusive\n");
            return 1;
        }
        return run_raw_daemon(usb_path, odji_dir, freq_mhz, bench_sec, std,
                              pq_mode, chroma_pct, deemph_mode, despiker_mode,
                              ntsc_setup, raw_strip_bands,
                              phase_i8, sample_rate, enable_color);
    }

#ifdef ODJI_CVBS_WORKER
    int worker_ok = cvbs_start_worker();
    log_str("[pigeon_sdr] neon_worker=");
    log_u32((u32)(worker_ok ? 1 : 0));
    log_str("\n");
#endif

    char shmp[256];
    path_join(shmp, sizeof(shmp), odji_dir, "sdr-canvas.shm");
    int shm_fd = (int)sc4(SYS_openat, AT_FDCWD, (i64)shmp, O_RDWR | O_CREAT, 0666);
    if (shm_fd < 0) { log_str("open sdr-canvas.shm failed\n"); return 2; }
    sc2(SYS_ftruncate, shm_fd, (i64)sizeof(odji_canvas_shm_t));
    i64 shm_map = sc6(SYS_mmap, 0, (i64)sizeof(odji_canvas_shm_t),
                      PROT_RW, MAP_SHARED, shm_fd, 0);
    if (shm_map < 0 && shm_map > -4096) { log_str("mmap sdr-canvas.shm failed\n"); return 3; }
    volatile odji_canvas_shm_t *shm = (volatile odji_canvas_shm_t *)shm_map;

    fm_cvbs_init(&g_demod, sample_rate, enable_color);
    fm_cvbs_set_std(&g_demod, std);
    fm_cvbs_set_pq_mode(&g_demod, pq_mode);
    fm_cvbs_set_chroma_pct(&g_demod, chroma_pct);
    fm_cvbs_set_deemph(&g_demod, deemph_mode);
    fm_cvbs_set_despiker(&g_demod, despiker_mode);
    fm_cvbs_set_ntsc_setup(&g_demod, ntsc_setup);
    fm_cvbs_set_gap_repair(&g_demod, 1);
    fm_cvbs_temporal_attach(&g_demod, g_temporal_prev, 0);
    log_str("[pigeon_sdr] temporal=off hold=off\n");

    int ufd = (int)sc4(SYS_openat, AT_FDCWD, (i64)usb_path, O_RDWR, 0);
    if (ufd < 0) { log_str("open usb devnode failed\n"); return 4; }
    u32 iface = PIGEON_BULK_IFACE;
    if (sc3(SYS_ioctl, ufd, (i64)USBDEVFS_CLAIMINTERFACE, (i64)&iface) < 0) {
        log_str("claim interface 10 failed\n");
        sc1(SYS_close, ufd);
        return 5;
    }

    /* Prime async 8-URB ring */
    u32 submit_seq = 0U, head_seq = 0U;
    for (u32 s = 0U; s < USB_NBUFS; s++) {
        g_urb_state[s] = 0U;
        if (submit_urb(ufd, s, submit_seq++) < 0) {
            log_str("initial SUBMITURB failed\n");
            goto out;
        }
    }

    log_str("[pigeon_sdr] async USB3 bulk10 (32x15360 B, ep 0x8b) live -> sdr-canvas.shm\n");

    struct timespec idle_ts = {0, 200000}; /* 0.2 ms */
    struct timespec t_start = {0, 0}, t_last = {0, 0};
    sc2(SYS_clock_gettime, CLOCK_MONOTONIC, (i64)&t_start);
    t_last = t_start;

    u64 win_bytes = 0U, total_bytes = 0U;
    u32 demod_seq = 1U, pub_frames = 0U, last_pub_sec = 0U, last_completed = 0U;
    u32 fields_win = 0U, lock_win = 0U;
    u32 snow_tick = 0U, empty_loops = 0U;
    u32 field_epoch = mono_us() | 1U;
    i64 last_lock_sec = -10;
    int stop_req = 0;
    u32 coal_len = 0U;

    while (!stop_req) {
        struct timespec t_now = {0, 0};
        sc2(SYS_clock_gettime, CLOCK_MONOTONIC, (i64)&t_now);

        /* 1. Reap all completed URBs */
        int reaped_any = 0;
        for (;;) {
            struct usbdevfs_urb *r = NULL;
            i64 rc = sc3(SYS_ioctl, ufd, (i64)USBDEVFS_REAPURBNDELAY, (i64)&r);
            if (rc == 0 && r) {
                reaped_any = 1;
                u32 slot = (u32)(u64)r->usercontext;
                if (slot < USB_NBUFS) {
                    if (r->status < 0) {
                        log_str("[pigeon_sdr] URB error\n");
                        stop_req = 1;
                        break;
                    }
                    g_urb_actual[slot] = (r->actual_length > 0) ? (u32)r->actual_length : 0U;
                    g_urb_state[slot] = 2U;
                }
                continue;
            }
            if (rc < 0 && rc != -EAGAIN_ && rc != -EINTR_) {
                log_str("[pigeon_sdr] REAPURB fatal\n");
                stop_req = 1;
            }
            break;
        }

        /* 2. Consume head_seq in strict FIFO order, coalescing several 1 ms
         * URBs into one demod call.  The NEON pixel worker is drained once at
         * the end of each push_phase_i8() call; 1 ms calls spent ~30% of the
         * main core waiting for it.  4 ms batches restore full-rate parsing. */
        int consumed_any = 0;
        for (;;) {
            u32 hslot = head_seq & (USB_NBUFS - 1U);
            if (g_urb_state[hslot] != 2U || g_urb_seq[hslot] != head_seq) break;
            consumed_any = 1;
            u32 n = g_urb_actual[hslot];
            if (n > 0U) {
                if (n > USB_COAL_BUF - coal_len) {
                    /* Flush before overflow (practically unreachable: we flush at target). */
                    g_urb_state[hslot] = 0U;
                    stop_req = 1;
                    break;
                }
                memcpy(g_coal_buf + coal_len, g_urb_buf[hslot], n);
                coal_len += n;
            }
            g_urb_state[hslot] = 0U;
            if (submit_urb(ufd, hslot, submit_seq++) < 0) {
                log_str("[pigeon_sdr] resubmit URB failed\n");
                stop_req = 1;
                break;
            }
            head_seq++;
            if (coal_len >= USB_COAL_TARGET)
                goto process_coal;
            continue;
process_coal: ;
            u32 cn = coal_len;
            int publish_locked = 0;
            int publish_snow = 0;
            coal_len = 0U;
            if (cn > 0U) {
                win_bytes += cn;
                total_bytes += cn;
                fm_cvbs_push_phase_i8(&g_demod, (const i8 *)g_coal_buf, cn, demod_seq++);
                if (g_demod.frames_completed != last_completed) {
                    u32 dfields = g_demod.frames_completed - last_completed;
                    fields_win += dfields;
                    if (g_demod.hsync_locked) lock_win += dfields;
                    last_completed = g_demod.frames_completed;
                    if (g_demod.hsync_locked && g_demod.rows_last_field >= g_min_rows) {
                        u32 now_pub = mono_us();
                        if (demod_should_publish(&g_demod, now_pub)) {
                            publish_locked = 1;
                            g_good_last_pub_us = now_pub;
                        } else {
                            g_good_dropped++;
                        }
                    }
                }
                if (!publish_locked && !g_demod.hsync_locked &&
                    (t_now.tv_sec - last_lock_sec) >= 6 &&
                    (head_seq % 64U) == 0U && cn >= 256U) {
                    render_unlocked_snow(g_canvas_px, (const i8 *)g_coal_buf, cn, snow_tick++);
                    publish_snow = 1;
                }
            }
            if (publish_locked) {
                fm_cvbs_blit_640x360(&g_demod, g_canvas_px, ODJI_CANVAS_W);
                odji_canvas_shm_publish_field(shm, 1U, freq_mhz,
                                              (odji_i32)g_demod.est_snr_db, 0U,
                                              g_demod.color_locked ? 100U : 80U,
                                              g_canvas_px, g_demod.frames_completed,
                                              mono_us(), field_epoch);
                pub_frames++;
                last_lock_sec = t_now.tv_sec;
            } else if (publish_snow) {
                odji_canvas_shm_publish_field(shm, 1U, freq_mhz,
                                              (odji_i32)g_demod.est_snr_db, 0U,
                                              10U, g_canvas_px,
                                              g_demod.frames_completed,
                                              mono_us(), field_epoch);
            }
        }

        if (coal_len > 0U && (stop_req || empty_loops >= 16U)) {
            u32 n = coal_len;
            int publish_locked = 0;
            int publish_snow = 0;
            coal_len = 0U;
            win_bytes += n;
            total_bytes += n;
            fm_cvbs_push_phase_i8(&g_demod, (const i8 *)g_coal_buf, n, demod_seq++);
            if (g_demod.frames_completed != last_completed) {
                u32 dfields = g_demod.frames_completed - last_completed;
                fields_win += dfields;
                if (g_demod.hsync_locked) lock_win += dfields;
                last_completed = g_demod.frames_completed;
                if (g_demod.hsync_locked && g_demod.rows_last_field >= g_min_rows) {
                    u32 now_pub = mono_us();
                    if (demod_should_publish(&g_demod, now_pub)) {
                        publish_locked = 1;
                        g_good_last_pub_us = now_pub;
                    } else {
                        g_good_dropped++;
                    }
                }
            }
            if (!publish_locked && !g_demod.hsync_locked &&
                (t_now.tv_sec - last_lock_sec) >= 6 && (head_seq % 64U) == 0U && n >= 256U) {
                render_unlocked_snow(g_canvas_px, (const i8 *)g_coal_buf, n, snow_tick++);
                publish_snow = 1;
            }
            if (publish_locked) {
                fm_cvbs_blit_640x360(&g_demod, g_canvas_px, ODJI_CANVAS_W);
                odji_canvas_shm_publish_field(shm, 1U, freq_mhz,
                                              (odji_i32)g_demod.est_snr_db, 0U,
                                              g_demod.color_locked ? 100U : 80U,
                                              g_canvas_px, g_demod.frames_completed,
                                              mono_us(), field_epoch);
                pub_frames++;
                last_lock_sec = t_now.tv_sec;
            } else if (publish_snow) {
                odji_canvas_shm_publish_field(shm, 1U, freq_mhz,
                                              (odji_i32)g_demod.est_snr_db, 0U,
                                              10U, g_canvas_px,
                                              g_demod.frames_completed,
                                              mono_us(), field_epoch);
            }
        }

        if (!reaped_any && !consumed_any) {
            empty_loops++;
            if (empty_loops > 100U) { /* >20 ms gap between CMD_STREAM chunks -> reset line PLL */
                fm_cvbs_reset_line(&g_demod);
                demod_seq += 2U;
                empty_loops = 0U;
            }
            sc2(SYS_nanosleep, (i64)&idle_ts, 0);
        } else {
            empty_loops = 0U;
        }

        if (t_now.tv_sec > t_last.tv_sec) {
            i64 dt_ns = (t_now.tv_sec - t_last.tv_sec) * 1000000000LL +
                        (t_now.tv_nsec - t_last.tv_nsec);
            u64 dt_ms = (dt_ns > 1000000LL) ? (u64)(dt_ns / 1000000LL) : 1000ULL;
            u32 kbps = (u32)(win_bytes / dt_ms);
            u32 fps = pub_frames - last_pub_sec;
            u32 lock_duty_pct = fields_win ? (lock_win * 100U) / fields_win : 0U;
            last_pub_sec = pub_frames;
            win_bytes = 0U;
            fields_win = 0U;
            lock_win = 0U;
            t_last = t_now;

            poll_cmd_file(odji_dir, &g_demod, &freq_mhz, &stop_req);
            write_status_file(odji_dir, freq_mhz, g_demod.detected_std, fps, kbps,
                              g_demod.color_locked, g_demod.rows_last_field,
                              (i32)g_demod.est_snr_db, g_demod.hsync_locked,
                              pub_frames, field_epoch, lock_duty_pct, &g_demod);

            log_str("[pigeon_sdr] fps="); log_u32(fps);
            log_str(" total="); log_u32(pub_frames);
            log_str(" fields="); log_u32(g_demod.frames_completed);
            log_str(" lock_duty="); log_u32(lock_duty_pct);
            log_str(" kBps="); log_u32(kbps);
            log_str(" lock="); log_u32((u32)(g_demod.hsync_locked ? 1 : 0));
            log_str(" color="); log_u32((u32)(g_demod.color_locked ? 1 : 0));
            log_str(" rows="); log_u32(g_demod.rows_last_field);
            log_str(" MB="); log_u32((u32)(total_bytes >> 20));
            log_str("\n");

            if (bench_sec > 0U && (u32)(t_now.tv_sec - t_start.tv_sec) >= bench_sec) {
                break;
            }
        }
    }

out:
    for (u32 s = 0U; s < USB_NBUFS; s++) {
        if (g_urb_state[s] == 1U) {
            sc3(SYS_ioctl, ufd, (i64)USBDEVFS_DISCARDURB, (i64)&g_urbs[s]);
        }
    }
    sc3(SYS_ioctl, ufd, (i64)USBDEVFS_RELEASEINTERFACE, (i64)&iface);
    sc1(SYS_close, ufd);
    sc2(SYS_munmap, shm_map, (i64)sizeof(odji_canvas_shm_t));
    sc1(SYS_close, shm_fd);
    return 0;
}

__attribute__((naked)) void _start(void) {
    __asm__ volatile(
        "mov x0, sp\n"
        "ldr x0, [x0]\n"
        "add x1, sp, #8\n"
        "bl  c_main\n"
        "mov x8, #94\n"
        "svc #0\n"
    );
}
