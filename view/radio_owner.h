// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef ANALOG_RADIO_OWNER_H
#define ANALOG_RADIO_OWNER_H
#include "../files_lock.h"

/* Ordinary sessions keep the original boot_id format. Prefix the boot ID
 * before touching the DSP so a short write cannot look like a CP session. */
enum radio_owner { OWNER_NONE, OWNER_PREVIOUS, OWNER_RADIO, OWNER_DSP, OWNER_BLOCKED, OWNER_UNKNOWN };
#define OWNER_BOOT "/proc/sys/kernel/random/boot_id"
#define OWNER_LEN 37

static inline int owner_uuid(const char *s) {
    for (int i = 0; i < 36; ++i) {
        const int dash = i == 8 || i == 13 || i == 18 || i == 23;
        if (dash ? s[i] != '-' : !((s[i] >= '0' && s[i] <= '9') || (s[i] >= 'a' && s[i] <= 'f'))) return 0;
    }
    return s[36] == '\n';
}

static inline int owner_boot(char boot[OWNER_LEN + 1]) {
    int fd = open(OWNER_BOOT, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    ssize_t n = read(fd, boot, OWNER_LEN + 1);
    close(fd);
    return n == OWNER_LEN && owner_uuid(boot);
}

static inline enum radio_owner radio_owner_read(const char *path) {
    char buf[64], boot[OWNER_LEN + 1];
    int fd = open(path, O_RDONLY | O_NONBLOCK | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0) return errno == ENOENT ? OWNER_NONE : OWNER_UNKNOWN;
    struct stat st;
    ssize_t n = fstat(fd, &st) == 0 && S_ISREG(st.st_mode) ? read(fd, buf, sizeof buf) : -1;
    close(fd);
    if (n < OWNER_LEN || n != st.st_size || !owner_boot(boot)) return OWNER_UNKNOWN;
    enum radio_owner kind;
    if (n == OWNER_LEN) kind = OWNER_RADIO;
    else if (n == OWNER_LEN + 4 && !memcmp(buf, "dsp ", 4)) kind = OWNER_DSP;
    else if (n == OWNER_LEN + 8 && !memcmp(buf, "blocked ", 8)) kind = OWNER_BLOCKED;
    else return OWNER_UNKNOWN;
    const char *id = buf + (n - OWNER_LEN);
    if (!owner_uuid(id)) return OWNER_UNKNOWN;
    return memcmp(id, boot, OWNER_LEN) ? OWNER_PREVIOUS : kind;
}

static inline int radio_owner_write(const char *path, enum radio_owner kind) {
    char buf[64];
    const char *tag = kind == OWNER_RADIO ? "" : kind == OWNER_DSP ? "dsp " : "blocked ";
    const size_t n = strlen(tag);
    memcpy(buf, tag, n);
    if (!owner_boot(buf + n)) return -1;
    return files_replace(path, buf, n + OWNER_LEN);
}
#endif
