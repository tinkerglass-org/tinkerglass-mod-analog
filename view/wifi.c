// SPDX-License-Identifier: AGPL-3.0-or-later
#include "wifi.h"
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#include "../gen/tg_analog_contract.h"
#include "tg_contract.h"

#ifndef WIFI_CONF                       /* the host test has its own */
#define WIFI_CONF  TG_PATH_CONFIG "/" TG_WIFI_CONFIG
#define WIFI_LOCK  TG_PATH_CONFIG "/" TG_WIFI_CONFIG_LOCK
#define WIFI_STATE TG_PATH_RUN "/" TG_WIFI_STATE
#endif
#define KEY "hotspot_5g"

static struct {
    int moved, had;                     /* had: KEY was in the file before, with old as its value */
    char old[64];
    int warned, said;
} net;

/* 1 read, 0 absent, -1 unreadable or too long: the Network mod then takes its link down */
static int conf_load(const char *path, char *t, size_t cap) {
    t[0] = 0;
    const int fd = open(path, O_RDONLY | O_CLOEXEC | O_NONBLOCK | O_NOFOLLOW);
    if (fd < 0) return errno == ENOENT ? 0 : -1;
    struct stat st;
    const ssize_t n = fstat(fd, &st) == 0 && S_ISREG(st.st_mode) ? read(fd, t, cap) : -1;
    close(fd);
    if (n < 0 || (size_t)n >= cap || memchr(t, 0, (size_t)n)) return -1;
    t[n] = 0;
    return 1;
}

/* as the Network mod reads it: the first line of a key */
static int kv(const char *t, const char *key, char *v, size_t n) {
    for (const size_t kl = strlen(key); t; t = strchr(t, '\n'), t = t ? t + 1 : NULL)
        if (!strncmp(t, key, kl) && t[kl] == '=') {
            snprintf(v, n, "%.*s", (int)strcspn(t + kl + 1, "\r\n"), t + kl + 1);
            return 1;
        }
    return 0;
}

/* net_config.c: without KEY, channel_5g=off (Network before 0.4) is 2.4 GHz */
static int five(const char *t) {
    char v[16];
    if (kv(t, KEY, v, sizeof v)) return strcmp(v, "0") && strcmp(v, "false") && strcmp(v, "off");
    return !kv(t, "channel_5g", v, sizeof v) || strcmp(v, "off");
}

/* the hotspot is up or starting; a joined network's band is the user's to choose */
static int hotspot(void) {
    char t[2048], v[16], band[16];
    if (conf_load(WIFI_STATE, t, sizeof t) <= 0 || !kv(t, "state", v, sizeof v) || (strcmp(v, "up") && strcmp(v, "starting")))
        return 0;
    if (!kv(t, "mode", v, sizeof v) || strcmp(v, "join")) return !strcmp(v, "hotspot");
    if ((!kv(t, "band", band, sizeof band) || strcmp(band, "24")) && !net.warned++)
        fprintf(stderr, "wifi: the joined network may be on 5 GHz, which disturbs analog: set the Network mod's band to 24\n");
    return 0;
}

/* t with KEY's line set to value (NULL: removed), written as tgc_cfg_set writes */
static int conf_put(const char *t, const char *value) {
    char out[TG_WIFI_CONFIG_MAX], tmp[320];
    size_t n = 0;
    for (size_t len; *t; t += len + (t[len] == '\n')) {
        len = strcspn(t, "\n");
        if (!strncmp(t, KEY "=", sizeof KEY)) continue;
        if (n + len + 1 >= sizeof out) return -1;
        memcpy(out + n, t, len);
        n += len;
        out[n++] = '\n';
    }
    const int k = value ? snprintf(out + n, sizeof out - n, KEY "=%s\n", value) : 0;
    if (k < 0 || n + (size_t)k >= sizeof out) return -1;
    n += (size_t)k;
    snprintf(tmp, sizeof tmp, "%s.tmp.%d", WIFI_CONF, (int)getpid());
    const int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return -1;
    const int ok = write(fd, out, n) == (ssize_t)n && fchmod(fd, 0644) == 0 && fsync(fd) == 0;
    if (close(fd) == 0 && ok && rename(tmp, WIFI_CONF) == 0) return 0;
    unlink(tmp);
    return -1;
}

/* Under the lock tgc_cfg_set takes. An absent file is made and left empty afterwards: the Network mod takes its
 * link down when a saved config disappears. A value set meanwhile is left as it is. */
static void change(int move) {
    char t[TG_WIFI_CONFIG_MAX], v[sizeof net.old] = "";
    const int lock = open(WIFI_LOCK, O_RDONLY | O_CREAT | O_CLOEXEC, 0644);
    int i = 0;
    while (lock >= 0 && flock(lock, LOCK_EX | LOCK_NB) < 0 && ++i < 50) usleep(10000);
    const int got = lock >= 0 && i < 50 ? conf_load(WIFI_CONF, t, sizeof t) : -1;
    const int had = got > 0 && kv(t, KEY, v, sizeof v);
    if (got < 0 || (move && got && !five(t))) {
        if (got < 0 && !net.said++) fprintf(stderr, "wifi: %s is busy or unreadable\n", WIFI_CONF);
    } else if (!move && (!had || strcmp(v, "0"))) {
        net.moved = 0;
    } else if (conf_put(t, move ? "0" : net.had ? net.old : NULL) < 0) {
        if (!net.said++) fprintf(stderr, "wifi: cannot write %s: %s\n", WIFI_CONF, strerror(errno));
    } else {
        if (move) { net.had = had; snprintf(net.old, sizeof net.old, "%s", v); }
        net.moved = move;
        fprintf(stderr, move ? "wifi: the hotspot is on 2.4 GHz while analog is on\n" : "wifi: the hotspot setting is as it was\n");
    }
    if (lock >= 0) close(lock);
}

void wifi_calm(int on) {
    if (!on) wifi_back();
    else if (!net.moved && hotspot()) change(1);
}

void wifi_back(void) {
    if (net.moved) change(0);
}
