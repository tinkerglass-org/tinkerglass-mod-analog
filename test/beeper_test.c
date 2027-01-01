// SPDX-License-Identifier: AGPL-3.0-or-later
/* beeper.c with DJI's player replaced: what comes over the socket is played, only the newest of several, nothing
 * broken; a sender without a listener is told so; a socket left behind is replaced. */
#include "../beeper.c"
#include <stdarg.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static struct { int hz, duty, ms; } played[64];
static int nplayed;                                     /* atomic */
static int hold;                                        /* atomic: a note sounds until it is 0 again */
static void *instance(void) { return &played; }
pthread_mutex_t g_buzzer_mu = PTHREAD_MUTEX_INITIALIZER;        /* power_watch.c's */
static int play_back(void *m, int hz, int duty, int ms)
{
    CHECK(m == &played);
    CHECK(pthread_mutex_trylock(&g_buzzer_mu) == EBUSY);        /* never into a click of the power-off warning, nor it into this */
    const int i = __atomic_load_n(&nplayed, __ATOMIC_RELAXED);
    if (i < 64) { played[i].hz = hz; played[i].duty = duty; played[i].ms = ms; }
    __atomic_store_n(&nplayed, i + 1, __ATOMIC_RELEASE);
    while (__atomic_load_n(&hold, __ATOMIC_ACQUIRE)) usleep(1000);
    return 0;
}
static int count(void) { return __atomic_load_n(&nplayed, __ATOMIC_ACQUIRE); }
static void wait_for(int n) { for (int i = 0; i < 200 && count() < n; i++) usleep(5000); usleep(30000); }
static void host_log(char l, const char *who, const char *f, ...) { va_list a; va_start(a, f); fprintf(stderr, "%c %s ", l, who); vfprintf(stderr, f, a); fputc('\n', stderr); va_end(a); }

static void patterns(void)
{
    const beep_msg m = beep_row(1, 2730, 25, 35, 0);
    CHECK(m.n == 1 && beep_ok(&m, sizeof m) && !beep_ok(&m, sizeof m - 1));
    beep_msg b = m; b.magic++; CHECK(!beep_ok(&b, sizeof b));
    b = m; b.n = 0; CHECK(!beep_ok(&b, sizeof b)); b.n = BEEP_MAX + 1; CHECK(!beep_ok(&b, sizeof b)); b.n = 0xffffffffu; CHECK(!beep_ok(&b, sizeof b));
    b = m; b.note[0].duty = 51; CHECK(!beep_ok(&b, sizeof b));
    b = m; b.note[0].hz = 100; CHECK(!beep_ok(&b, sizeof b)); b.note[0].hz = 9000; CHECK(!beep_ok(&b, sizeof b));
    b = m; b.note[0].ms = 0; CHECK(!beep_ok(&b, sizeof b));
    b = beep_row(3, 2730, 25, 255, 255); CHECK(b.n == 5 && !beep_ok(&b, sizeof b));      /* over a second */
    CHECK(beep_row(9, 2730, 25, 35, 10).n == BEEP_MAX);
}

int main(void)
{
    patterns();
    char root[] = "/tmp/tg-beep-XXXXXX", dir[64];
    if (!mkdtemp(root)) return 2;
    snprintf(dir, sizeof dir, "%s/analog", root);
    if (mkdir(dir, 0755) < 0 || setenv("TG_RUN_ROOT", root, 1) < 0) return 2;
    const tg_host host = { .mod_id = "analog", .log = host_log };
    H = &host;
    g_instance = instance;
    g_play_back = play_back;

    const int out = dgram_open();
    const beep_msg one = beep_row(1, 2730, 25, 35, 0);
    CHECK(out >= 0 && !dgram_send(out, BEEP_SOCKET, &one, sizeof one));         /* nobody listens */

    int fd = dgram_listen(BEEP_SOCKET);
    CHECK(fd >= 0);
    close(fd);
    CHECK(!dgram_send(out, BEEP_SOCKET, &one, sizeof one));                     /* a socket of a program that died */
    fd = dgram_listen(BEEP_SOCKET);                                             /* taken over */
    CHECK(fd >= 0);
    pthread_t th;
    if (pthread_create(&th, NULL, worker, (void *)(intptr_t)fd) != 0) return 2;

    CHECK(dgram_send(out, BEEP_SOCKET, &one, sizeof one));
    wait_for(1);
    CHECK(count() == 1 && played[0].hz == 2730 && played[0].duty == 25 && played[0].ms == 35);

    /* a pattern: its notes, the rests not */
    const beep_msg three = beep_row(3, 3200, 12, 20, 5);
    CHECK(dgram_send(out, BEEP_SOCKET, &three, sizeof three));
    wait_for(4);
    CHECK(count() == 4 && played[3].hz == 3200);

    /* broken ones: too short, too long, not a beep */
    beep_msg bad = one;
    bad.note[0].duty = 90;
    char more[sizeof one + 1] = { 0 };
    dgram_send(out, BEEP_SOCKET, &one, sizeof one - 1);
    dgram_send(out, BEEP_SOCKET, more, sizeof more);
    dgram_send(out, BEEP_SOCKET, &bad, sizeof bad);
    usleep(50000);
    CHECK(count() == 4);

    /* while one sounds, only the last of those that come is kept */
    __atomic_store_n(&hold, 1, __ATOMIC_RELEASE);
    CHECK(dgram_send(out, BEEP_SOCKET, &one, sizeof one));
    wait_for(5);
    CHECK(count() == 5);                                                        /* it sounds, and goes on */
    for (int hz = 2000; hz <= 2500; hz += 100) { const beep_msg m = beep_row(1, hz, 20, 30, 0); CHECK(dgram_send(out, BEEP_SOCKET, &m, sizeof m)); }
    CHECK(count() == 5);
    __atomic_store_n(&hold, 0, __ATOMIC_RELEASE);
    wait_for(6);
    usleep(200000);
    CHECK(count() == 6 && played[5].hz == 2500);

    close(out);
    /* a file in the socket's place is left alone */
    dgram_unlink(BEEP_SOCKET);
    char p[96];
    snprintf(p, sizeof p, "%s/analog/beep.sock", root);
    FILE *f = fopen(p, "w");
    if (f) fclose(f);
    CHECK(dgram_listen(BEEP_SOCKET) < 0 && errno == EEXIST);
    unlink(p);
    rmdir(dir);
    rmdir(root);
    if (fails) return 1;
    printf("beeper: ok\n");
    return 0;
}
