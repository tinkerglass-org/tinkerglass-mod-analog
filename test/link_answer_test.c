// usb_live_view's word in the radio (view/load.c), against a pretended boot loader console.
#include <pthread.h>
#include <sys/socket.h>
#include <time.h>
#include "../view/load.c"

/* What load.c calls elsewhere */
uint64_t now_us(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec * 1000000 + (uint64_t)t.tv_nsec / 1000; }
int radio_ready(void) { return 0; }
int radio_hooked(void) { return 0; }
int radio_park(int ms, const volatile int *stop) { (void)ms; (void)stop; return -1; }

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __func__, __LINE__, #c); fails++; } } while (0)

enum { TAKES, IGNORES, SPOILS };        /* what a write does to the word */
static uint32_t g_word;
static int g_how, g_writes, g_elsewhere;
static void *loader(void *arg) {
    const int fd = *(int *)arg;
    char c[128], o[160];
    size_t n = 0;
    while (n < sizeof c - 1 && read(fd, c + n, 1) == 1) {
        if (c[n] != '\r') { n++; continue; }
        c[n] = 0; n = 0;
        unsigned at, v;
        if (sscanf(c, "mw 0x%x 0x%x", &at, &v) == 2) {
            g_writes++;
            if (at != TG_RADIO_LINK_ANSWER_AT) g_elsewhere++;
            else if (g_how != IGNORES) g_word = g_how == TAKES ? v : 0xdeadbeef;
            snprintf(o, sizeof o, "%s\r\n] ", c);
        } else if (sscanf(c, "dw 0x%x", &at) == 1) {
            if (at != TG_RADIO_LINK_ANSWER_AT) g_elsewhere++;
            snprintf(o, sizeof o, "%s\r\n0x%08X: %08X\r\n] ", c, at, g_word);
        } else snprintf(o, sizeof o, "?\r\n] ");
        if (write(fd, o, strlen(o)) < 0) break;
    }
    return NULL;
}
static int run(uint32_t word, int how) {
    int s[2];
    pthread_t t;
    g_word = word; g_how = how; g_writes = 0; g_elsewhere = 0;
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, s) < 0) return -9;
    pthread_create(&t, NULL, loader, &s[1]);
    const int r = link_answer(s[0]);
    close(s[0]);
    pthread_join(t, NULL);
    close(s[1]);
    CHECK(!g_elsewhere);
    return r;
}

int main(void) {
#if TG_RADIO_LINK_ANSWER_AT
    /* one bit of movs r0, #6 before the strb.w it shares the word with */
    CHECK((TG_RADIO_LINK_ANSWER_STOCK & 0xffff) == 0x2006 && (TG_RADIO_LINK_ANSWER_OURS & 0xffff) == 0x2004);
    CHECK((TG_RADIO_LINK_ANSWER_STOCK ^ TG_RADIO_LINK_ANSWER_OURS) == 2);
    CHECK(run(TG_RADIO_LINK_ANSWER_STOCK, TAKES) == 0 && g_word == TG_RADIO_LINK_ANSWER_OURS && g_writes == 1);
    CHECK(run(0x12345678, TAKES) == 0 && g_word == 0x12345678 && !g_writes);           /* another firmware: left alone */
    CHECK(run(TG_RADIO_LINK_ANSWER_STOCK, IGNORES) == 0 && g_word == TG_RADIO_LINK_ANSWER_STOCK);
    CHECK(run(TG_RADIO_LINK_ANSWER_STOCK, SPOILS) < 0);                                /* must not be started */
#else
    CHECK(run(0x12345678, TAKES) == 0 && !g_writes);
#endif
    if (fails) return 1;
    puts("link answer: ok");
    return 0;
}
