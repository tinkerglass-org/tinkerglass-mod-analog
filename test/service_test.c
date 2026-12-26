// The service without a radio: its children are this program again, its radio three counters.
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#define SERVICE_MS(x) ((x) / 20 + 1)
static char g_settings[128];
#define SERVICE_SETTINGS g_settings
static _Atomic int g_up = 1000000;      /* ms since the goggles' start */
#define SERVICE_UP_MS() g_up
#include "../view/service.c"
#include "../view/settings.c"
#include <pthread.h>
#include <sys/resource.h>

static _Atomic int g_arms;      /* an O4 aircraft is armed while a load fails */
static void file(const char *name, const char *text);
static _Atomic int g_linked;    /* the hook answers, but the radio went its own way */
static _Atomic int g_hooked, g_loads, g_stocks, g_load_fails, g_load_ms = 5;
static int g_inherited, g_stock_fails, g_stop_at_stock, g_arm_at_stock, g_digital_at_stock;
static _Atomic int g_stocks_at_first_load, g_stocks_at_second_load, g_stock_waits;
static _Atomic int no_stock_proof, fail_stop, stops, cancelled, flip_at_load;
#define CFG_CP "bandwidth=10 MHz\nantennas=All four\ncp_offload=1\nmrc_engine=CPU\n"
#define CFG_CEVA "bandwidth=10 MHz\nantennas=All four\ncp_offload=1\nmrc_engine=DSP (experimental)\n"
static _Atomic int g_mrs_prepares, g_mrs_fail, g_mrs_wide, g_leave_during_prepare;
int mrs_prepare(int wide, const volatile int *stop) {
    g_mrs_wide = wide;
    g_mrs_prepares++;
    if (g_leave_during_prepare) file("analog.cmd", "set-mode digital\n");
    return *stop ? MRS_INACTIVE : g_mrs_fail;
}
int mrs_shutdown(int unused) {
    ++stops;
    cancelled += unused;
    return !fail_stop;
}
static volatile int g_quit;
static char g_dir[64];
static int g_arm_at_hook;
int radio_hooked(void) {
    if (g_arm_at_hook) file("flying", "");
    return g_hooked;
}
int radio_load(const char *hook, const volatile int *stop) {
    (void)hook;
    if (!g_loads) g_stocks_at_first_load = g_stocks;
    if (g_loads == 1) g_stocks_at_second_load = g_stocks;
    g_loads++; g_hooked = 0;
    for (int i = 0; i < g_load_ms; i++) { usleep(1000); if (*stop) return -1; }
    if (g_load_fails) { g_load_fails--; g_hooked = g_linked; if (g_arms) file("flying", ""); return -1; }
    if (flip_at_load) {
        file("settings.conf", flip_at_load == 1 ? CFG_CEVA : CFG_CP);
        flip_at_load = 0;
    }
    g_hooked = 1;
    return 0;
}
/* DJI's 2.4 GHz module */
static _Atomic int g_quiet, g_quiets, g_quiet_fails, g_late;      /* late: still quiet when the radio was put back */
int gfsk_quiet(void) { g_quiets++; if (g_quiet_fails) return -1; g_quiet = 1; return 0; }
void gfsk_back(void) { g_quiet = 0; }
static int g_full, g_full_late;         /* a recording's change in DJI's capture; late: made while the radio is put back */
int capture_full(int on) { const int was = g_full; g_full = on; return was == on ? CAPTURE_OK : CAPTURE_CHANGED; }
int radio_stock(int wait) {
    g_late |= g_quiet;
    g_stocks++;
    g_stock_waits += wait;
    if (g_full_late) g_full = 1;
    if (g_arm_at_stock) file("flying", "");
    if (g_stop_at_stock) g_quit = 1;
    if (g_digital_at_stock) file("analog.cmd", "set-mode digital\n");
    if (g_stock_fails) return -1;
    g_hooked = 0;
    return 0;
}
/* The panel's clock */
static _Atomic int g_backs, g_back_fails;
int trim_back(void) { g_backs++; return g_back_fails ? -2 : 0; }

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s (loads %d stocks %d)\n", __func__, __LINE__, #c, g_loads, g_stocks); fails++; } } while (0)

static void file(const char *name, const char *text) { char p[128]; snprintf(p, sizeof p, "%s/%s", g_dir, name); FILE *f = fopen(p, "w"); fputs(text, f); fclose(f); }
static int has(const char *name, const char *text) { char p[128], b[512]; snprintf(p, sizeof p, "%s/%s", g_dir, name); return get(p, b, sizeof b) >= 0 && strstr(b, text) != NULL; }
static void gone(const char *name) { char p[128]; snprintf(p, sizeof p, "%s/%s", g_dir, name); unlink(p); }

/* How often a child put the panel's mode back: where only DJI's modes can be had, and nowhere else */
static char g_panel[80];
static int modes(int n) { struct stat st; return TG_PANEL_FIXED ? stat(g_panel, &st) == 0 && st.st_size == n : access(g_panel, F_OK) != 0; }
static pthread_t T; static int g_rc;
static void *run(void *a) { (void)a; g_rc = service(g_dir, "/proc/self/exe", "hook", &g_quit); return NULL; }
static void start(const char *cmd, const char *child) {
    g_loads = 0; g_stocks = 0; g_quiets = 0; g_hooked = g_inherited; g_quit = 0; g_load_ms = 5; g_backs = 0;
    g_stocks_at_first_load = g_stocks_at_second_load = -1; g_stock_waits = 0;
    gone("analog.status"); gone("scan-results.txt"); unlink(g_panel);
    setenv("CHILD", child, 1);
    file("analog.conf", "locked=1\nband=R\nmode=1\n");
    if (cmd) file("analog.cmd", cmd);
    pthread_create(&T, NULL, run, NULL);
}
/* as in the program: a signal, in the service's own thread */
static void on_quit(int s) { (void)s; g_quit = 1; }
static void end(void) { pthread_kill(T, SIGUSR1); pthread_join(T, NULL); }
static int until(const char *name, const char *text) { for (int i = 0; i < 400; i++, usleep(5000)) if (has(name, text)) return 1; return 0; }

/* The child: as the picture or the scan, behaving as $CHILD says */
static volatile int c_term;
static void on_term(int s) { (void)s; c_term = 1; }
static int child(int argc, char **argv) {
    const char *how = getenv("CHILD");
    if (argc == 2 && !strcmp(argv[1], "panel")) { const int fd = open(getenv("PANEL"), O_WRONLY | O_CREAT | O_APPEND, 0600); return write(fd, "1", 1) != 1; }
    if (!strcmp(argv[1], "scan")) {
        char once[300];
        snprintf(once, sizeof once, "%s.deaf", argv[2]);
        if (!strcmp(how, "crash")) return 1;
        if (!strcmp(how, "deaf-once")) {
            int fd = open(once, O_WRONLY | O_CREAT | O_EXCL, 0600);
            if (fd >= 0) { close(fd); return SCAN_DEAF; }
            if (errno != EEXIST) return 1;
        }
        if (argc > 4 && !strcmp(argv[4], "live")) {
            if (!strcmp(how, "no-ipc")) return SCAN_NO_IPC;
            signal(SIGTERM, on_term);
            FILE *f = fopen(argv[2], "w");
            fprintf(f, "state=live\nscope=%s\nreq=%s\n", argv[3], argc > 5 ? argv[5] : "0");
            fclose(f);
            while (!c_term) usleep(10000);
            return 0;
        }
        FILE *f = fopen(argv[2], "w"); fprintf(f, "%s\n", argv[3]); fclose(f); return 0; }
    if (argc != 7 && argc != 8 && argc != 9) return 2;
    if (!strcmp(how, "falls")) signal(SIGTERM, SIG_DFL);        /* dies of it, on its way out */
    else if (strcmp(how, "deaf")) signal(SIGTERM, on_term); else signal(SIGTERM, SIG_IGN);
    analog_settings_t was, set;
    settings_read(getenv("SETTINGS"), &was);
    if (argc == 9 && strcmp(argv[7], "-E")) return 2;
    if (!settings_engine_matches(&was, argc == 9 ? atoi(argv[8]) : 0, argc == 8)) return VIEW_RESELECT;
    if (argc == 8 && strcmp(argv[7], "-e")) return 2;
    if (argc == 9 && !strcmp(how, "ceva-fails")) return 1;
    for (int i = 0; !c_term; i++) {
        settings_read(getenv("SETTINGS"), &set);
        if (set.wide != was.wide || set.ceva_mrc != was.ceva_mrc) return VIEW_RESTART;
        if (!strcmp(how, "crash") && i == 3) raise(SIGSEGV);
        if (strcmp(how, "hang") || i == 0) { FILE *f = fopen(argv[4], "w"); fprintf(f, "state=viewing\nfreq=%s name=%s\nengine=%s\n", argv[2], argv[6], argc > 7 ? argv[7] : "CP"); fclose(f); }
        usleep(10000);
    }
    return 0;
}

#define R5 "set-mode analog band R ch 5 freq 5806\n"
#define R6 "set-mode analog band R ch 6 freq 5843\n"

static void log_stays_small(void) {
    char p[128];
    snprintf(p, sizeof p, "%s/service.log", g_dir);
    const int fd = open(p, O_RDWR | O_CREAT | O_TRUNC, 0644);
    for (int i = 0; i < 100; i++) if (write(fd, "0123456789", 10) != 10) fails++;
    log_cap(fd, 1000);
    CHECK(lseek(fd, 0, SEEK_CUR) == 1000);          /* not over it: left alone */
    if (write(fd, "x", 1) != 1) fails++;
    log_cap(fd, 1000);
    if (write(fd, "new", 3) != 3) fails++;
    struct stat s;
    CHECK(fstat(fd, &s) == 0 && s.st_size == 3);    /* goes on at the start, no hole */
    close(fd);
    int pipes[2];
    if (pipe(pipes) == 0) { log_cap(pipes[1], 0); CHECK(write(pipes[1], "y", 1) == 1); close(pipes[0]); close(pipes[1]); }
}

static void log_stays_small_while_viewing(void) {
    static char much[TG_LIMIT_LOG_BYTES + 1];
    char p[128];
    struct stat s = { 0 };
    snprintf(p, sizeof p, "%s/service.log", g_dir);
    const int was = dup(STDERR_FILENO), fd = open(p, O_RDWR | O_CREAT | O_TRUNC, 0644);
    dup2(fd, STDERR_FILENO);
    start(R5, "ok");
    CHECK(until("analog.status", "name=R5"));
    if (write(fd, much, sizeof much) != (ssize_t)sizeof much) fails++;
    for (int i = 0; i < 400 && (fstat(fd, &s) < 0 || s.st_size > TG_LIMIT_LOG_BYTES); i++) usleep(5000);
    CHECK(s.st_size <= TG_LIMIT_LOG_BYTES);
    end();
    dup2(was, STDERR_FILENO);
    close(was); close(fd);
}

static void linked_radio_is_loaded_again(void) {
    g_linked = 1; g_load_fails = 1;
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    CHECK(g_loads == 2);
    end();
    g_linked = g_load_fails = 0;
}

/* Many writers against the service's way of taking the file: every line is seen, whole */
static _Atomic int g_wrote, g_writers;
static void *writer(void *a) {
    char p[128], l[64];
    snprintf(p, sizeof p, "%s/analog.cmd", g_dir);
    for (int i = 0; i < 200; i++) {
        snprintf(l, sizeof l, "set-mode analog band %c ch 5 freq 5806", (int)(long)a);
        if (cmd_append(p, l) == 0) g_wrote++;
    }
    g_writers--;
    return NULL;
}
static void no_command_is_lost(void) {
    pthread_t t[4];
    static char b[65536];
    int seen = 0;
    snprintf(F.cmd, sizeof F.cmd, "%s/analog.cmd", g_dir);
    unlink(F.cmd);
    g_wrote = 0; g_writers = 4;
    for (long i = 0; i < 4; i++) pthread_create(&t[i], NULL, writer, (void *)('A' + i));
    for (int last = 0; !last;) {
        last = g_writers == 0;                      /* one more look after they are done */
        want_t w = { .what = W_NOTHING };
        const int lock = files_lock(F.cmd);         /* what take() does, counting */
        if (lock < 0) { last = 0; continue; }
        get(F.cmd, b, sizeof b);
        unlink(F.cmd);
        close(lock);
        for (char *save = NULL, *l = strtok_r(b, "\n", &save); l; l = strtok_r(NULL, "\n", &save)) { w = parse(l); seen += w.what == W_VIEW; }
        usleep(200);
    }
    for (int i = 0; i < 4; i++) pthread_join(t[i], NULL);
    CHECK(g_wrote == 800 && seen == 800);
}
static void half_a_command_is_taken_back(void) {
    struct rlimit was, small = { 20, 0 };
    char b[64];
    snprintf(F.cmd, sizeof F.cmd, "%s/analog.cmd", g_dir);
    file("analog.cmd", "search all\n");
    getrlimit(RLIMIT_FSIZE, &was);
    small.rlim_max = was.rlim_max;
    signal(SIGXFSZ, SIG_IGN);
    setrlimit(RLIMIT_FSIZE, &small);                /* a full disk: room for nine more bytes */
    const int r = cmd_append(F.cmd, "set-mode digital");
    setrlimit(RLIMIT_FSIZE, &was);
    get(F.cmd, b, sizeof b);
    CHECK(r < 0 && !strcmp(b, "search all\n"));
    CHECK(cmd_append(F.cmd, "set-mode digital") == 0 && has("analog.cmd", "\nset-mode digital\n"));
    gone("analog.cmd");
}
static void giving_up_spares_a_newer_choice(void) {
    snprintf(F.cmd, sizeof F.cmd, "%s/analog.cmd", g_dir); snprintf(F.conf, sizeof F.conf, "%s/analog.conf", g_dir);
    file("analog.conf", "mode=1\nlocked=1\nband=R\n"); file("analog.cmd", R6);
    forget_mode();
    CHECK(has("analog.conf", "mode=1"));
    gone("analog.cmd");
    forget_mode();
    CHECK(has("analog.conf", "mode=0") && has("analog.conf", "band=R"));
}

static void giving_up_keeps_unknown_keys(void) {
    char conf[1400];
    memset(conf, 'x', sizeof conf);
    memcpy(conf, "mode=1\ncustom=", 14);
    conf[sizeof conf - 2] = '\n'; conf[sizeof conf - 1] = 0;
    snprintf(F.conf, sizeof F.conf, "%s/analog.conf", g_dir);
    snprintf(F.cmd, sizeof F.cmd, "%s/analog.cmd", g_dir);
    gone("analog.cmd"); file("analog.conf", conf);
    forget_mode();
    char actual[sizeof conf + 16];
    get(F.conf, actual, sizeof actual);
    conf[5] = '0';
    CHECK(strcmp(actual, conf) == 0);
}

static void an_armed_aircraft_keeps_its_radio(void) {
    file("flying", "");
    start(R5, "good");
    pthread_join(T, NULL);
    CHECK(!g_loads && !g_stocks && !g_backs && has("analog.status", "state=digital") && has("analog.conf", "mode=0"));
    gone("flying");
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    file("flying", "");             /* ours already: nothing to keep from anybody */
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6"));
    end();
    gone("flying");
}

static void nor_is_it_taken_by_a_second_try(void) {
    g_arms = g_linked = 1; g_load_fails = 100;
    start(R5, "good");
    pthread_join(T, NULL);
    CHECK(g_loads == 1 && !g_stocks);               /* left as it is, and not forgotten: */
    CHECK(has("radio", "-") && has("analog.status", "state=digital") && has("analog.conf", "mode=0"));
    g_arms = g_linked = g_load_fails = 0;
    gone("flying");
    start(NULL, "good");                            /* disarmed: the next service puts it back */
    pthread_join(T, NULL);
    CHECK(g_stocks == 1 && !has("radio", "-"));
}

static void commands(void) {
    CHECK(parse("set-mode analog band R ch 5 freq 5806").mhz == 5806);
    CHECK(!strcmp(parse("set-mode analog band R ch 5 freq 5806").name, "R5"));
    CHECK(parse("set-mode analog band R ch 5 freq 0").what == W_NOTHING);
    CHECK(parse("set-mode analog band R ch 9 freq 5806").what == W_NOTHING);
    CHECK(parse("set-mode digital").what == W_DIGITAL);
    CHECK(parse("search common").common && !parse("search all").common);
    CHECK(!parse("search common").live && parse("search live common").live && parse("search live common").common);
    CHECK(parse("search live all").what == W_SCAN && parse("search live all").live && !parse("search live all").common && parse("search live all").req_id == 0);
    CHECK(parse("search live common 1a2b3c").req_id == 0x1a2b3cULL && parse("search live common 1a2b3c").common);
    CHECK(parse("search live bogus").what == W_NOTHING);
    CHECK(parse("rm -rf").what == W_NOTHING);
}
static void view_retune_leave(void) {
    start(R5 "search all\n" R5, "good");
    CHECK(until("analog.status", "freq=5806 name=R5"));
    CHECK(has("radio", "-") && g_loads == 1);
    file("analog.cmd", R6);
    CHECK(until("analog.status", "freq=5843 name=R6"));
    CHECK(g_loads == 1 && g_stocks == 0);       /* the hook stays */
    file("analog.cmd", "set-mode digital\n");
    pthread_join(T, NULL);
    CHECK(g_rc == 0 && g_stocks == 1 && !has("radio", "-") && has("analog.status", "state=digital") && has("analog.conf", "mode=1"));
    CHECK(g_backs == 1);                        /* the panel's clock: once, for digital */
    CHECK(access(g_panel, F_OK) != 0);          /* its mode: the picture did that itself */
}
static void a_clock_that_stays_is_no_reason_to_stop(void) {
    g_back_fails = 1;
    start(R5, "crash");                         /* asked for after every picture that died, and for digital */
    pthread_join(T, NULL);
    CHECK(g_stocks == (TG_CP_LAYOUT == 2 ? MAX_FAILS : 1) && g_backs == MAX_FAILS + g_stocks);
    CHECK(has("analog.status", "state=failed"));
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    file("analog.cmd", "set-mode digital\n");
    pthread_join(T, NULL);
    CHECK(g_rc == 0 && g_backs == 1 && g_stocks == 1 && has("analog.status", "state=digital"));
    g_back_fails = 0;
}
static void search_then_choose(void) {
    start("search common\n", "good");
    CHECK(until("analog.status", "searched") && has("scan-results.txt", "common"));
    usleep(50000);
    CHECK(g_stocks == 0);
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6"));
    end();
    CHECK(g_stocks == 1);
}
static void live_spectrum_then_choose(void) {
    start("search live common\n", "good");
    CHECK(until("analog.status", "state=live") && has("analog.status", "scope=common"));
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6"));
    end();
    CHECK(g_stocks == 1);
}
static void live_spectrum_no_ipc_keeps_mode(void) {
    start("search live all beef\n", "no-ipc");
    CHECK(until("analog.status", "live_error=1"));
    usleep(50000);
    /* Must NOT abandon saved analog mode or exit as a radio fault */
    CHECK(has("analog.conf", "mode=1") && g_stocks == 0);
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6"));
    end();
    CHECK(g_rc == 0 && g_stocks == 1);
}
static void live_spectrum_stops_when_requester_gone(void) {
    char lp[300];
    snprintf(lp, sizeof lp, "%s/%s", g_dir, SERVICE_LIST);
    int fd = open(lp, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    CHECK(fd >= 0 && flock(fd, LOCK_EX) == 0);
    start("search live common cafe\n", "good");
    CHECK(until("analog.status", "state=live") && has("analog.status", "req=cafe"));
    /* Simulate abrupt Search exit: release list.lock without sending a command */
    close(fd);
    CHECK(until("analog.status", "state=searched"));
    end();
    CHECK(g_rc == 0 && g_stocks == 1);
}
static void crashes_end_in_digital(void) {
    start(R5, "crash");
    pthread_join(T, NULL);
    CHECK(g_rc == 1 && g_stocks == (TG_CP_LAYOUT == 2 ? MAX_FAILS : 1));
    CHECK(g_loads == (TG_CP_LAYOUT == 2 ? MAX_FAILS : MAX_FAILS - 1));
    CHECK(g_stocks_at_second_load == (TG_CP_LAYOUT == 2) && g_stock_waits == g_stocks);
    CHECK(g_backs == MAX_FAILS + g_stocks);     /* after every picture that died and for each stock return */
    CHECK(modes(MAX_FAILS));
    CHECK(has("analog.status", "state=failed") && has("analog.conf", "mode=0") && !has("analog.conf", "mode=1") && has("analog.conf", "band=R"));
}
static void hang_is_restarted(void) {
    start(R5, "hang");
    for (int i = 0; i < 600 && g_loads < 2; i++) usleep(5000);
    CHECK(g_loads >= 2 && g_backs >= 1);        /* killed: its clock is put back */
    CHECK(g_stocks_at_second_load == (TG_CP_LAYOUT == 2));
    end();
    CHECK(g_stocks == (TG_CP_LAYOUT == 2 ? g_loads : 1));
}
static void stop_always_restores(void) {
    start(R5, "deaf");                          /* a child that ignores SIGTERM */
    CHECK(until("analog.status", "name=R5"));
    end();
    CHECK(g_rc == 0 && g_stocks == 1 && has("analog.conf", "mode=1"));
    CHECK(g_backs == 2);                        /* after the kill, and for digital */
    CHECK(modes(1));
    start(R5, "falls");                         /* a picture that dies while it is told to end: before the next one */
    CHECK(until("analog.status", "name=R5"));
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6"));
    CHECK(g_backs == 1 + (TG_CP_LAYOUT == 2));
    CHECK(g_loads == 1 + (TG_CP_LAYOUT == 2) && g_stock_waits == (TG_CP_LAYOUT == 2));
    if (TG_CP_LAYOUT == 2) CHECK(g_stocks_at_second_load == 1);
    end();
    start(NULL, "good");                        /* stopped in the middle of loading */
    pthread_join(T, NULL);
    start(R5, "good"); g_load_ms = 100000;
    for (int i = 0; i < 400 && !g_loads; i++) usleep(1000);
    end();
    CHECK(g_stocks == 1 && !has("radio", "-"));
}
static void radio_that_does_not_load(void) {
    g_load_fails = 2;
    start(R5, "good");
    CHECK(until("analog.status", "name=R5") && g_loads == 3);
    end();
    g_load_fails = 100;
    start(R5, "good");
    pthread_join(T, NULL);
    CHECK(g_rc == 1 && g_loads == MAX_FAILS && g_stocks == 1 && has("analog.conf", "mode=0"));
    g_load_fails = 0;
}
static void after_a_killed_service(void) {
    char b[64];
    get("/proc/sys/kernel/random/boot_id", b, sizeof b);
    file("radio", b);
    start(NULL, "good");                        /* nothing asked: clean up */
    pthread_join(T, NULL);
    CHECK(g_stocks == 1 && !has("radio", "-"));
    file("radio", "12345678-1234-4321-8123-123456789abc\n");            /* the power cycle did it already */
    start("set-mode digital\n", "good");
    pthread_join(T, NULL);
    CHECK(g_stocks == 0 && !has("radio", "-"));
}
static void n3_recovers_before_any_resume(void) {
    if (TG_CP_LAYOUT != 2) return;
    char boot[64];
    CHECK(get("/proc/sys/kernel/random/boot_id", boot, sizeof boot) > 0);
    g_inherited = 1;                    /* even a responsive hook is unsafe to reuse */
    const char *commands[] = { R5, "search common\n", "search live all\n" };
    const char *ready[] = { "name=R5", "state=searched", "state=live" };
    for (int i = 0; i < 3; ++i) {
        file("radio", boot);
        g_quiet = 1;
        start(commands[i], "good");
        CHECK(until("analog.status", ready[i]));
        CHECK(g_loads == 1 && g_stocks_at_first_load == 1 && g_stock_waits == 1 && !g_late);
        CHECK(has("radio", boot));
        end();
        CHECK(!g_rc && g_stocks == 2 && g_stock_waits == 1 && !has("radio", boot));
    }

    file("radio", boot);
    g_stock_fails = 1;
    start(R5, "good");
    pthread_join(T, NULL);
    CHECK(has("analog.status", "state=blocked"));
    CHECK(g_rc == 1 && g_stocks == 1 && !g_loads && radio_owner_read(F.radio) == OWNER_BLOCKED);
    CHECK(has("analog.conf", "mode=0") && !has("analog.cmd", "set-mode"));
    g_stock_fails = 0;

    file("radio", boot);                 /* a separate, pending recovery */
    file("flying", "");                 /* flight blocks even a pending recovery */
    g_quiet = 1;
    start("search common\n", "good");
    CHECK(until("analog.status", "state=digital"));
    end();
    CHECK(!g_stocks && !g_loads && !g_quiet && has("radio", boot));
    gone("flying");

    g_arm_at_stock = 1;                 /* flight starts while returning to stock */
    start(R5, "good");
    CHECK(until("analog.status", "state=digital"));
    end();
    CHECK(g_stocks == 1 && !g_loads && has("radio", boot));
    g_arm_at_stock = 0;
    gone("flying");

    file("radio", boot);
    g_stop_at_stock = 1;
    start(R5, "good");
    CHECK(until("analog.status", "state=recovery"));
    end();
    CHECK(!g_rc && g_stocks == 1 && !g_loads && has("radio", boot) && has("analog.conf", "mode=1"));
    g_stop_at_stock = 0;

    file("radio", boot);
    g_digital_at_stock = 1;             /* a newer command supersedes the resume */
    start(R5, "good");
    CHECK(until("analog.status", "state=digital"));
    end();
    CHECK(!g_rc && g_stocks == 1 && !g_loads && !has("radio", boot));
    g_digital_at_stock = g_inherited = 0;
}
static void n3_failed_viewer_is_never_reused(void) {
    if (TG_CP_LAYOUT != 2) return;
    g_stock_fails = 1;
    start(R5, "crash");
    pthread_join(T, NULL);
    CHECK(g_rc && g_loads == 1 && g_stocks == 1 && g_stock_waits == 1 && !g_quiet);
    CHECK(has("analog.status", "state=failed") && has("radio", "-"));
    g_stock_fails = 0;
    start(NULL, "good");
    pthread_join(T, NULL);
    CHECK(!g_rc && !has("radio", "-"));

    start(R5, "falls");
    CHECK(until("analog.status", "name=R5"));
    file("flying", "");
    file("analog.cmd", R6);
    CHECK(until("analog.status", "state=digital"));
    end();
    CHECK(!g_stocks && g_loads == 1 && has("radio", "-") && !g_quiet);
    gone("flying");
    start(NULL, "good");
    pthread_join(T, NULL);
    CHECK(!g_rc && !has("radio", "-"));

    g_arm_at_stock = 1;              /* recheck flight after a new search displaces the dying viewer */
    start(R5, "falls");
    CHECK(until("analog.status", "name=R5"));
    file("analog.cmd", "search common\n");
    CHECK(until("analog.status", "state=digital"));
    end();
    CHECK(g_loads == 1 && g_stock_waits == 1 && !has("radio", "-") && !has("scan-results.txt", "common"));
    g_arm_at_stock = 0;
    gone("flying");

    start(R5, "deaf");               /* a forced kill for the list also restores before pausing */
    CHECK(until("analog.status", "name=R5"));
    int fd = open(F.list, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    CHECK(fd >= 0 && flock(fd, LOCK_EX) == 0);
    CHECK(until("analog.status", "state=paused"));
    CHECK(g_loads == 1 && g_stock_waits == 1 && !g_hooked && !g_quiet && !has("radio", "-"));
    close(fd);
    CHECK(until("analog.status", "name=R5") && g_loads == 2 && g_stocks_at_second_load == 1);
    end();
    CHECK(!g_rc && g_stocks == 2 && !has("radio", "-"));
}
static void only_one(void) {
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    volatile int q = 0;
    const pid_t pid = fork();
    CHECK(pid >= 0);
    if (pid == 0) {
        const int before = dup(STDERR_FILENO);
        close(before);
        const int rc = service(g_dir, "/proc/self/exe", "hook", &q);
        _exit(rc == 0 && g_stocks == 0 && dup(STDERR_FILENO) == before ? 0 : 1);
    }
    int st = 1;
    while (waitpid(-1, &st, 0) < 0 && errno == EINTR) { }
    CHECK(WIFEXITED(st) && WEXITSTATUS(st) == 0);
    CHECK(has("radio", "-"));
    end();
}

/* After 20 MHz the radio gives 10 MHz nothing until it is loaded again */
static void narrow_after_wide_gets_a_fresh_radio(void) {
    start(R5, "good");                          /* 20 MHz: no settings file */
    CHECK(until("analog.status", "name=R5") && g_loads == 1);
    file("analog.cmd", "search all\n");
    CHECK(until("analog.status", "searched") && g_loads == 2);
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6") && g_loads == 2);
    file("settings.conf", "bandwidth=10 MHz\n");
    for (int i = 0; i < 400 && g_loads < 3; i++) usleep(5000);
    CHECK(g_loads == 3 && until("analog.status", "name=R6"));
    file("analog.cmd", "search all\n");        /* 10 MHz after 10 MHz: the same radio */
    CHECK(until("analog.status", "searched") && g_loads == 3);
    end();
    gone("settings.conf");
}
static void search_without_samples_gets_a_fresh_radio(void) {
    gone("scan-results.txt.deaf");
    start("search all\n", "deaf-once");
    CHECK(until("analog.status", "searched") && g_loads == 2);
    end();
    gone("scan-results.txt.deaf");
}

static void list_gets_the_plane(void) {
    char p[128];
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    snprintf(p, sizeof p, "%s/%s", g_dir, SERVICE_LIST);
    int fd = open(p, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    CHECK(flock(fd, LOCK_EX) == 0 && until("analog.status", "state=paused"));
    file("analog.cmd", R6);                     /* chosen with the list still open */
    usleep(60000);
    CHECK(has("analog.status", "state=paused"));
    close(fd);                                  /* closed, or died */
    CHECK(until("analog.status", "name=R6") && g_loads == 1 && g_stocks == 0);
    fd = open(p, O_RDWR | O_CLOEXEC);
    CHECK(flock(fd, LOCK_EX) == 0);
    file("analog.cmd", "search all\n");         /* a search needs no plane */
    CHECK(until("analog.status", "searched"));
    end();
    CHECK(g_stocks == 1);
    close(fd);
}

static int quiet_comes(void) { for (int i = 0; i < 400 && !g_quiet; i++) usleep(5000); return g_quiet; }
static void module_is_quiet_while_analog_is_on(void) {
    start(R5, "good");
    CHECK(quiet_comes());
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6") && g_quiet && g_quiets == 1);
    file("analog.cmd", "set-mode digital\n");
    pthread_join(T, NULL);
    CHECK(!g_quiet);
    start("search all\n", "good");
    CHECK(quiet_comes());
    end();
    CHECK(!g_quiet);
    start(R5, "crash");
    pthread_join(T, NULL);
    CHECK(g_rc == 1 && !g_quiet);
    g_full = 1;                 /* the UI ended while it recorded */
    start(R5, "good");
    CHECK(quiet_comes() && g_full);
    end();
    CHECK(!g_full);
    g_full_late = 1;            /* the UI started a recording while the service was ending */
    start(R5, "good");
    CHECK(quiet_comes());
    end();
    CHECK(g_stocks == 1 && !g_full);
    g_full_late = 0;
    CHECK(!g_late);             /* before the radio, which may take longer than tgd waits */
}
static void module_is_left_to_the_updater_at_the_start(void) {
    g_up = TG_GFSK_UP_MS - 1;
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    usleep(60000);
    CHECK(!g_quiets);
    g_up = TG_GFSK_UP_MS;
    CHECK(quiet_comes());
    end();
    g_up = 1000000;
}
static void module_comes_back_after_a_killed_service(void) {
    char b[64];
    get("/proc/sys/kernel/random/boot_id", b, sizeof b);
    file("radio", b);
    g_quiet = 1;
    start(NULL, "good");
    pthread_join(T, NULL);
    CHECK(!g_quiet);
}
static void module_comes_back_for_an_armed_aircraft(void) {
    char b[64];
    get("/proc/sys/kernel/random/boot_id", b, sizeof b);
    file("radio", b);                               /* a killed service's, its module still quiet */
    g_quiet = 1;
    g_arms = g_linked = 1; g_load_fails = 100;
    start(R5, "good");
    pthread_join(T, NULL);
    /* The mock arms during the failed load. N3 already recovered the old
     * session before the load, but must not touch the radio after arming. */
    CHECK(g_stocks == (TG_CP_LAYOUT == 2) && g_stocks == g_stocks_at_first_load && !g_quiet);
    CHECK(g_loads == 1 && has("radio", b));
    g_arms = g_linked = g_load_fails = 0;
    gone("flying"); gone("radio");
}
static void module_that_stays_is_no_reason_to_stop(void) {
    g_quiet_fails = 1;
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    usleep(100000);
    CHECK(g_quiets == 1 && until("analog.status", "name=R5"));
    end();
    CHECK(g_rc == 0);
    g_quiet_fails = 0;
}

int radio_stock_checked(const volatile int *stop) {
    CHECK(stop != NULL);
    return radio_stock(1) || no_stock_proof || g_hooked ? -1 : 0;
}

static void normal_mrs_lifetime(void) {
    if (TG_CP_LAYOUT != 2) return;
    no_stock_proof = 0; g_mrs_prepares = g_mrs_fail = 0;
    file("settings.conf", "bandwidth=10 MHz\nantennas=All four\ncp_offload=1\nmrc_engine=DSP (experimental)\n");
    start(R5, "good");
    CHECK(until("analog.status", "engine=-E"));
    CHECK(g_mrs_prepares == 1 && !g_mrs_wide && g_loads == 1 && !g_stocks);
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6"));
    CHECK(g_mrs_prepares == 2 && g_loads == 2 && g_stocks_at_second_load == 1);
    file("analog.cmd", "set-mode digital\n");
    pthread_join(T, NULL);
    CHECK(!g_rc && g_stocks == 2 && files_missing(F.radio));

    file("settings.conf", "bandwidth=20 MHz\nantennas=All four\ncp_offload=1\nmrc_engine=DSP (experimental)\n");
    g_mrs_prepares = 0;
    start(R5, "ceva-fails");
    CHECK(until("analog.status", "engine=-e"));
    CHECK(g_mrs_prepares == 1 && g_mrs_wide && g_loads == 2 && g_stocks_at_second_load == 1);
    file("analog.cmd", "set-mode digital\n");
    pthread_join(T, NULL);
    CHECK(!g_rc && files_missing(F.radio));

    /* A newer digital request during startup wins before any viewer can run. */
    g_leave_during_prepare = 1;
    g_mrs_prepares = 0;
    start(R5, "good");
    CHECK(until("analog.status", "state=digital"));
    end();
    CHECK(!g_rc && g_mrs_prepares == 1 && g_loads == 1 && g_stocks == 1 && files_missing(F.radio));
    g_leave_during_prepare = 0;

    g_mrs_prepares = 0;
    file("settings.conf", "bandwidth=10 MHz\nantennas=All four\ncp_offload=1\nmrc_engine=CPU\n");
    start(R5, "good");
    CHECK(until("analog.status", "engine=CP"));
    file("settings.conf", "bandwidth=10 MHz\nantennas=All four\ncp_offload=1\nmrc_engine=DSP (experimental)\n");
    CHECK(until("analog.status", "engine=-E"));
    CHECK(g_mrs_prepares == 1 && g_stocks_at_second_load == 1);
    file("settings.conf", "bandwidth=10 MHz\nantennas=All four\ncp_offload=1\nmrc_engine=CPU\n");
    CHECK(until("analog.status", "engine=CP"));
    CHECK(g_mrs_prepares == 1 && g_stocks >= 2);
    file("analog.cmd", "set-mode digital\n");
    pthread_join(T, NULL);
    CHECK(!g_rc && files_missing(F.radio));

    file("settings.conf", "bandwidth=10 MHz\nantennas=All four\ncp_offload=1\nmrc_engine=DSP (experimental)\n");
    g_mrs_fail = 1; g_mrs_prepares = 0;
    start(R5, "good");
    CHECK(until("analog.status", "engine=-e"));
    CHECK(g_mrs_prepares == 1 && g_loads == 2 && g_stocks_at_second_load == 1);
    file("analog.cmd", "set-mode digital\n");
    pthread_join(T, NULL);
    CHECK(!g_rc && files_missing(F.radio));
    no_stock_proof = 1;
    start(R5, "good");
    pthread_join(T, NULL);
    CHECK(g_rc && g_loads == 1 && radio_owner_read(F.radio) == OWNER_BLOCKED);
    no_stock_proof = 0;
    start(R5, "good");
    pthread_join(T, NULL);
    CHECK(g_rc && !g_stocks && !g_loads && has("analog.status", "state=blocked"));
    gone("radio");
    g_mrs_fail = 0;
    gone("settings.conf");
}
static void n3_recovery_guards(void) {
    if (TG_CP_LAYOUT != 2) return;
    file("settings.conf", CFG_CEVA);
    const char *bad[] = {"", "12345678-1234-4321\n", "12345678-1234-4321-8123-123456789abz\n",
                         "12345678-1234-4321-8123-123456789abc\nextra", "dsp \n"};
    for (unsigned i = 0; i < sizeof bad / sizeof *bad; ++i) {
        file("radio", bad[i]);
        start(R5, "good");
        pthread_join(T, NULL);
        CHECK(g_rc && !g_loads && !g_stocks && radio_owner_read(F.radio) == OWNER_UNKNOWN);
        CHECK(has("radio", bad[i]) && has("analog.status", "state=recovery"));
    }
    gone("radio");
    CHECK(!mkdir(F.radio, 0700));
    start("search common\n", "good");
    pthread_join(T, NULL);
    CHECK(g_rc && !g_loads && !g_stocks && radio_owner_read(F.radio) == OWNER_UNKNOWN);
    CHECK(!rmdir(F.radio));

    /* A retune requires the matching STOP, even if the stock probe succeeds.
     * Reopening the service without a reboot must not clear the block. */
    fail_stop = 1;
    stops = cancelled = 0;
    start(R5, "good");
    CHECK(until("analog.status", "engine=-E"));
    CHECK(radio_owner_read(F.radio) == OWNER_DSP);
    file("analog.cmd", R6);
    pthread_join(T, NULL);
    CHECK(g_rc && g_stocks == 1 && g_loads == 1 && stops == 1 && !cancelled);
    CHECK(radio_owner_read(F.radio) == OWNER_BLOCKED);
    fail_stop = 0;
    file("settings.conf", CFG_CP);
    start(R6, "good");
    pthread_join(T, NULL);
    CHECK(g_rc && !g_loads && !g_stocks && has("analog.status", "state=blocked"));
    file("radio", "blocked 12345678-1234-4321-8123-123456789abc\n");
    start(R6, "good");
    CHECK(until("analog.status", "engine=CP"));
    end();
    CHECK(!g_rc && files_missing(F.radio));

    /* A dead service cannot establish who last wrote the mailbox. */
    CHECK(!radio_owner_write(F.radio, OWNER_DSP));
    start("search common\n", "good");
    pthread_join(T, NULL);
    CHECK(g_rc && !g_loads && g_stocks == 1 && radio_owner_read(F.radio) == OWNER_BLOCKED);
    gone("radio");

    /* Indeterminate trigger delivery must not retry with CP. */
    file("settings.conf", CFG_CEVA);
    g_mrs_fail = MRS_UNCERTAIN;
    start(R5, "good");
    pthread_join(T, NULL);
    CHECK(g_rc && g_stocks == 1 && g_loads == 1 && radio_owner_read(F.radio) == OWNER_BLOCKED);
    g_mrs_fail = 0;
    gone("radio");

    /* On a requested shutdown save mode and flag the outstanding stock check. */
    stops = 0;
    start(R5, "good");
    CHECK(until("analog.status", "engine=-E"));
    end();
    CHECK(!g_rc && stops == 1 && g_stocks == 1 && !g_stock_waits);
    CHECK(has("analog.conf", "mode=1") && has("analog.status", "state=recovery"));
    CHECK(radio_owner_read(F.radio) == OWNER_RADIO);
    no_stock_proof = 1;
    start(R5, "good");
    pthread_join(T, NULL);
    CHECK(g_rc && !g_loads && g_stock_waits == 1 && radio_owner_read(F.radio) == OWNER_BLOCKED);
    no_stock_proof = 0;
    start("set-mode digital\n", "good");
    pthread_join(T, NULL);
    CHECK(g_rc && !g_stock_waits && has("analog.status", "state=blocked"));
    gone("radio");
    gone("settings.conf");
}

static void n3_load_settings_change(void) {
    if (TG_CP_LAYOUT != 2) return;
    for (int to_ceva = 0; to_ceva <= 1; ++to_ceva) {
        g_mrs_prepares = 0;
        file("settings.conf", to_ceva ? CFG_CP : CFG_CEVA);
        flip_at_load = to_ceva ? 1 : 2;
        start(R5, "good");
        CHECK(until("analog.status", to_ceva ? "engine=-E" : "engine=CP"));
        CHECK(!flip_at_load && g_mrs_prepares == to_ceva && g_loads == 2 && g_stocks_at_second_load == 1);
        file("analog.cmd", "set-mode digital\n");
        pthread_join(T, NULL);
        CHECK(!g_rc && files_missing(F.radio));
    }
    /* The viewer checks again across exec, including a latched fallback. */
    analog_settings_t s;
    settings_read(g_settings, &s);
    CHECK(!settings_engine_matches(&s, 0, 0) && settings_engine_matches(&s, 0, 1));
    CHECK(!settings_engine_matches(&s, 20, 0) && settings_engine_matches(&s, 10, 0));
    s.ceva_mrc = 0;
    CHECK(settings_engine_matches(&s, 0, 0) && !settings_engine_matches(&s, 10, 0) &&
          !settings_engine_matches(&s, 0, 1));

    cancelled = 0;
    g_leave_during_prepare = 1;
    start(R5, "good");
    pthread_join(T, NULL);
    CHECK(!g_rc && cancelled == 1 && g_stocks == 1 && files_missing(F.radio));
    g_leave_during_prepare = 0;
    gone("settings.conf");
}

int main(int argc, char **argv) {
    if (argc > 1) return child(argc, argv);
    signal(SIGUSR1, on_quit);
    if (!freopen("/dev/null", "w", stderr)) return 1;
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-service-XXXXXX");
    if (!mkdtemp(g_dir)) return 1;
    snprintf(g_settings, sizeof g_settings, "%s/settings.conf", g_dir);
    setenv("SETTINGS", g_settings, 1);
    snprintf(g_panel, sizeof g_panel, "%s/panel", g_dir);
    setenv("PANEL", g_panel, 1);
    giving_up_keeps_unknown_keys();
    log_stays_small(); log_stays_small_while_viewing(); linked_radio_is_loaded_again(); no_command_is_lost(); half_a_command_is_taken_back(); giving_up_spares_a_newer_choice(); an_armed_aircraft_keeps_its_radio(); nor_is_it_taken_by_a_second_try(); commands(); view_retune_leave(); a_clock_that_stays_is_no_reason_to_stop(); search_then_choose(); live_spectrum_then_choose(); live_spectrum_no_ipc_keeps_mode(); live_spectrum_stops_when_requester_gone(); crashes_end_in_digital(); hang_is_restarted();
    stop_always_restores(); radio_that_does_not_load(); after_a_killed_service(); only_one(); list_gets_the_plane();
    n3_recovers_before_any_resume(); n3_failed_viewer_is_never_reused();
    narrow_after_wide_gets_a_fresh_radio(); search_without_samples_gets_a_fresh_radio();
    module_is_quiet_while_analog_is_on(); module_is_left_to_the_updater_at_the_start(); module_comes_back_after_a_killed_service();
    module_comes_back_for_an_armed_aircraft(); module_that_stays_is_no_reason_to_stop();
    normal_mrs_lifetime(); n3_recovery_guards(); n3_load_settings_change();
    char c[100];
    snprintf(c, sizeof c, "rm -rf %s", g_dir);
    if (system(c) != 0) fails++;
    puts(fails ? "FAILED" : "ok");
    return fails != 0;
}
