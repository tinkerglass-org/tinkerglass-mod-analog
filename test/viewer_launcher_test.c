// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include <string.h>
#include "../viewer_launcher.c"
#include "../view/lease_root.h"
#if TG_CP_LAYOUT == 2
#include "../view/trim.c"
#endif

static char hook[] = "/files/assets/radio_hook.bin";
static char *env[] = { "PATH=/untrusted", NULL };
static int calls;

int __wrap_execve(const char *path, char *const argv[], char *const envp[]) {
#if TG_CP_LAYOUT == 1
    assert(!strcmp(path, "/files/bin/analog_view"));
#else
    assert(!strcmp(path, "/vendor/tg_analog_analog_view"));
#endif
    assert(!strcmp(path, argv[0]) && !strcmp(argv[1], "serve"));
    assert(argv[2] == hook && !argv[3] && envp == env);
    calls++;
    return -1;
}

int main(void) {
    assert(setenv("TG_RUN_ROOT", "/temporary", 1) == 0);
#if TG_CP_LAYOUT == 2
    assert(!strcmp(screen_lease_root(), TG_PATH_RUN));
    assert(TG_PANEL_FIXED && trim_open() == -1 && trim_back() == -1);
#else
    assert(!strcmp(screen_lease_root(), "/temporary"));
#endif
    unsetenv("TG_RUN_ROOT");
    assert(!strcmp(screen_lease_root(), TG_PATH_RUN));
    assert(!viewer_prepare(NULL) && !viewer_prepare("relative"));
#if TG_CP_LAYOUT == 1
    char large[512];
    memset(large, '/', sizeof large - 1);
    large[sizeof large - 1] = 0;
    assert(!viewer_prepare(large));
#endif
    assert(viewer_prepare("/files"));
    viewer_launch(hook, env);
    assert(calls == 1);
    return 0;
}
