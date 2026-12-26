// SPDX-License-Identifier: AGPL-3.0-or-later
/* Prepare in the parent. After fork only execve is needed. The hook is
 * always a data argument. N3 can only launch the fixed vendor binary. */
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "tg_contract.h"
#include "gen/tg_analog_contract.h"

#if TG_CP_LAYOUT == 1
static char viewer[300];
#elif TG_CP_LAYOUT == 2
static const char viewer[] = TG_PATHS_VIEW_BIN;
#else
#error Unsupported Analog viewer layout
#endif

int viewer_prepare(const char *files) {
    if (!files || files[0] != '/' || strcmp(TG_PLATFORM, TG_PATHS_PLATFORM)) return 0;
#if TG_CP_LAYOUT == 1
    if (strcmp(TG_PATHS_VIEW_BIN, "bin/analog_view")) return 0;
    int n = snprintf(viewer, sizeof viewer, "%s/" TG_PATHS_VIEW_BIN, files);
    return n > 0 && n < (int)sizeof viewer;
#else
    return !strcmp(viewer, TG_PATH_VENDOR_MOUNT "/tg_analog_analog_view");
#endif
}

void viewer_launch(char *hook, char *const env[]) {
    char *argv[] = { (char *)viewer, (char *)"serve", hook, NULL };
    execve(viewer, argv, env);
}
