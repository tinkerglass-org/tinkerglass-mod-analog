// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef ANALOG_LEASE_ROOT_H
#define ANALOG_LEASE_ROOT_H
#include <stdlib.h>
#include "tg_contract.h"
#include "../gen/tg_analog_contract.h"

/* Only Goggles 3 supports a temporary runtime. The N3 lease always
 * belongs to the installed display service. */
static inline const char *screen_lease_root(void) {
#if TG_CP_LAYOUT == 1
    const char *root = getenv("TG_RUN_ROOT");
    if (root && *root) return root;
#endif
    return TG_PATH_RUN;
}
#endif
