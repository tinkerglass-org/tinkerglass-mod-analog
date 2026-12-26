// SPDX-License-Identifier: AGPL-3.0-or-later
/* Exercise load.c against a local reset pin, fake sysfs and a fake agent.
 * No USB device, real Android property or firmware file is used. */
#include <assert.h>
#include <sys/stat.h>
#include <unistd.h>
#include "tg_contract.h"
#undef TG_PATH_RADIO_POWER_1
#undef TG_PATH_RADIO_POWER_2
#undef TG_PATH_RADIO_RESET
#undef TG_PATH_USB_SYSFS
#undef TG_PATH_USB_NODES
#define TG_PATH_RADIO_POWER_1 "unused1"
#define TG_PATH_RADIO_POWER_2 "unused2"
#define TG_PATH_RADIO_RESET "pin"
#define TG_PATH_USB_SYSFS "devices"
#define TG_PATH_USB_NODES "nodes"
#define PROP_VALUE_MAX 92
int __system_property_set(const char *, const char *);
int __system_property_get(const char *, char *);
static int tick(useconds_t us);
#define usleep tick
#include "../view/load.c"
#undef usleep

enum { GOOD, NO_ROM, NO_LOADER, OLD_RADIO, NO_NODE, AGENT_STUCK, AGENT_DIED, NO_INTERFACE, CANCEL, CANCEL_LOADER };
static int scenario, running, starts, probes;
static volatile int quit;
static void put(const char *name, const char *s) {
    FILE *f = fopen(name, "w");
    assert(f && fputs(s, f) >= 0 && !fclose(f));
}
uint64_t now_us(void) {
    static uint64_t t;
    return t += 1000000;
}
static int tick(useconds_t us) {
    if (running && us == 50000) {
        put("devices/radio/idVendor", "2ca3");
        put("devices/radio/idProduct", "1020");
    } else if (!running && us == 20000) {
        if (scenario != OLD_RADIO) put("devices/radio/idProduct", scenario == NO_ROM ? "0000" : "0040");
        if (scenario == CANCEL) quit = 1;
    }
    return 0;
}
int __system_property_set(const char *key, const char *v) {
    assert(!strcmp(key, AGENT));
    if (*v == '1') {
        ++starts;
        running = 1;
        if (scenario == CANCEL_LOADER) quit = 1;
        put("devices/radio/idVendor", scenario == NO_LOADER ? "2ca3" : "18d1");
        put("devices/radio/idProduct", scenario == NO_LOADER ? "1020" : "d00d");
    } else if (scenario != AGENT_STUCK) running = 0;
    return 0;
}
int __system_property_get(const char *key, char *v) {
    assert(!strcmp(key, AGENT_SVC));
    strcpy(v, running ? "running" : "stopped");
    return (int)strlen(v);
}
int radio_interface_ready(int fd) {
    assert(fd >= 0 && running && starts == 1);
    ++probes;
    if (scenario == AGENT_DIED) running = 0;
    return scenario != NO_INTERFACE;
}
int main(void) {
    assert(!mkdir("devices", 0700) && !mkdir("devices/radio", 0700));
    assert(!mkdir("nodes", 0700) && !mkdir("nodes/001", 0700));
    put("devices/radio/idVendor", "2ca3");
    put("devices/radio/busnum", "1");
    put("devices/radio/devnum", "2");
    put("pin", "1");
    for (scenario = GOOD; scenario <= CANCEL_LOADER; scenario++) {
        put("devices/radio/idVendor", "2ca3");
        put("devices/radio/idProduct", "1020");
        if (scenario == NO_NODE) assert(!unlink("nodes/001/002"));
        else put("nodes/001/002", "");
        starts = probes = quit = 0;
        running = 1;
        int rc = radio_stock_checked(&quit);
        assert(starts == 1);
        assert(rc == (scenario == GOOD ? 0 : scenario >= CANCEL ? 1 : -1));
        assert(probes == (scenario == GOOD || scenario == AGENT_DIED || scenario == NO_INTERFACE));
        assert(quit == (scenario >= CANCEL));
    }
    return 0;
}
