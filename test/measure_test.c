// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../view/measure.h"
#include <stdlib.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("line %d: %s\n", __LINE__, #c); } } while (0)

static int commas(const char *s) { int n = 0; for (; *s; s++) n += *s == ','; return n; }
static int there(const char *p) { return access(p, F_OK) == 0; }
static int is(const char *path, const char *want) {
    char b[4096];
    FILE *f = fopen(path, "r");
    if (!f) return 0;
    b[fread(b, 1, sizeof b - 1, f)] = 0;
    fclose(f);
    return !strcmp(b, want);
}

int main(int argc, char **argv) {
    if (argc != 2) return 2;
    setenv("TZ", "UTC", 1);
    char *row = g_measure.row, want[1024], old[310];
    measure_t m = { .at = 1765700000, .mhz = 5800, .pal = 1, .fields = 49.96, .synced = 98, .rows = 1, .lat = 1.254, .lat_max = 3.5,
                    .dropped = 2, .signal_db = -71, .noise = 4.25, .ant = { -71, -74.5, -90.04, -80 } };
    measure_row(row, sizeof g_measure.row, &m);
    CHECK(!strcmp(row, "2025-12-14 08:13:20,5800,PAL,50.0,98,rows,1.25,3.50,2,-71,4.2,-71.0,-74.5,-90.0,-80.0\n"));
    CHECK(commas(row) == commas(MEASURE_HEADER));
    /* nothing shown, not all four antennas: empty, and as many columns */
    m.pal = m.rows = 0; m.lat = m.lat_max = NAN;
    for (int a = 0; a < 4; a++) m.ant[a] = NAN;
    measure_row(row, sizeof g_measure.row, &m);
    CHECK(!strcmp(row, "2025-12-14 08:13:20,5800,NTSC,50.0,98,fields,,,2,-71,4.2,,,,\n"));
    CHECK(commas(row) == commas(MEASURE_HEADER));

    measure_look();                     /* no status file, no flag to look for */
    CHECK(!measure_on());
    snprintf(g_measure.flag, sizeof g_measure.flag, "%s/measure", argv[1]);
    snprintf(g_measure.csv, sizeof g_measure.csv, "%s/measure.csv", argv[1]);
    measure_look();
    CHECK(!measure_on() && !there(g_measure.csv));
    fclose(fopen(g_measure.flag, "w"));
    measure_look();
    CHECK(measure_on() && !there(g_measure.csv));

    measure_write(); measure_write();
    snprintf(want, sizeof want, "%s%s%s", MEASURE_HEADER, row, row);
    CHECK(is(g_measure.csv, want));
    /* a full file makes room, and the new one has its header */
    CHECK(truncate(g_measure.csv, LATER_APPEND_MAX + 1) == 0);
    measure_write();
    snprintf(old, sizeof old, "%s.1", g_measure.csv);
    snprintf(want, sizeof want, "%s%s", MEASURE_HEADER, row);
    CHECK(there(old) && is(g_measure.csv, want));

    unlink(g_measure.flag);
    measure_look();
    CHECK(!measure_on());
    return fails != 0;
}
