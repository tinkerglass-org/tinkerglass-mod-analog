// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * Measurement log for latency and range tests, off unless its flag file is there: a CSV row a second with what
 * radio.log does not have (the viewer's own latency, the fields it dropped) and its level and noise at that rate.
 *
 *   touch measure (beside analog.status)      on within a second or so; rm: off
 *   measure.csv                               the rows; renamed to .1 once it passes LATER_APPEND_MAX
 *
 * Both the look for the flag and the writing are done by later.h's thread.
 */
#ifndef ANALOG_MEASURE_H
#define ANALOG_MEASURE_H
#include "later.h"
#include <math.h>
#include <time.h>

#define MEASURE_HEADER "time,freq_mhz,standard,fields_s,synced_pct,path,latency_ms,latency_max_ms,dropped,signal_db,noise_pct," \
                       "ant1_db,ant2_db,ant3_db,ant4_db\n"

typedef struct {
    time_t at;
    int mhz, pal;
    double fields; unsigned synced;     /* a second; % of them with a clear picture */
    int rows;                           /* what the latency is of. 1: rows, from the air to the panel, but for the radio's
                                         * constant delay; 0: whole fields, from their last samples to the display's queue */
    double lat, lat_max;                /* ms; NAN: nothing was shown */
    unsigned dropped;                   /* fields: no room for them, no screen buffer, or skipped by the display */
    int signal_db;                      /* as in radio.log: not an RSSI */
    double noise;                       /* % */
    double ant[4];                      /* dB, the strongest has signal_db; NAN: not all four are heard */
} measure_t;

static struct {
    char flag[300], csv[300], row[256];
    int on;                             /* atomic: the flag was there at the last look */
} g_measure;

static int measure_on(void) { return __atomic_load_n(&g_measure.on, __ATOMIC_RELAXED); }

/* On later.h's thread */
static void measure_look(void) {
    __atomic_store_n(&g_measure.on, g_measure.flag[0] && access(g_measure.flag, F_OK) == 0, __ATOMIC_RELAXED);
}

/* ",value", or "," for NAN */
static void measure_num(char *out, size_t n, const char *f, double v) {
    const size_t k = strlen(out);
    if (isnan(v)) snprintf(out + k, n - k, ",");
    else snprintf(out + k, n - k, f, v);
}

static void measure_row(char *out, size_t n, const measure_t *m) {
    struct tm tm;
    localtime_r(&m->at, &tm);
    const size_t k = strftime(out, n, "%Y-%m-%d %H:%M:%S", &tm);
    snprintf(out + k, n - k, ",%d,%s,%.1f,%u,%s", m->mhz, m->pal ? "PAL" : "NTSC", m->fields, m->synced, m->rows ? "rows" : "fields");
    measure_num(out, n, ",%.2f", m->lat);
    measure_num(out, n, ",%.2f", m->lat_max);
    const size_t e = strlen(out);
    snprintf(out + e, n - e, ",%u,%d,%.1f", m->dropped, m->signal_db, m->noise);
    for (int a = 0; a < 4; a++) measure_num(out, n, ",%.1f", m->ant[a]);
    const size_t z = strlen(out);
    snprintf(out + z, n - z, "\n");
}

/* On later.h's thread: each file begins with the header */
static void measure_write(void) {
    struct stat st;
    if (stat(g_measure.csv, &st) != 0 || !st.st_size || st.st_size > LATER_APPEND_MAX) later_write(g_measure.csv, MEASURE_HEADER, 1);
    later_write(g_measure.csv, g_measure.row, 1);
}
#endif
