// SPDX-License-Identifier: AGPL-3.0-or-later
/* Offline FM-S8 timeline. Observe the actual active-line color decision. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../view/fm_cvbs_demod.h"
#include "../view/pigeon_repeat.h"
#include "../view/pigeon_stream.h"

static unsigned rows, color, vertical, hlock, row_rewinds;
static int last_y = -1;
static uint32_t last_field;
static void active_line(const fm_cvbs_demod_t *d, int y, int chroma) {
    if (last_field == d->frames_completed && last_y >= y) ++row_rewinds;
    last_y = y;
    last_field = d->frames_completed;
    ++rows;
    color += !!chroma;
    vertical += !!d->v_locked;
    hlock += !!d->hsync_locked;
}
#define CVBS_TRACE_ACTIVE_LINE active_line
#include "../view/fm_cvbs_demod.c"

int main(int argc, char **argv) {
    if (argc != 1 && !(argc == 2 && !strcmp(argv[1],"--invert"))) return 2;
    static fm_cvbs_demod_t d;
    static pigeon_history_t history;
    fm_cvbs_init(&d, PIGEON_RATE, 1);
    d.recover_line_period = 1;
    d.despike = CVBS_CLICK_IMPULSES;
    d.steady_black = 1;
    d.invert_fm = argc == 2;
    uint8_t at = 0, phase[5120];
    int8_t samples[sizeof phase];
    uint64_t processed = 0, start = 0;
    uint32_t lines = 0, hits = 0, fields = 0, vsync = 0, skipped = 0, pending = 0;
    puts("start_sample,end_sample,lines,on_time,fields,vsyncs,active_rows,hlocked_rows,vlocked_rows,color_rows,row_rewinds,repeat_samples");
    size_t n;
    do {
        n = fread(samples,1,sizeof samples,stdin);
        if (ferror(stdin)) return 2;
        if (n && pigeon_repeated(&history,samples,(unsigned)n)) {
            pending = UINT32_MAX - pending < n ? UINT32_MAX : pending + (unsigned)n;
            skipped += (unsigned)n;
        } else if (n) {
            if (pending) fm_cvbs_skip(&d,pending);
            pending = 0;
            at = pigeon_phase(at,samples,phase,(unsigned)n);
            fm_cvbs_process_phase8(&d,phase,(unsigned)n);
        }
        processed += n;
        if (processed > start && (processed-start == PIGEON_RATE/50 || n < sizeof samples)) {
            printf("%llu,%llu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
                   (unsigned long long)start,(unsigned long long)processed,
                   d.line_ctr-lines,d.hsync_on_time-hits,d.frames_completed-fields,d.vsync_count-vsync,
                   rows,hlock,vertical,color,row_rewinds,skipped);
            start=processed; lines=d.line_ctr; hits=d.hsync_on_time;
            fields=d.frames_completed; vsync=d.vsync_count;
            rows=color=vertical=hlock=row_rewinds=skipped=0;
        }
    } while (n == sizeof samples);
    return processed ? 0 : 2;
}
