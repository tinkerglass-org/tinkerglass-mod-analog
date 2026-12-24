// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef ANALOG_LAB_STREAM_H
#define ANALOG_LAB_STREAM_H

#include "../../../view/fm_cvbs_demod.h"
#include "../../../view/picture.h"

/* COMPARE runs the original field method on A and a row method on B.
 * Other modes keep A as upstream. The reference is always independent. */
enum { STREAM_BASE, STREAM_TRIAL, STREAM_FIELD, STREAM_ROWS, STREAM_COMPARE };
typedef struct {
    uint64_t pieces, batches, rows, late_batches, late_rows;
    uint64_t fields, skipped_fields, lost_samples, state_bytes;
    double decode_us, filter_us, trial_us;
    double decode_p99_us, decode_max_us, filter_p99_us, filter_max_us;
    double trial_p99_us, trial_max_us;
    double buffer_mean_us, buffer_max_us, late_max_us, lead_us;
    uint64_t blocked_rows, pending_peak, row_state_bytes, trial_calls;
    double buffer_p99_us, latency_mean_us, latency_p99_us, latency_max_us;
} stream_stats_t;

void stream_reset(int mode, float strength, double lead_us);
void stream_clear_stats(void); /* warm-up ends, histories and stream positions remain */
double stream_interval_us(int i); /* mean since previous call, -1 if no output */
void stream_stats(int i, stream_stats_t *out);

/* A=0, B=1, clean=2. Input is 15.36 MS/s phase8. 'lost' samples precede
 * this packet. Returns field boundaries crossed (including during a skip)
 * or -1 for an invalid stream index, length or missing sample buffer. */
int stream_push(int i, const uint8_t *phase, int n, uint32_t lost);
const fm_cvbs_demod_t *stream_decoder(int i);
uint64_t stream_samples(int i);
uint64_t stream_fields(int i);
uint64_t stream_last(int i); /* exclusive end of last completion piece, in samples */

/* The previous completed NV12 picture remains readable during growth of
 * the next one. Planes are PIC_W x PIC_H, stride PIC_W. */
const uint8_t *stream_y(int i);
const uint8_t *stream_uv(int i);
int stream_height(int i); /* presented source lines, 0 until the first field */

#endif
