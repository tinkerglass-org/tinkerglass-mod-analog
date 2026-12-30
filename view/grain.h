// SPDX-License-Identifier: AGPL-3.0-or-later
/* Grain out of the level parts of a noisy picture (setting grain_filter), within each field: after field_calm, for what the
 * frame before cannot take out. Where something moves field_calm leaves more than this is set for, and some of it stays.
 *
 * A stretch of a line goes halfway to the line above where the two differ by no more than noise, and then halfway to its
 * own low-pass where what it has over that is no more than noise. An edge, a letter or a branch differs by more
 * and stays as it is. How much is noise comes from field_calm (f->tip). No later line is needed: no delay. */
#ifndef ANALOG_GRAIN_H
#define ANALOG_GRAIN_H
#include "picture.h"

#define GRAIN_EDGE 16           /* room either side of a line, for the low-pass and for whole vectors */

typedef struct {
    int above;                          /* y holds the line above */
    uint8_t y[GRAIN_EDGE + FIELD_W + GRAIN_EDGE];       /* the last line, after its step towards the one above it */
} grain_t;
void field_grain(grain_t *g, field_t *f, int line0, int line1);   /* lines in order; line0 == 0 begins a field */
extern int g_grain;                     /* the setting grain_filter */
#endif
