// SPDX-License-Identifier: AGPL-3.0-or-later
/* The finder (finder.c): what the picture's program sends it five times a second (view/hud.c), and what
 * it makes of it. No system calls, for the host test. */
#ifndef ANALOG_FINDER_H
#define ANALOG_FINDER_H

#include <math.h>
#include <stdint.h>
#include <string.h>
#include "beep.h"

#define FINDER_SOCKET "analog/finder.sock"      /* in the run directory; it is there while the finder is open */
#define FINDER_MAGIC 0x31444e46u                /* "FND1" */
#define FINDER_NO_DB (-128)
typedef struct {
    uint32_t magic;
    int16_t db;                 /* analog.status's signal_db: the strongest antenna's; FINDER_NO_DB: no frame yet */
    uint8_t lines;              /* %, the last second's lines on time: a picture, whoever's it is */
    uint8_t four;               /* ant[] says each antenna's */
    int8_t ant[4];              /* dB as db, R0 R1 A2 A3 as the HUD names them; FINDER_NO_DB: not received */
    char channel[4];
} finder_sample_t;

enum { FIND_NOTHING = 0, FIND_CARRIER, FIND_PICTURE };

/* Without a transmitter the level is that of the noise at full gain: -83 to -92 in the logs of 2026-12-15 to 21. Others on
 * the band (Wi-Fi, a neighbour channel) came up to -60 without a picture: a level alone may be somebody else, and the
 * finder says so. */
#define FIND_CARRIER_ON  (-76)
#define FIND_CARRIER_OFF (-79)
#define FIND_LINES_ON  55
#define FIND_LINES_OFF 45
#define FIND_FAR  (-88)         /* the ends of the bar and of the beeps' pace */
#define FIND_NEAR (-28)
#define FIND_SLOW_MS 1500
#define FIND_FAST_MS 130
#define FIND_PAST 13            /* looks, the oldest 2.4 s ago: what "stronger" and "weaker" compare with */
#define FIND_SIDE 3             /* dB over both others for the side that stands out: less comes and goes with every step */

typedef struct {
    int known, heard, found;    /* found: best is one */
    float db, best;             /* smoothed (about half a second); the strongest since the start or the last reset */
    float past[FIND_PAST];
    unsigned n;
    int sides;                  /* side[] is known: the headset's left, middle and right, smoothed as db */
    float side[3];
    finder_sample_t last;
} finder_t;

/* The picture's program was started again or stood still: what was before says nothing about the way now. The best stays */
static inline void finder_gap(finder_t *f) { f->known = f->heard = f->sides = 0; f->n = 0; }

static inline void finder_look(finder_t *f, const finder_sample_t *s)
{
    f->last = *s;
    if (s->db <= FINDER_NO_DB) { finder_gap(f); return; }
    f->db = f->known ? f->db + (s->db - f->db) * 0.4f : s->db;
    f->known = 1;
    /* view/hud.h: A2 is the left one, R0 and R1 are the crossed pair in the middle, A3 is the right one */
    const int8_t side[3] = { s->ant[2], s->ant[0] > s->ant[1] ? s->ant[0] : s->ant[1], s->ant[3] };
    for (int i = 0; i < 3; i++) {
        const int smooth = f->sides && side[i] > FINDER_NO_DB && f->side[i] > FINDER_NO_DB;     /* no level: nothing to smooth */
        f->side[i] = smooth ? f->side[i] + (side[i] - f->side[i]) * 0.4f : side[i];
    }
    f->sides = s->four;
    const int picture = s->lines >= (f->heard == FIND_PICTURE ? FIND_LINES_OFF : FIND_LINES_ON);
    const int carrier = f->db >= (f->heard ? FIND_CARRIER_OFF : FIND_CARRIER_ON);
    f->heard = picture ? FIND_PICTURE : carrier ? FIND_CARRIER : FIND_NOTHING;
    f->past[f->n++ % FIND_PAST] = f->db;
    if (f->heard && (!f->found || f->db > f->best)) { f->best = f->db; f->found = 1; }
}

/* 1 stronger than 2.4 s ago, -1 weaker, 0 the same or not known */
static inline int finder_trend(const finder_t *f)
{
    if (!f->heard || f->n < FIND_PAST) return 0;
    const float d = f->db - f->past[f->n % FIND_PAST];
    return d >= 3 ? 1 : d <= -3 ? -1 : 0;
}

/* 0 far .. 1 near. In dB: each doubling of the distance is 6 dB, a tenth of it */
static inline float finder_near(float db)
{
    const float t = (db - FIND_FAR) / (float)(FIND_NEAR - FIND_FAR);
    return t < 0 ? 0 : t > 1 ? 1 : t;
}

/* From beep to beep, in ms; 0: silence */
static inline int finder_pace(const finder_t *f)
{
    if (!f->heard) return 0;
    return (int)lrintf(FIND_SLOW_MS * powf((float)FIND_FAST_MS / FIND_SLOW_MS, finder_near(f->db)));
}

/* High with a picture, low while it is only a level and may be somebody else */
static inline beep_msg finder_sound(const finder_t *f) { return beep_row(1, f->heard == FIND_PICTURE ? 2730 : 1800, 25, 35, 0); }

/* The level at the headset's left, middle and right. 0: not known. finder_side: the one that stands out, or -1 */
static inline int finder_sides(const finder_t *f, int side[3])
{
    if (!f->known || !f->sides) return 0;
    for (int i = 0; i < 3; i++) side[i] = (int)lrintf(f->side[i]);
    return 1;
}
static inline int finder_side(const int side[3])
{
    for (int i = 0; i < 3; i++) if (side[i] >= side[(i + 1) % 3] + FIND_SIDE && side[i] >= side[(i + 2) % 3] + FIND_SIDE) return i;
    return -1;
}
#endif
