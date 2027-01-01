// SPDX-License-Identifier: AGPL-3.0-or-later
/* The signal alarm: when the pilot is to hear that the picture gets weak, from what the reception HUD
 * shows five times a second (hud.c). No system calls, for the host test. */
#ifndef ANALOG_ALARM_H
#define ANALOG_ALARM_H

#include <string.h>
#include "../beep.h"

enum { ALARM_NONE = 0, ALARM_WEAK, ALARM_BAD, ALARM_LOST, ALARM_LEVELS };

/* in looks of the HUD's thread, five a second */
#define ALARM_ARM     15        /* a good picture this long first: none while a transmitter comes up, none on an empty channel */
#define ALARM_CALM    10        /* better looks before a level is left (a short dip only waits): a fading signal is one alarm */
#define ALARM_LOST_FOR 25       /* the picture gone: 5 s, then silence until the next good one (it was switched off) */
#define ALARM_OFTEN   8         /* bad and lost: 1.6 s from beep to beep ... */
#define ALARM_TIMES   10        /* ... this many times, */
#define ALARM_SELDOM  25        /* then every 5 s */
#define ALARM_REMIND  50        /* weak: every 10 s */

typedef struct {
    int armed, good;            /* good: looks in a row */
    int up[ALARM_LEVELS];       /* looks in a row at that level or a worse one */
    int level, since, times;
    int calm;                   /* looks since the level's last one that were better than it, but not good */
} alarm_t;

static inline void alarm_reset(alarm_t *a) { memset(a, 0, sizeof *a); }

/* One look. video: there is a picture (analog.status's); quality: the HUD's, 3 good, 2 near the end of range or tearing a
 * little, 1 torn. Returns the level to sound now, or ALARM_NONE. */
static inline int alarm_look(alarm_t *a, int video, int quality)
{
    static const int NEED[ALARM_LEVELS] = { 0, 5, 3, 1 };       /* one burst of Wi-Fi is no alarm */
    const int now = !video ? ALARM_LOST : quality <= 1 ? ALARM_BAD : quality == 2 ? ALARM_WEAK : ALARM_NONE;
    a->good = now == ALARM_NONE ? a->good + 1 : 0;
    if (!a->armed) {
        if (a->good >= ALARM_ARM) { alarm_reset(a); a->armed = 1; }
        return ALARM_NONE;
    }
    int to = ALARM_NONE;
    for (int l = ALARM_WEAK; l < ALARM_LEVELS; l++) {
        a->up[l] = now >= l ? a->up[l] + 1 : 0;
        if (a->up[l] >= NEED[l]) to = l;
    }
    a->since++;
    if (to > a->level) { a->level = to; a->since = a->times = a->calm = 0; return to; }
    if (to < a->level) {
        /* good looks count in a row: a weak one among them starts that count again. Weak ones after a torn picture add up,
         * with a torn or a good one between them as well: its level has to be left for the weak one to be heard */
        if (now != ALARM_NONE && now < a->level) a->calm++;
        if (a->calm + a->good >= ALARM_CALM) { a->level = to; a->since = a->times = a->calm = 0; }
        return ALARM_NONE;
    }
    a->calm = 0;
    if (a->level == ALARM_LOST && a->up[ALARM_LOST] > ALARM_LOST_FOR) { alarm_reset(a); return ALARM_NONE; }
    if (!a->level) return ALARM_NONE;
    if (a->since < (a->level == ALARM_WEAK ? ALARM_REMIND : a->times < ALARM_TIMES ? ALARM_OFTEN : ALARM_SELDOM)) return ALARM_NONE;
    a->since = 0;
    a->times++;
    return a->level;
}

/* loud: signal_alarm's 1 Soft, 2 Loud. The stock click has a duty of 8 */
static inline beep_msg alarm_sound(int level, int loud)
{
    const int duty = loud > 1 ? 35 : 12;
    return level == ALARM_WEAK ? beep_row(2, 2730, duty, 60, 70)
         : level == ALARM_BAD ? beep_row(3, 3200, duty, 70, 50)
         : beep_row(2, 2000, duty, 180, 80);
}
#endif
