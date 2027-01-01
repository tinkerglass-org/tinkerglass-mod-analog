// SPDX-License-Identifier: AGPL-3.0-or-later
/* beep — a short pattern for the goggles' buzzer, from the analog programs to the UI.
 *
 * Only the UI process can use DJI's buzzer player, so a program of its own sends one datagram (dgram.h) per pattern to
 * beeper.c, which plays it at once. The sender keeps the time: nothing here repeats, so a sender that dies is silent. */
#ifndef ANALOG_BEEP_H
#define ANALOG_BEEP_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define BEEP_SOCKET "analog/beep.sock"  /* in the run directory */
#define BEEP_MAX 6
#define BEEP_MAGIC 0x50454231u          /* "1BEP" */
typedef struct { uint16_t hz; uint8_t duty, ms; } beep_note;        /* duty in %, how loud; 0: a rest */
typedef struct { uint32_t magic, n; beep_note note[BEEP_MAX]; } beep_msg;

/* What the piezo can do (the Sounds mod's patterns.h: below 1.5 kHz it is faint, 50 % is the loudest) and no more than a
 * second in all: whatever comes through the socket, the UI's buzzer is not held longer */
static inline int beep_ok(const beep_msg *m, size_t len)
{
    if (len != sizeof *m || m->magic != BEEP_MAGIC || m->n < 1 || m->n > BEEP_MAX) return 0;
    unsigned ms = 0;
    for (uint32_t i = 0; i < m->n; i++) {
        const beep_note *b = &m->note[i];
        if (b->duty > 50 || !b->ms || (b->duty && (b->hz < 1500 || b->hz > 5000))) return 0;
        ms += b->ms;
    }
    return ms <= 1000;
}

/* `count` notes with rests of `rest` ms between them */
static inline beep_msg beep_row(int count, int hz, int duty, int ms, int rest)
{
    beep_msg m = { .magic = BEEP_MAGIC };
    for (int i = 0; i < count && m.n < BEEP_MAX; i++) {
        if (i) m.note[m.n++] = (beep_note){ 0, 0, (uint8_t)rest };
        if (m.n < BEEP_MAX) m.note[m.n++] = (beep_note){ (uint16_t)hz, (uint8_t)duty, (uint8_t)ms };
    }
    return m;
}
#endif
