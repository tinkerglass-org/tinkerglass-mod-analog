// SPDX-License-Identifier: AGPL-3.0-or-later
/* finder — what the picture's program (view/hud.c) tells a mod that finds a lost drone by its video signal, five times a second. That
 * mod listens on this socket as long as it is open (dgram.h); the rest of the time nobody gets anything. */
#ifndef ANALOG_FINDER_H
#define ANALOG_FINDER_H

#include <stdint.h>

#define FINDER_SOCKET "analog/finder.sock"      /* in the run directory; whoever listens makes it and takes it away */
#define FINDER_MAGIC 0x31444e46u                /* "FND1": another layout gets another number */
#define FINDER_NO_DB (-128)
typedef struct {
    uint32_t magic;
    int16_t db;                 /* analog.status's signal_db: the strongest antenna's; FINDER_NO_DB: no frame yet, or next to nothing */
    uint8_t lines;              /* %, the last second's lines on time: a picture, whoever's it is */
    uint8_t four;               /* ant[] says each antenna's */
    int8_t ant[4];              /* dB as db, R0 R1 A2 A3 (these two also while their receiver is on its antenna in the headband);
                                 * FINDER_NO_DB: not known, or next to nothing */
    char channel[4];
} finder_sample_t;
#endif
