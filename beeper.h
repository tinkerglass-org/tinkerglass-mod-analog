// SPDX-License-Identifier: AGPL-3.0-or-later
/* beeper — plays the analog programs' beeps on the goggles' buzzer (beeper.c). */
#ifndef ANALOG_BEEPER_H
#define ANALOG_BEEPER_H

#include "tg.h"

/* In the UI process, once DJI's libraries are loaded. Without DJI's player there are no beeps. */
void beeper_start(const tg_host *host);

#endif
