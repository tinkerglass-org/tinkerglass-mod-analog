// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef SIMULATOR_CHANNEL_H
#define SIMULATOR_CHANNEL_H

#include <stdint.h>

/* One continuous, seeded stream per instance of this module. A field is one
 * 640 x (PAL 288, NTSC 240) RGBA picture. Alpha is ignored. The caller supplies
 * room for 307200 phase bytes. Output is in the decoder's 1/256 turn format.
 * CNR is dB relative to a unit carrier before echo and fading, >= 60 is
 * noise-free. Other controls are fractions in [0,1]. Burst 1 is normal. */
void channel_init(int pal, uint32_t seed);
int channel_field(const uint8_t *rgba, uint8_t *phase, float cnr_db,
                  float echo, float interference, float fade, float burst);

/* The same camera and link, before taking the phase. Two 30.72 MS/s samples
 * per output sample, each packed as four signed 8-bit I/Q pairs. Both output
 * arrays must have space for 4 * 307200 words. CNR is nominal after averaging
 * and ideal combining. Hits are short, common interferers per field. */
int channel_iq(const uint8_t *rgba, uint32_t *iq, uint32_t *clean, float cnr_db,
               float echo, float interference, float fade, float burst, int hits);

/* Unimpaired FM from the same picture, at the same sampling instants. The
 * burst control is part of the transmitter and applies to this feed too. */
const uint8_t *channel_clean(void);

#ifdef SIM_PREVIEW
void channel_phase_hits(uint8_t *phase, int count, int hits);
#endif

#endif
