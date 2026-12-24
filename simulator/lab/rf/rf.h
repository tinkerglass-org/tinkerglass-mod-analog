// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef SIM_LAB_RF_H
#define SIM_LAB_RF_H
#include <stdint.h>

/* One offline stream. Bandwidth 10 or 20 MHz. PAL 640×288 or NTSC 640×240
 * packed RGBA. Each output needs RF_CAPACITY bytes. Returns phase-8 sample
 * count at 15.36 MS/s. A positive clock error shortens the camera field.
 * On restart, include an unsynchronized interval before the new field. */
#define RF_CAPACITY 320000
void rf_reset(int pal, unsigned seed, int bandwidth_mhz);
int rf_field(const uint8_t *rgba, uint8_t *impaired, uint8_t *reference, float cnr_db, float echo,
             float interference, float fade, int hits, float ppm, int restart);

#endif
