// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef LAB_TARGET_H
#define LAB_TARGET_H
#include <stdint.h>
/* Synthetic view with moving obstacles, horizon, wires and a screen-fixed OSD.
 * The upper left readout sits on a dark background. The upper right wire
 * patch is otherwise clear. Rectangles are specified in 640 by 240 space. */
void draw_target(uint8_t *rgba, int height, unsigned tick);
#endif
