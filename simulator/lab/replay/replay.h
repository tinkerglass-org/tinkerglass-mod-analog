// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef LAB_REPLAY_H
#define LAB_REPLAY_H

#include <stdint.h>

/* One finite 15.36 MS/s IQP1 file. Open checks the entire recording before
 * emitting samples. A new open closes the previous file and resets all DSP.
 * Return 0 on success or -1 with details from replay_error(). */
int replay_open(const char *path); /* compact, 20 MHz */
int replay_open_mode(const char *path, int bandwidth_mhz, int small_cp);
/* For the lab's own PHASE8 exports, already offset-corrected and joined. */
int replay_open_derived(const char *path);

/* Give the decoder *lost missing samples BEFORE consuming the phase bytes.
 * phase must provide 65536 bytes. Positive count, 0 at EOF, -1 on error. */
int replay_next(uint8_t *phase, uint32_t *lost);
void replay_close(void);
const char *replay_error(void);

#endif
