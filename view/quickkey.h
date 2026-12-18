// SPDX-License-Identifier: AGPL-3.0-or-later
/* quickkey.c: the joystick pushed up over the picture opens the quick bar. Started with the lease (screen.c). */
#ifndef ANALOG_QUICKKEY_H
#define ANALOG_QUICKKEY_H
void quickkey_start(void);
void quickkey_stop(void);
/* Launches the DVR recovery prompt (analog.2) if no stock UI or popup currently holds the buttons.
 * Returns 1 if a launch request was published, 0 otherwise. */
int quickkey_launch_dvr(void);
#endif
