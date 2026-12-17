// SPDX-License-Identifier: AGPL-3.0-or-later
/* quickkey.c: the joystick pushed up over the picture opens the quick bar. Started with the lease (screen.c). */
#ifndef ANALOG_QUICKKEY_H
#define ANALOG_QUICKKEY_H
void quickkey_start(void);
void quickkey_stop(void);
void quickkey_set_back_exit(int enabled);
void quickkey_set_video(int has_video);
/* Pure decision helper (host-tested): returns 1 if Back should leave analog right now. */
int quickkey_back_should_exit(int enabled, int has_video, long long now_ms, long long *armed_ms);
#endif
