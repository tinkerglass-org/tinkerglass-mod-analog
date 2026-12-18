// SPDX-License-Identifier: AGPL-3.0-or-later
/* dvr — N3 hardware H.264 DVR (e3t_venc_test + dvr_mp4.h muxer), ported from
 * analog-n3 sdr/s2_sdr_daemon.c (n3/openn3-port 0451979, TamairNV, GPL-3.0-or-later;
 * combined under AGPLv3 section 13). Frames come straight from the view scaler's
 * NV12 screen buffer, pillarboxed to 1920x1080. Clips go to
 * /data/tinkerglass/data/analog/dvr/Analog_NNNN.mp4 (dji_services cannot write /sdcard). */
#ifndef ANALOG_VIEW_DVR_H
#define ANALOG_VIEW_DVR_H

#include <stddef.h>
#include <stdint.h>

/* One source of truth for the hardware recorder's picture: 1920x1080 NV12, 60 fps NTSC / 50 fps PAL. */
#define DVR_HW_W 1920u
#define DVR_HW_H 1080u
#define DVR_HW_NV12_BYTES (DVR_HW_W * DVR_HW_H * 3u / 2u)

int  dvr_active(void);                 /* recording now? */
void dvr_toggle(void);                 /* start if idle, stop (and save) if recording */
void dvr_poll_command(void);           /* consume <analog dir>/record.cmd: "record-toggle" / "record on|off" */
/* A cached 1920x1080 NV12 slot with the bars already filled (Y=16, UV=128). The scaler renders the analog
 * picture straight into it (picture_down at the centred offset for the current shape) and commits it;
 * no display buffer is ever read back. Returns NULL when not recording or the bounded queue is full. */
uint8_t *dvr_frame_begin(void);
void dvr_frame_commit(uint64_t t_us);
void dvr_frame_abort(void);
void dvr_status(int *recording, unsigned *secs, unsigned *frames, char *file, size_t cap, int *err);
void dvr_shutdown(void);               /* stop recording, save the clip, join the worker */
void dvr_debug(char *out, size_t n);   /* timing/drop counters for status and logs */

#endif
