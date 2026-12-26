// SPDX-License-Identifier: AGPL-3.0-or-later
/* service.c: looks after the radio from the moment it leaves O4 until it is back there.
 *
 * Takes the commands from analog.cmd (README.md), loads the hook when the first one needs it, and runs
 * the picture or a scan as a child process. A child that dies or hangs is retried a limited number
 * of times. On N3 a failed picture or killed service first requires a full return to stock, even
 * before a queued channel change. A clean retune may reuse the hook. A 10 MHz stream after a
 * 20 MHz one and a search after one that got no samples get a fresh radio. On exit the service
 * returns the radio to stock. If it dies, entry.c sees the `radio` marker and starts recovery. */
#ifndef ANALOG_SERVICE_H
#define ANALOG_SERVICE_H

#define SERVICE_LOCK  "service.lock"    /* held while a service runs */
#define VIEW_RESELECT 6                 /* changed before the viewer opened the radio */
#define VIEW_RESTART  3                 /* the picture's exit code for "start me again": a setting changed */
#define SERVICE_RADIO "radio"           /* boot ID and recovery state (radio_owner.h) */
#define SERVICE_LIST  "list.lock"       /* held by the channel list while it is open: it needs the plane
                                         * the picture is on, so the picture makes room */

int service(const char *dir, const char *self, const char *hook, volatile int *stop);
#endif
