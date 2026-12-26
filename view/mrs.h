// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef ANALOG_MRS_H
#define ANALOG_MRS_H

/* Called under the service lock. Even a failed preparation requires a
 * verified return to stock before the radio can be used again. */
enum mrs_start { MRS_READY = 0, MRS_INACTIVE = 1, MRS_UNCERTAIN = -1 };
int mrs_prepare(int wide, const volatile int *stop);
/* Only the owner of a provably unused launch may revoke the arm token.
 * A running stream must have its own CP + worker STOP acknowledgement. */
int mrs_shutdown(int unused);

#endif
