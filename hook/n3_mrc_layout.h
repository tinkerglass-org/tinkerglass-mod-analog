/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Analog SHARERAM ranges. Limits are exclusive and include unused space. */
#ifndef ANALOG_N3_MRC_LAYOUT_H
#define ANALOG_N3_MRC_LAYOUT_H

#define N3_FRAME_END   0x733b4000u
#define N3_RESULT      0x733b5000u
#define N3_BOOT        0x733b7000u
#define N3_STAGE       0x733b7400u
#define N3_INPUT       0x733b8000u
#define N3_LIMIT       0x733bc000u
#define N3_PIECE       2016u
#define N3_INPUT_BYTES (8u * N3_PIECE)
#define N3_RESULT_BYTES (2u * N3_PIECE)

_Static_assert(((N3_FRAME_END | N3_RESULT | N3_BOOT | N3_STAGE | N3_INPUT |
                 N3_LIMIT | N3_RESULT_BYTES | N3_INPUT_BYTES) & 63u) == 0, "MRC cache lines");
_Static_assert(N3_FRAME_END <= N3_RESULT && N3_RESULT + N3_RESULT_BYTES <= N3_BOOT,
               "Analog frame / MRC output / bootstrap overlap");
_Static_assert(N3_BOOT < N3_STAGE && N3_STAGE < N3_INPUT &&
               N3_INPUT + N3_INPUT_BYTES <= N3_LIMIT && N3_LIMIT <= 0x733bc000u,
               "MRC stage / input / FE27 overlap");
#endif
