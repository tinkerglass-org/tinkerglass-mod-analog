// SPDX-License-Identifier: AGPL-3.0-or-later
void mono(fm_cvbs_demod_t *picture, float strength);

static void lab_reset(void) {}

static int lab_process(fm_cvbs_demod_t *d, const uint8_t *samples, int count) {
    return fm_cvbs_process_phase8(d, samples, count);
}

static const fm_cvbs_demod_t *lab_picture(const fm_cvbs_demod_t *d, float strength) {
    static fm_cvbs_demod_t picture;
    picture = *d;
    mono(&picture, strength);
    return &picture;
}
