// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef ANALOG_MRC_ENGINE_H
#define ANALOG_MRC_ENGINE_H

enum mrc_engine {
    MRC_NONE, MRC_CP, MRC_CEVA = 2, MRC_FALLBACK = 3, MRC_ERROR, MRC_HOST, MRC_WAIT
};

enum mrc_fault {
    MRC_OK, MRC_DEADLINE, MRC_NO_SLOT, MRC_JOB_FAILED, MRC_START_FAILED, MRC_BAD_REPORT
};

static inline const char *mrc_reason(unsigned fault) {
    switch (fault) {
    case MRC_OK:          return "none";
    case MRC_DEADLINE:    return "deadline";
    case MRC_NO_SLOT:     return "queue-full";
    case MRC_JOB_FAILED:  return "worker-failure";
    case MRC_START_FAILED: return "startup-failure";
    default:              return "invalid-report";
    }
}

static inline const char *mrc_label(unsigned engine) {
    switch (engine) {
    case MRC_CP:       return "CP";
    case MRC_CEVA:     return "CEVA";
    case MRC_FALLBACK: return "CP FALLBACK";
    case MRC_ERROR:    return "DSP ERROR";
    case MRC_HOST:     return "HOST";
    case MRC_WAIT:     return "WAIT";
    default:           return "";
    }
}

#endif
