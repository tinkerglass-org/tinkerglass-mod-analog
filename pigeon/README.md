# G2 Pigeon offline row and replay tools

Offline-only prototype code and tests for the Goggles 2 (`zv900`) Pigeon
receiver, ported with attribution from
[tinkerglass-org/tinkerglass#382](https://github.com/tinkerglass-org/tinkerglass/pull/382)
(`mishanw`, branch `users/mishanw/g2-support` at `95d95cf9`).

**This directory is not part of the live mod build.** `mod.json` does not
compile `pigeon/*.c`; the shipped Goggles 2 receive path remains
`analog_g2_daemon` + `view/g2/fm_cvbs_demod.c` in `analog_g2_daemon`. The
PRW1 row codec (`rows.h`, `encoder.c`, `receiver.c`, `transport.c`,
`sender.c`) and the weak-signal replay (`weak.c`) are kept here for offline
replay, pacing, diversity and row-framing tests only:

- `test/g2_rows.test.ts` runs the native row, PRW1, weak-replay, pacing,
  recovery, diversity and FM replay checks.
- `test/g2_replay.sh` audits FM-S8 recordings against OpenDJI's reference
  decoder (`OPENDJI_SDR=...` required; offline only).
- `test/g2_compare.py` reproduces the lane/diversity comparison and
  `test/g2_comparison.txt` holds the current decoder's raw output.
- `test/g2_rows_arm.sh` builds and runs the row pipeline in a Cortex-A7 QEMU
  VM when `arm-none-eabi-gcc` and `qemu-system-arm` are installed.
- `tools/g2_build_rows.sh` builds the host/ARM row filters for
  `g2_rows_batches.py` and `g2_rows_loss.py` (ARM builds need `zig`).

The decoder hooks these tests use (`CVBS_ROW_SINK`,
`CVBS_TRACE_ACTIVE_LINE`, `recover_line_period`) are compile-time guarded
and have no effect on the normal mod build.
