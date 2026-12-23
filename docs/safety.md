# Weak signal recovery on Goggles 3 and N3

These changes were tested offline against Analog PR #49 at 7bcaaa7.
Neither goggles model has been tested on hardware with this patch.

- The combiner reselects a reference if the weighted sum is silent while
  another input has power. With residual power, the same excluded antenna
  must exceed the scaled sum for longer than the existing 48-block burst
  window. A sustained interferer may also meet this condition.
- A radio run or combined input format change clears carrier and filter
  history before the first noise estimate. Counted gaps within a run
  keep the carrier estimate.
- Each filter coefficient row covers the full eight-byte NEON load.
- Held lines recover the displayed colour from the blending history
  and a shared attenuation byte for each pair of chroma samples.
  The cache and flags use 184,896 bytes, saving 180 KiB compared
  with caching both displayed planes. The test checks all 256 byte
  values on both planes across two successive holds.

Native and emulated ARM tests covered both sample strides, simultaneous antenna
handover, short interference, source changes, filter output and two
successive held lines. The Android archives passed strict package checks
for zv902 and zv300. The tests do not establish radio timing, available
memory or picture stability on hardware.

Before flight use, bench-test each model with an independent video source.
Compare a stable picture, a fade and recovery, a stream restart and a
colour-filter toggle. Check for dropped samples, delayed recovery and
colour flashes, and record the firmware and build with the results.
