# Weak signal recovery on Goggles 3 and N3

This follow-up builds on Analog #49 at `66ebca6`. Neither model has
been tested on hardware with this patch. The flights in FOLLOW.md
predate these changes.

- The antenna weights follow #49. A stronger input can be interference,
  so this patch does not change the reference based on power.
- A radio run or combined input format change clears carrier and filter
  history before the first noise estimate. Counted gaps within a run
  keep the carrier estimate. A span with no measured input energy falls
  back to ordinary phase output and reports no hidden noise.
- Each filter coefficient row covers a complete eight-byte NEON load.
- A replacement field phase invalidates old parity votes even if the
  decoder stayed locked. An unchanged phase keeps its votes.
- Held lines recover the displayed colour from the blending history
  and a shared attenuation byte for each pair of chroma samples. The
  cache and flags use 184,896 bytes. Synthetic tests compare both
  planes across two successive holds with filtering on and off.

## Bench checks

Use an independent video source with the aircraft off. Compare a stable
picture, a fade and recovery, a stream restart and a colour-filter toggle.
Check for dropped samples, delayed recovery, incorrect field alignment
and colour flashes. Record firmware, build and model. Offline checks
cannot establish timing, memory headroom or picture stability in flight.
