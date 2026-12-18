# N3 receiver evaluation

Host comparison against OpenN3Display v0.4.2 (38f6c0d) for the N3 port
at 3923a13. The sources and tests for both candidates under
`device/analog-sdr/sdr/` carry GPL-3.0-or-later headers.

## DC tracking

The N3 FM8 path defaults to the existing pulse-aware tracker. For a comparison
build, set `-DN3_CHORD_DCF=1` in the radio image's `cflags`. This selects the
OpenN3Display 5/8-sample chord fit for both antennas. It weights low-radius
sync samples separately and uses fixed segments without the default tracker's
pulse cuts. The CP interface and its image are unchanged.

`test/n3_fm8_dc_test.c` replays synthetic input through the same frame
segmentation and reset code as the viewer's receiver. Each run starts with
zero DC, uses 7680-sample frames with 504-sample segments and skips the first
1024 samples when scoring. The table gives the 95th percentile of centre
error divided by the local radius. Lower is better.

| Fixture | Noise | Step | Default | Chord fit |
| --- | ---: | ---: | ---: | ---: |
| PICTURE | 0.02 | 0.5 | 0.2214 | 0.0830 |
| VSYNC | 0.005 | 0.3 | 1.7157 | 0.1480 |
| PICTURE | 0.35 | 0.1 | 0.7634 | 0.2889 |

The same first-lane errors were observed with one antenna and with two
antennas at strides of two and four words. The synthetic signal does not
establish picture quality or timing on hardware. Before changing the default,
compare recorded streams with blanking pulses and measure cycle and stack
headroom on the M7 for both ring layouts.

## Path alignment

The existing FM8 path detects and handles the 16-byte DUAL format.
The candidate in [OpenN3Display v0.4.2](https://github.com/nitinbngowda/OpenN3Display/tree/v0.4.2/device/analog-sdr/sdr)
(`n3_path_align.h`, tested by `test_n3_path_align.c`, both external to this build) changes the antenna delay table to avoid
that format. Its host test passed. The mode conversion folds the final tap
into its neighbor, so it only applies to small final taps. Keep the existing
fallback until the table layout is verified for this firmware and restoration
is tested on tune failure, interrupted streaming and normal exit.
