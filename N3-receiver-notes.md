# N3 receiver evaluation

Host comparison against OpenN3Display v0.4.2 (38f6c0d) for the N3 port
at 3923a13. The sources and tests for both candidates under
`device/analog-sdr/sdr/` carry GPL-3.0-or-later headers.

## DC tracking

Both trackers processed the same synthetic FM input from `test_s2_dcf.c`.
The table gives the 95th percentile of the DC error magnitude divided by
the local carrier radius. Lower is better. Use the fixture's `make` and
`run` with stride 2, 504 samples per segment, p = 0.95 and relative error
enabled. Skip the first 1024 samples as in the fixture. Use DCF_LONG for
`s2_dcf.h` and a zeroed dcf_t with cut output for `hook/dcf.h`.

| Fixture | Noise | Step | PR #28 | OpenN3Display |
| --- | ---: | ---: | ---: | ---: |
| PICTURE | 0.02 | 0.5 | 0.2314 | 0.0686 |
| VSYNC | 0.005 | 0.3 | 1.9208 | 0.1982 |
| PICTURE | 0.35 | 0.1 | 0.7330 | 0.2486 |

The largest difference occurs during vertical sync when the circle shrinks.
These measurements cover synthetic input only. Before replacing the tracker,
compare recorded streams, preserve the current cut handling and measure the
cycle budget for two antennas on the target.

## Path alignment

The existing FM8 path detects and handles the 16-byte DUAL format.
The candidate in `n3_path_align.h` changes the antenna delay table to avoid
that format. Its host test passed. The mode conversion folds the final tap
into its neighbor, so it only applies to small final taps. Keep the existing
fallback until the table layout is verified for this firmware and restoration
is tested on tune failure, interrupted streaming and normal exit.
