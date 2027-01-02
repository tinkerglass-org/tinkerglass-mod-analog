# G2 receiver comparison

> Ported with attribution from tinkerglass-org/tinkerglass#382 (`mishanw`,
> `95d95cf9`) for offline reference. The text below records that earlier
> decoder snapshot; `g2_comparison.txt` is regenerated against the current
> `view/fm_cvbs_demod.c` in this repository (clean controls now complete 13
> NTSC / 9 PAL fields per 250 ms clip).

**Recommendation** — Keep the single-stream receiver as the live reference. Test synchronized IQ combining ahead of the FM discriminator as a separate receiver option. Compare sending the combined FM stream with sending decoded rows on the same hardware before choosing where to decode video.

This experiment starts at `5f1ba4aa`, the G2 revision reported to have shown a live but unstable picture. Use the existing `users/mishanw/g2-analog` branch for the receiver. Keep the runtime review in [#382](https://github.com/tinkerglass-org/tinkerglass/pull/382) separate until a bench comparison establishes startup and picture parity. The following receiver builds are untested on goggles. None enables extra physical antennas.

## Receiver changes

- `721431e5` separates the sample clock from USB arrival time. The first-light receiver inferred losses whenever delivery fell behind 15.36 million samples per second. The new clock records idle time and skips known discards once. Without sequence numbers, silent upstream loss remains unknown.
- `a37d4231` also preserves FM steps. Multiplying discriminator output cannot increase RF gain. In the previous automatic startup path a step of −40 multiplied by 1,442 and narrowed to signed 16 bits before shifting could become +30. The G2 quick bar now reports line sync and the viewer avoids claims of measured RF strength or four-antenna reception.
- `59fdd476` brings in the row decoder, player, scan detection, vertical lock and HUD changes from `c64a7cfe`. This is a selective integration. It keeps the original runtime, staging protocol and channel menu. Both branches already have equivalent sample pacing and unscaled FM steps.
- [Diversity adapter](../pigeon/diversity.h) and [comparison](g2_diversity.c) exercise TinkerGlass MRC before the PRW1 row encoder. They run offline. The production USB stream has a single signed frequency step per sample, with no per-antenna complex samples or power measurements.

## Reproduce

From the repository root on macOS or Linux with Python 3 and a C compiler, run

```sh
python3 -I mods/analog/test/g2_compare.py
```

With the host development dependencies installed, run

```sh
node --import tsx --test --import=./host/leftovers.ts mods/analog/test/g2.test.ts mods/analog/test/g2_rows.test.ts
```

The [pacing check](g2_pacing.c) sends the same generated 3,840,000 samples in 92,160-byte bursts every 6, 23.04 and 31 ms. At 23.04 ms, with software gain isolated at unity, the old clock reported 41 artificial gaps and 14,299,504 missing samples. NTSC field completions rose from 7 to 14 and PAL from 4 to 12 with the new clock. These are per input clip, not wall-clock frame rates.

## What the simulation predicts

Each of two standards uses five scenes and three deterministic noise seeds. Each 250 ms clip supplies one, two and four lanes from the same synthetic capture. The test uses a stationary color chart, fixed phase offsets and independent additive noise. In the rotating fade one receiver drops to amplitude 2 from 48 every 15 ms. In the shared fade all inputs drop together for 15 ms out of every 60 ms. These amplitudes are arbitrary digital units.

The table sums complete NTSC fields over three clips. On-time sync is the fraction of decoder lines with a timely sync pulse. Full luma error measures mean absolute error in 8-bit luma against the clean stationary chart, including the first and last lines. The last column counts lines with mean absolute error above 40 in the worst delivered field. This is a comparison threshold, not a calibrated measure of visibility. Missing fields are counted separately. The [raw results](g2_comparison.txt) also retain the older luma metric that trims 12 rows from each edge.

| Scene | Inputs | Complete fields | On-time sync | Full luma error | Worst affected lines |
|---|---:|---:|---:|---:|---:|
| Weak | 1 | 34 | 97.43% | 22.83 | 9 |
| Weak | 2 | 36 | 98.82% | 21.14 | 0 |
| Weak | 4 | 36 | 98.83% | 14.59 | 0 |
| Rotating fade | 1 | 18 | 71.41% | 18.65 | 6 |
| Rotating fade | 2 | 36 | 97.26% | 16.62 | 16 |
| Rotating fade | 4 | 36 | 98.83% | 10.36 | 0 |
| Shared fade | 1 | 18 | 71.41% | 18.65 | 6 |
| Shared fade | 2 | 18 | 71.41% | 12.96 | 7 |
| Shared fade | 4 | 18 | 71.42% | 9.15 | 7 |

### Recovery after a fade

The [early decoder](https://github.com/mishanw/tinkerglass/blob/d4bc867f/mods/analog/test/g2_comparison.txt) delivered 33 NTSC fields per path with shared fades. It could send predicted rows throughout a dropout. The [stricter decoder](https://github.com/mishanw/tinkerglass/blob/99794c4b/mods/analog/test/g2_comparison.txt) rejected badly damaged fields but also discarded an otherwise usable field when timing recovered during the first 12 lines. It completed 15 fields per path. A higher field count can hide severe distortion.

The revised encoder holds up to six current row pairs when a field begins with low sync confidence. It releases them only if the same field remains locked, the next line is on time and at least eight on-time pulses have been counted in the first 12 lines. A gap, field change or missed row invalidates the held pairs. A healthy signal bypasses the buffer. The buffer costs 9,456 bytes per encoder plus bookkeeping. Twelve lines occupy about 0.77 ms of source time. This is not a measurement of display latency.

Shared fades now yield 18 complete NTSC fields per path. PAL still delivers zero for that fade alignment. To shift the same fade through 24 offsets spaced 2.5 ms apart with noise seeds 1777 through 1800, run

```sh
python3 -I mods/analog/test/g2_compare.py --offsets
```

With one simulated input, the shifted test went from 112 to 114 NTSC fields. PAL stayed at 32. The two extra NTSC fields had five and six affected lines across their full height. The worst NTSC field in the wider sweep had 27 affected lines. These measurements apply to the PRW1 path. The host FM viewer has separate field acceptance logic.

To test clean color and luma in the Cortex-A7 emulator with arm-none-eabi-gcc and QEMU installed, run `bash mods/analog/test/g2_rows_arm.sh`. This does not require a physical radio.

### Build the optional row sender offline

The host bundle contains the viewer. The PRW1 encoder is a separate ARM executable. Rebuilding only the host leaves the radio decoder unchanged. Use an absolute path to the OpenDJI `sdr` directory.

```sh
OPENDJI_SDR=/path/to/opendji/sdr bash scripts/g2_build_row_sender.sh out/rows
```

Verified offline against OpenDJI `8ba0a59` and `0bc0f11`. The adapter accepts normal 15.36 MS/s phase input. The newer sender also initializes a phase table in an unrelated output path. The adapter initializes the row encoder in the normal path and rejects incompatible input modes. It checks the linked executable before replacing `pigeon_iq_tx_rows`. Use separate output directories to retain different revisions. This command performs no installation.

### Transport budget

| NTSC payload | Required MB/s | Fraction at 4 MB/s |
|---|---:|---:|
| One FM-S8 stream at 15.36 MS/s | 15.360 | 26.0% |
| 520-pixel PRW1 NV12 plus markers | 11.599 | 34.5% |

This models payload only. The 4 MB/s figure is a reported operating point. It does not establish the maximum USB rate. Sending raw four-lane IQ8 would require 122.88 MB/s before overhead. Combining upstream can preserve the single-stream transport cost. PRW1 reduces traffic but needs a sustained source and enough radio compute. Neither path reaches full cadence at 4 MB/s.

## Hardware decision

The [HaloOS guide](https://halo.racecopter.io/analog.html) describes four-antenna combining and radio-side row decoding. The [public source](https://github.com/shambler123/HaloOS-Core/tree/19090aade4eb398b41044f349bf59669f7816fce) omits the analog radio image. This comparison uses TinkerGlass code and generated inputs. It does not execute HaloOS, validate any antenna mask or measure RF sensitivity, flight distance, latency or display quality.

First compare `a37d4231` and `59fdd476` on the same channel with the same camera and report input rate, discarded blocks, on-time lines, visible field continuity and loss recovery. Next establish which IQ lanes are simultaneous, fresh and independently responsive before considering live combining. The replay tool accepts interleaved signed IQ8 in I0 Q0 through I3 Q3 order in explicit `iq8x4` mode. It rejects constant or duplicated blocks, which cannot by itself prove antenna independence. Use complete 3,840-sample blocks. Compare identical fades with controlled attenuation and measure camera-to-panel time separately.

### Diagnose an FM picture jumping or losing color

Use a contiguous signed FM-S8 recording at 15.36 MS/s. Run from the analog mod directory.

```sh
cc -std=gnu11 -O3 -ffp-contract=off -DCVBS_OUT_YUV test/g2_stability.c -lm -o /tmp/g2-stability
/tmp/g2-stability < capture.s8 > timeline.csv
```

Use `--invert` for an inverted discriminator. The probe applies the default impulse filter, steady black level, flywheel and repeated-block handling. It groups decoder callbacks into 20 ms windows of input samples. USB arrival time can differ. The last window may be short. `active_rows` counts line decodes. `color_rows` counts their color-burst acceptances. `vlocked_rows` reports field lock during those same decodes. `row_rewinds` counts non-increasing active row numbers within one decoder field. Ended fields can include flywheel predictions. Skips can advance the decoder clock. Treat these as decoder observations. A display clip is needed to tell what reached the panel.

In a fixed-camera clip, first locate the visible jump or gray interval. Compare the matching input window with its neighbors. A fall in color acceptance during stable vertical lock points toward the burst path. Concurrent loss of field timing or repeated input warrants checking reception and transport first. If decoded pixels are steady while the panel jumps, inspect field ordering, queue timestamps and presentation. For a PRW1 capture start with row geometry, checksums, field IDs and transmitted pixels. PRW1 does not carry the original color burst.

The G2 FM viewer can recover from acquiring the other standard's line period. It corrects the clock during acquisition when the measured field length agrees with the detected standard. In the existing once-per-second `g2_trace`, `clock_repairs` is cumulative, `period_samples` is the current estimate and `color_snapshot` is the current burst-lock state. A short dropout can fall between snapshots. All three read -1 for PRW1 because its decoder runs on the radio.

In the regression replay, a clean signal runs for 150 ms before the test seeds the other standard's clock and clears field lock. In the following 599 observation blocks (about 100 ms), the count with vertical lock rose from 399 to 499 for NTSC and from 0 to 420 for PAL. Both clean controls retained lock for all 599 blocks. NTSC retained color throughout this clock fault. The separate burst-loss replay reproduces monochrome with steady vertical lock. A live recording can distinguish these two signatures.
