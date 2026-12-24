# Offline receiver lab

Run the receiver against a moving chart, local video or recorded IQP1 radio samples. Synthetic runs model four antenna paths. During replay the packet format determines how the recorded samples are processed. The two paths split at phase input, with identical bytes and input times, then maintain independent decoder and picture histories. Choose a whole-field or streaming trial against upstream, or compare the two implementations directly. With no experiment, both paths use upstream to detect differences introduced by the test harness itself.

The native lab uses the shared signal generator and the original receiver sources. It has no device interface. It does not require installed goggles software, root access, a radio, a network connection or a package manager.

## Quick start

Use Linux or WSL with Python 3.10+, a C11 compiler and the standard C math library. Set `CC` to choose the compiler. FFmpeg with libx264 is optional for movie input and blind previews. On WSL the runner also looks for `ffmpeg.exe` on PATH. Run from the repository root. In PowerShell, prefix each command with `wsl --exec`.

```sh
python3 simulator/lab/check.py
python3 simulator/lab/run.py --preset moving --fields 90 --gap 17 15360 --restart 60
python3 simulator/lab/run.py --video simulator/acadia.mp4 --pal --mhz 10 --preview 50
```

The first command tests the simulator on its own. The trial-specific test is skipped unless you supply at least one experiment. The other commands print paths to offline HTML reports. Each run creates a new directory under `out/receiver-lab` unless you supply a new `--out` directory. A failed run may leave partial files. Use the presence of a completed report to distinguish a finished run.

## Compare filtering methods

| Option | A | B |
|---|---|---|
| `--method rows` | Upstream | Streaming filter |
| `--method field` | Upstream | Original whole-field filter |
| `--method compare` | Original whole-field filter | Streaming filter |
| `--method auto` (default) | Upstream | Streaming when present, otherwise the original method |

The selection also works in `matrix.py`. With `compare`, each method has independent receiver, filter and display histories. The original filter only runs on A. The reference still uses the unmodified receiver. Requesting rows from a field-only source folder fails explicitly. A packet experiment retains packet processing with `auto`.

The [example](example/) ships outside the discovery directory. From the repository root, run these commands to exercise an explicit whole-field trial without installing any experiments.

```sh
python3 simulator/lab/run.py --trial simulator/lab/example --method field --strength 1 --fields 12
python3 simulator/lab/check.py --trial simulator/lab/example
python3 simulator/lab/matrix.py --trial simulator/lab/example --out out/example-matrix
```

Use `--trial` only with trusted folders. The lab compiles C, and `check.py` also executes optional [experiment checks](../experiments/README.md#verify-your-change). Repeat the flag with `check.py` to test multiple folders. Add `--sanitize` for address, undefined behavior and float-cast checks on compatible compilers.

`matrix.py` runs each NTSC/PAL and 10/20 MHz combination at seeds 1337 and 42 by default. Each entry has 42 scored intervals plus 12 warmup fields. It uses the manifest preset or weak reception by default. Packet experiments include a 12-field loss starting at interval 11. Use `--seeds 1 2 3` to vary the channel. Inspect `matrix.csv` and the individual reports. A blank score means no valid measurement. Cold-start acquisition failures matter even when the filter has no opportunity to help.

## Testing inputs

* **Chart.** The default source contains moving edges, a static readout, a wire target, a moving pole and color patches. The 640-pixel-wide source is generated at camera field rate. The OSD and wire masks only apply to this chart.
* **Video.** `--video FILE` center-crops square-pixel footage to 4:3, samples it at field rate and feeds it to the camera model. Choose a field count within the file duration. A DVR movie can serve as a scene but cannot recover the antenna data from the original flight.
* **Signal.** Choose `--preset clean`, `weak`, `bursts`, `moving` or `breakup`. Override individual values with `--cnr`, `--echo`, `--fade`, `--interference`, `--hits` and `--ppm`. See the [RF model](rf/README.md) for units, gain control, independent receivers and limitations. Nominal CNR in a simulation is not an N3 signal-meter reading.
* **Acquisition.** By default the first camera image warms the receiver for 12 fields at the chosen impairment. Use `--warmup 0` to count from startup. Use `--acquire-clean` to warm up without impairment before applying the selected channel. Compare these separately.
* **Events.** `--drop 21 12` changes CNR to −18 dB for intervals 21 through 32. `--gap 17 15360` omits 1 ms of samples before the interval's remaining samples enter each impaired decoder. `--restart 60` restarts camera timing with a short unmodulated prefix. A drop retains received samples, a gap advances the decoder clock without them. The reference shares camera timing only.
* **Real recordings.** Use a regular file of consecutive IQP1 packets. The [reader](replay/README.md) validates all packets before decoding. It supports PHASE8, IQ44, PH8X2, IQ8X4 and IQ8_MRC4. Supply `--small-cp` for padded 4096-byte CP pieces. Set the standard and receiver bandwidth to match the recording. The file header does not establish those settings. Physical captures still need validation. Data is processed locally. Preview HTML contains a copy of any displayed footage.

```sh
python3 simulator/lab/run.py --capture local.iqp --pal --mhz 20 --fields 300 --preview 40
python3 simulator/lab/run.py --preset bursts --ppm 0 --fields 36 --save-iqp --out out/example
python3 simulator/lab/run.py --capture out/example/signal.iqp --derived --fields 48
```

The last two commands demonstrate a synthetic export and exact phase-byte import. `signal.iqp` holds corrected PHASE8 including warmup, approximately 15.5 MB/s. `--derived` bypasses a second offset correction. Use it only with known corrected phase data. Replay groups whole packets into nominal field windows and includes partial final windows. Gaps may cross several boundaries. With drift, windows and simulated camera intervals can differ. Playback never loops at EOF.

## Reading the result

`report.html` embeds the measurements and optional synchronized video. Each page load randomizes which side is A. Watch or step through the preview, select a preference or reveal the labels. The choice stays on that page. A preview uses a single compressed 1440 × 540 video with two 720 × 540 views. Its timing approximates successive observations. Measurements use the full uncompressed 1440 × 1080 NV12 outputs before scaling for the preview.

`fields.csv` has a row per receiver and observation. Lost samples, missing fields, lock flags, displayed height and sample clocks remain visible. The paired subset requires one completion per path, both locks, correct height, no input gap and, for synthetic runs, phase within one line of a valid clean receiver. The all-fields view includes unlocked, stale and misaligned pictures whenever a clean output exists. A phase value or metric of −1 means undefined. Captures have no clean reference, so errors and recovery scores are blank. Changed pixel counts alone cannot establish improvement.

In `summary.json` and `matrix.csv`, `changed` counts all intervals with any difference in uncompressed Y or UV output. `changed_matched` counts those differences only where both paths have valid output. Read it alongside `matched`. With zero matches, paired quality scores are unavailable and a zero `changed_matched` count says nothing about equivalence.

The paired subset checks the current interval. Temporal and motion scores include the transition into that interval even if the previous picture was unlocked. Early vertical sync can leave retained lines in the picture. For acquisition tests, inspect the lock history and the all-fields view alongside the paired scores.

| Measurement | Interpretation |
|---|---|
| Y and UV error | Mean absolute differences in 8-bit luma or chroma codes |
| Large errors | Display pixels more than 64 luma codes away from clean |
| Edge retention | Strong clean gradients with matching polarity, at least half the contrast and local error at most 32 codes |
| OSD agreement | Balanced accuracy for bright and dark readout pixels, excluding uncertain reference pixels |
| Wire retention | Fraction of clean dark wire pixels retaining local contrast and brightness |
| Temporal error | Error in luma change since the previous displayed observation |
| Moving detail error | Luma error where the clean picture changed by at least 28 codes |
| First usable pair | First of two consecutive valid observations with Y error below 25 after signal returns |

These are repeatable proxies for visibility. They do not establish whether a pilot can identify an obstacle or read an OSD digit. Inspect actual footage too. `summary.json` records both subsets, run controls, executable fingerprint and timing. The same seed and build should reproduce picture scores. Timing depends on host load.

`timing.csv` measures the [streaming receiver](stream/README.md) with up to 2,016 samples per piece and up to eight lines per batch. The field method waits for a complete field. Streaming trials specify which input rows are ready to release. Buffer wait is reported separately from execution cost. `--lead-us` defaults to an illustrative 1000 µs row budget. Delay runs from phase input to scaled output readiness and includes host work, buffering and queues for all emitted rows. The model excludes RF processing, USB transport, device scheduling and panel scanout.

For the synthetic paired subset, each receiver including the reference must complete exactly one field. An additional completion-time check rejects a whole-field slip that could pass the phase check. The source window, phase threshold and clean reference are scoring inputs only.

The included Acadia excerpt and source notices are described in the [lab attribution](../README.md#sample-video-and-licensing).
