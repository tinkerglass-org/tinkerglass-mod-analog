# Goggles 2 (`zv900`) Pigeon analog path

The Goggles 2 uses a Pigeon radio with CEVA X1643/XC4500 DSPs, not the
Sparrow2 radio this mod drives on the Goggles 3 and N3. The Tinkerglass G2
runtime now supports both verified data-only firmware builds
(`10.00.81.84` / `01.12.0000` and `10.00.81.98` / `01.15.0000`), and this mod
contains an early G2 display implementation (`analog_g2` +
`analog_g2_daemon`), but the Pigeon radio still needs a **host-assisted
volatile image bringup and Pigeon-side sender**. No permanent firmware,
partition, `/system`, `/vendor` or `/cali` write is performed; the radio path
is receive-only.

The working host tools and full bench record live in OpenDJI branch
`perf/g2-analog-60fps-stable`: `sdr/g2_analog_start.sh`,
`sdr/pigeon_bringup.py`, `tools/pigeon/pigeon_patch_analog.py`,
`docs/guides/g2-analog.md` and
`findings/sdr/g2-pigeon-analog-rx-and-display.md`.

## Using G2 analog with Tinkerglass

1. Install Tinkerglass on the G2 and make sure this `analog` mod (`zv900` in
   `platforms`) is installed. Open **Analog FPV** on the goggles (or
   `tg dev open analog --adb`). The mod starts `analog_g2`, which owns the
   direct VIDEO0 plane; it retries starting `analog_g2_daemon` when the Pigeon
   USB device appears.
2. From an OpenDJI checkout on the host, run the companion in this repository
   (it writes `freq_mhz`/`standard` into
   `/data/tinkerglass/data/analog/analog.conf`, then calls OpenDJI's
   `sdr/g2_analog_start.sh --pigeon-only`):

   ```sh
   python3 tools/g2_host.py start --opendji /path/to/OpenDJI \
       --transport <g2-adb-transport> --freq 5658 --std ntsc
   ```

   Without `--vendor-dir`, the companion pulls the unit's stock
   `/vendor/modem_firmware/pigeon/{normal,cp,info}.img` read-only into a local
   output directory and patches them against the unit's own active CP
   container (`wm169` or `za530` auto-detected). Pass `--vendor-dir` to reuse
   local dumps, `--cp-img` for the unit's active `cp.img`, optional
   `--rf-gain`/`--rf-nvram-file` for a per-unit fixed-gain volatile rf_nvram
   copy, and `--transport` to select the G2 when another DJI unit shares a
   serial. `--skip-bringup` only restarts the Pigeon sender against an already
   loaded volatile image.
3. `python3 tools/g2_host.py status ...` prints the mod status and Pigeon USB
   state. `python3 tools/g2_host.py stop ...` stops the Pigeon sender and
   restores 100% stock Pigeon through `pigeon_bringup.py --restore` while
   leaving the Tinkerglass runtime untouched; live bench validation confirmed
   both the stop restore and the `start --pigeon-only` reload with the display
   app already open.

The companion never embeds the Pigeon sender: `pigeon_iq_tx` contains the
Pigeon `/dev/usb-ffs` path and is built, pushed and started by OpenDJI's
host-side launcher. The Tinkerglass mod artifact stays clear of G2-forbidden
USB-mode and permanent-write symbols.

## What runs on the goggles

- **Volatile Pigeon images.** OpenDJI's patcher builds plaintext volatile
  `normal.img`/`cp.img`/`info.img` from the unit's own stock firmware and
  loads them through host LK mode 0 without `modem-pub_key`. `cp.img` carries
  the read-only RTA7 IQ-ring hook, cacheable RXDFE ring descriptor, frozen
  X164 AGC updates, `DMI_10_TX` priority 24->30, wake-path `DMI_10_RX`/`HLC`
  priority 21 (guarded; keeps short wake-frame processing above normal CP
  tasks), and redirects CP `Sys_monitor`'s high-rate `0x100`/`0x103` monitor
  messages to its cleanup/free path while keeping the other handlers (without
  this, those handlers preempt the hook in 20-150 s bursts and occasionally
  drop 1.5 ms RXDFE halves; messages are still freed). A CP reboot returns to
  stock.
- **Pigeon sender.** The companion starts OpenDJI's `pigeon_iq_tx` in
  continuous spin mode (`cont wake budget=8 wakecredit credits=8`,
  main/writer nice `-10`/`-15`) before starting `analog_g2_daemon`. Credit
  return uses the hook's wake-entry counter (`mb[28]`, plus parsed ACK bytes
  across split reads) instead of relying only on ACK packets, with a bounded
  one-credit-per-second reclaim safety net; a lost ACK cannot strand the
  credit pipeline. The sender quiesces 250 ms at startup before resetting
  counters. Pigeon is single-core: `console_hb` and the stock DJI background
  services (`dji_sys`, `dji_monitor`, `dji_wlm_slave`, `dji_sec`, `dji_amt`,
  `sdrs_log`) are stopped at sender start (volatile runtime state;
  `--restore` resets them). Pigeon's `nanosleep` granularity is ~10 ms, so the
  sender spins instead of using `idlenap` bursts.
- **E3T daemon/display.** `analog_g2` runs the route-C VIDEO0 plane directly
  on CPU2 in SCHED_FIFO 50 (nice -10 fallback, default strips-8 in-place
  changed-band updates with scanline deferral) and spawns
  `analog_g2_daemon` as a sibling process. Its log uses a lock-free 512-slot
  ring drained by a low-priority logger thread (`g2v_log_thread`, nice 19) so
  worker filesystem writes cannot stall the field loop. The daemon pins the
  USB reaper to CPU0 (SCHED_FIFO 40), the demod thread to CPU2 (nice -20,
  SCHED_FIFO 60), and the two NEON pixel workers to CPU1 and CPU3 (nice -15,
  SCHED_FIFO 55; width split 360/280 with a 52-pixel halo; worker 1 performs
  the post-batch temporal copy and rolling-band blit). Both workers always
  consume every batch slot, so switching between SHARP and AUTO/RESCUE keeps
  the two-worker queue aligned. It consumes phase-I8 via 32 URBs and a 2 MiB
  phase ring, reads the unit's Pigeon USB node (`2ca3:5002`, interface 10)
  directly and publishes rolling bands. The display seeds a clean shadow and
  consumes the next complete strip field instead of reading the in-place base
  payload without a sequence lock (the strip writer holds the legacy sequence
  odd for the whole field); it uses the row-buffered NEON NV12 scaler.
  Display main and raw demod share CPU2 at RT priorities 50/60.
- **Config and status.** `freq_mhz` and `standard` are read from
  `/data/tinkerglass/data/analog/analog.conf` at daemon start; status and
  commands are under `/tmp/tinkerglass-analog/` (`analog.status`,
  `analog.cmd`). The final live configuration uses default strips-8 in-place
  updates (no `g2-video0-nostrip` flag) and passes `--despiker neighbor`; the
  runtime flag `/data/tinkerglass/run/analog/g2-video0-nostrip` remains as a
  fallback selector for legacy full-frame VIDEO0 updates.

## Bench results (LIVE, 2027-01-01)

The G2 mod was installed and run live on the `10.00.81.98` (Android 39158)
bench unit with the unit's own patched `za530` volatile image at 5658 MHz,
`--phase-i8 --strips 8 --freq 5658 --std ntsc --pq sharp --deemph off
--despiker neighbor`, and the continuous spin sender/service-stop configuration
above. Earlier 2027-01-01 soaks used `--despiker off`; the final sharp
configuration passes `--despiker neighbor` (wrapper default).

- **Final clean 60 s strict gate PASS** (Tinkerglass analog app/daemon):
  canvas 59.94 fps (3597 frames, `fid_span=3596`, `gaps100=0`), published
  59.945/s, VIDEO0 strips 59.946 fields/s over 61,722 ms, `anomalies=0`,
  `disp_frames=0`, `disp_rows_max=0`, `corrupt_frames=0`, `disp_valid_min=15`,
  `strip_missing=0`, `strip_incomplete=0`, `strip_retries=0`,
  `strip_repairs=0`, `gap_len_held=0`, `gap_unavailable=0`, `gap_stat` all
  zeros, sender `halves=1667`/window, `ovr_sum=0`, `zw_sum=0`, `wp=8`,
  `wrs=0`, `gap_ms=0`, `wake_err=0`. The volatile za530 CP image built from
  the clean hook by the OpenDJI patcher has SHA-256 `3d814057…` (6,318,496 B;
  hook 3746 B, SHA-256 `fa67f44c…`).
- **Final clean 1200 s strict gate/soak PASS**: canvas 59.94 fps (71,935
  frames, `fid_span=71,934`, `gaps100=0`), published 59.946/s, VIDEO0 strips
  59.947 fields/s over 1,200,664 ms, `anomalies=0`, `disp_frames=0`,
  `disp_rows_max=0`, `corrupt_frames=0`, `disp_valid_min=15`,
  `disp_reprime=0`, `strip_missing=0`, `strip_incomplete=0`,
  `strip_retries=0`, `strip_repairs=0`, `gap_len_held=0`,
  `gap_unavailable=0`, `gap_stat` `0,0,0,0,0,0,1,0,0,0` unchanged (early=1;
  unverified/fuse `0->0`); sender 484 windows avg 15,362 kB/s, `ovr_sum=0`,
  `dup_last=0`, `bk_max=20`, `zw_sum=0`, `gap_ms_sum=0`, `wake_err_last=0`,
  final window `halves=1667`, `wp=8`, `wrs=0`; status sampler ring
  3.0/23.1/3.27 ms min/max/avg (1197 samples) with no field loss and no CP
  reset.
- **Earlier 600 s strict gate/soak PASS** (pre-final build with credits=4 and
  before the wake-credit recovery/monitor/logging updates): canvas 59.94 fps
  (35,968 frames), published 59.95/s, VIDEO0 strips 59.947 fields/s over
  601,753 ms, `anomalies=0`, `disp_frames=0`, `strip_missing=0`,
  `strip_incomplete=0`, sender `ovr_sum=0`, `bk_max=16`, `zw_sum=0`,
  `gap_ms=0`, `wake_err=0`; earlier image SHA-256 `f9798bd4…`.
- **Sharp chroma filtering (LIVE, 2027-01-01).** The `--pq sharp` pixel path
  (`view/g2/cvbs_neon.h`) now applies an NTSC line comb, luma-edge cross-colour
  suppression on the raw chroma before the zero-phase chroma low-pass (with
  edge-rejected replacement samples and low-level target fade), and chroma
  coring. On the bench unit at 5658 MHz NTSC this removed the dark-gray chroma
  speckle and grey-edge colour fringe seen in the RedMagic phone recording of
  the G2 and absent in the Eachine reference recording: a 5 s live framebuffer
  capture (39 frames) measured dark-patch 8-bit U/V std 0.054/0.000, boundary
  chroma 0 median / 1.0 code worst, and preserved saturated colour bars and
  moving colour boxes (5.25% of the grey-field chroma area >20 codes),
  while the daemon held `fps=60` (raw log 60-61 fields/s) and `locked=1
  color=1`.

- **Final sharp-decoder quality and strip-display pass (LIVE + HOST + REPLAY,
  2027-01-02).** The final G2 sharp path adds pre-box17 horizontal luma-edge
  cross-colour suppression, a 17-tap symmetric chroma boxcar, edge-guided
  chroma reconstruction, a pre-suppression detail-recovery gate with full-band
  luma restoration in neutral areas, darkness-adaptive luma coring, a 13-tap
  symmetric equalizer (`1.672873, -0.225362, -0.246532, 0.210170, -0.064841,
  0.003190, -0.015061`), an upper-luma trim (-1 code over ~162-241 with
  8-code ramps), a hybrid dark flat-field 17-tap boxcar (cutoff 122/255) with a
  dark 2-pixel notch clamp, dark-plateau de-ringing relaxation, chroma coring
  0.176-0.231, centre-sample Catmull-Rom cubic interpolation, and the neighbor
  despiker.  The colour pass fixes the G3-style burst/ACC gain
  (`BURST_NOM_AMP 0.2`, factor `2.33`), enables the explicit `--ntsc-setup`
  gate in sharp (default off for FPV sources), uses hue/luma-preserving
  Rec.601 gamut compression plus a 1.05x 75%-bar saturation ceiling, and keeps
  a neutral-skip RGBA path.  Worker passes fuse step-1 cubic/linear comb with
  the NTSC line comb, cross-colour averaging, the 13-tap equalizer and
  plateau/RGBA conversion, with single-Newton `vrecpeq` reciprocals and a
  one-reduction gamut legal/ceiling fast path. The display keeps the
  row-buffered NEON NV12 scaler and per-row acquire fence. Its 3x luma
  interpolation uses a clamped 4-tap Catmull-Rom `/32` horizontal cubic
  (`(25*centre + 11*near - 3*opposite - far + 16) >> 5`, clamped to the
  adjacent source pair so it never overshoots or rings) and vertical 3/4
  centre + 1/4 neighbour blending, writing the centre luma row directly and
  one vertical halo row per band edge so rolling strips join continuously;
  UV stays baseline 2x2 nearest pair expansion. Flat fields remain bit-exact
  and the 3x grid/phase is unchanged. Host scalar/NEON and full-frame/rolling
  strip outputs are byte-exact; the horizontal cubic adds +27.3 % scaler
  instructions (~+0.2 ms/field projected; live display thread 3.56 -> 3.81
  ms/field measured), and synthetic display-scaling tests improve multiburst
  luma PSNR 20.68->22.62 dB (SSIM 0.824->0.911), composite 23.67->24.75 dB,
  real-frame luma block-boundary gradient 6.94->1.71 (-75 %) horizontal /
  2.69->1.10 (-59 %) vertical (no ringing). A direct read-only `g2_panel_raw`
  VOP0 VIDEO0 NV12 panel capture (960x540, 8 triangle vs 9 cubic frames,
  baseline `analog_g2_daemon`) confirms sharper output: multiburst relative
  fundamental amplitude +0.8/+2.6/+5.2/+9.3/+7.8/+14.1 % and RMS +1.3/+3.2/
  +6.0/+8.0/+8.5/+14.2 % at 0.6/1.2/1.8/2.4/3.0/4.2 MHz, with staircase
  10-90 edge widths 3.25/5.36/4.69/4.46 -> 3.09/5.33/4.61/4.39 px and
  unchanged step levels. Bright-neutral coring relaxation (4..12 -> 3..9
  codes) was tested and left out: replay bars/multiburst were effectively
  unchanged while flat noise rose slightly. Offline replay on the canonical
  phase-I8 fixture (`--despiker neighbor`)
  improves multiburst relative contrast from old v41
  `1.0/0.60/0.32/0.14/0.043/0.041` to
  `1.0/0.957/0.913/0.941/0.941/0.499`; staircase RGB is
  `19.0/64.7/114.0/160.2/207.6/254.9` (errors `+19.2/+14.3/+12.1/+7.2/+3.3/-0.6`);
  chroma cyan-green 10-90 width is `3.8/4.3` source samples and W75 neutral
  chroma is 0.  Seam over/under mean is `-2.3/+0.2`, black->W75 edge width is
  `1.58` src samples, and dark step-1 chroma blotch is `0` (from 66). 75% bar
  saturation ratios (Y/C/G/M/R/B) are `0.90/1.03/1.05/1.03/0.99/1.04` with
  red clip fraction `0.0` (red max 210).  A direct N3/G3 decoder reference was
  built by converting the phase-I8 fixture to N3 phase8 (`0` byte-difference
  mismatches; unmodified N3 strong path, aligned 1:1): G2 GT ratios
  `0.962/0.920/0.875/0.902/0.916/0.505` vs N3
  `0.959/0.905/0.845/0.869/0.852/0.428` (G2 leads at every band, 0.6 MHz 0.962
  vs 0.959), and is far cleaner on dark/neutral flats (`step1 std 1.75` vs
  `20.22`; blotch max spread `0` vs `216`), chroma width (`3.5` vs `8.1` src
  local 5%) and red clipping (`0` vs `5.8%`).  Step 3/4 errors are within
  0.4 code of N3 (`+7.2/+3.3` vs `+6.8/+2.9`); residual black pedestal is
  common (blanking-as-black, setup off).  Clean setup-on fixture steps
  `[0.4,50,101,152,203,254.6]` (<=1 code), bars 0.99-1.00; setup-off clean
  steps `18.2/65/113/159/207/254.6` and bars 1.03-1.05.  This is a
  converted-fixture decoder A/B, not a live N3 RF/display capture (N3 live A/B
  blocked: charger mode, display off); G3 live A/B was added 2027-01-02
  below; optical glass-to-glass/tearing still requires external measurement.
  Live E3T measurements with two pixel workers (split 360, halo 52): daemon
  threads 22.5 % USB main (3.72 ms/field), 87.5 % worker 0 (14.49 ms/field),
  88.7 % worker 1 (14.68 ms/field), 69.8 % raw demod (11.56 ms/field);
  display main 20.8 % on CPU2 (3.42 ms/field, `scale_us` median 0.76 ms,
  `avg_us` median 1.32 ms) with in-place strip scaling. The display tracks
  `fields_done` at 60 fields/s with `fields_incomplete=0`, `fail=0`,
  `fps=60-61`, `locked=1`, `rows=240`; over the final 120 s soak (24 samples
  over 131 s) daemon `fields`/`published` advanced 7,854 each (59.87/s) and
  stayed within two fields (raw demod ahead of publication, no drops),
  `good_dropped=0`, `free_wraps=0`, `rejected_vsync=0` for all samples.
  Host mod suite (current run) 54 pass / 0 fail / 3 skipped (aarch64-gcc
  absent), scalar/NEON display paths byte-identical (`FAILS 0`). Final
  canonical `tg dev build --platform=zv900 --only=analog` artifacts:
  `analog_g2` 44,624 B SHA-256 `28494c97...` (clamped cubic display) and
  `analog_g2_daemon` 209,456 B SHA-256 `11349e17...`; live cubic-only soak
  held 60 fps, `good_dropped=0`, `free_wraps=0`, `rejected_vsync=0`,
  `fields_incomplete=0`, `fail=0`.
- **Live G3 A/B (LIVE + HOST, 2027-01-02).** G3 fw `01.00.1600` build
  `38460` ran Tinkerglass `0.5.0-dev-5eb96739-4c1918ef` + analog `0.11.1`
  (R1 5658 MHz NTSC, `video=1`, `sync=100`, `noise=0`, `-52 dB`, panel
  1920x1080 59.95 Hz) on the same source. Live captures: G2 16 daemon canvas
  frames (640x360 ARGB, pre-display) vs G3 13 panel frames (`tg dev snap`
  1920x1080, 16:9/HUD-off for geometry match, downsampled; G3 defaults 4:3 /
  HUD Center restored). G2 cleaner dark/neutral (stair channel spread 0 vs
  5-10 codes; dark temporal MAD 0.0-0.74 vs 1.48-2.47; neutral p75 MAD 1.48
  vs 1.98; RGB spread 0.26 vs 2.31) and sharper in 2.4-4.2 MHz multiburst
  (`1.000/0.959/0.934/0.944/0.954/0.708` vs
  `1.000/0.969/0.915/0.886/0.824/0.643`). G3 live bars are more saturated on
  yellow/cyan/blue (`.960/1.109/1.027/1.071/1.079/1.093` vs G2 live
  `.748/.891/1.013/1.047/1.033/1.034` spread/191; G2 Pigeon `snr_db=19`,
  offline fixture G2 `.90/1.03`), while G2 bars are closer to ideal 1.0 on
  cyan/green/magenta/red/blue. G3 default 4:3 preserves source aspect; G3
  16:9 matches G2's 16:9 fill. G2 capture is pre-display canvas and G3
  post-display panel (cubic scaler, default temporal/grain filters, stock
  overlays), not an optical/frame-aligned A/B.
- **Latency boundary.** The in-place strip path's measured software
  ready-to-push latency is sub-millisecond; with the measured display
  band-age delta (+0.28-0.35 ms/band; display main 20.0 -> 20.8 %, `scale_us`
  median 0.48 -> 0.76 ms) the offline strips-8 model is mean 15.34-15.44 /
  p95 22.08-22.17 / worst 24.74-24.99 ms at the measured 9.992 ms panel
  (0 rows >25 ms); optical glass-to-glass below 25 ms still requires
  synchronized high-speed camera/photodiode measurements.
- **Display scan-guard units (2027-01-02).** `view/g2/g2_display.c` now
  converts the elapsed microsecond vsync delta to nanoseconds before
  comparing it with the 8.986 us/row panel thresholds; previously the
  rolling-strip guard never fired at the 100 Hz panel rate. Keep the
  full-frame path (`g2-video0-nostrip`) as the comparison baseline until
  rolling strips are re-checked live after this correction.

## Why the host step remains

- The Pigeon CP hook/AGC/priority patches live in a volatile image loaded by
  host LK fastboot; a CP reboot returns to stock. There is no validated
  runtime upload path from inside G2, and mod compatibility rules correctly
  forbid writing `/vendor`/boot/partition data.
- The Pigeon sender needs `/dev/usb-ffs` on Pigeon, which the G2 mod
  compatibility rules reject inside a mod artifact; it stays in OpenDJI's
  host tooling.
- The mod uses direct `libduml`/VIDEO0 calls rather than `core.display`, and
  the G2 channel is fixed by the volatile Pigeon image; changing frequency
  needs a companion restart/bringup (no live X164 tuning path is exposed).

## Follow-up work

1. Optical glass-to-glass latency and panel tearing measurement with a
   synchronized camera/photodiode (the in-place scanline deferral relies on
   the panel vsync callback timing).
2. A verified in-goggle or runtime-owned Pigeon bringup flow, if the
   platform constraints ever allow it, and live channel tuning.
3. Broader hardware validation across G2 builds, antennas, weak signals and
   recordings before marking G2 support stable.
