# Analog viewer performance

For Goggles 3 on firmware 01.00.1600. Host tests alone cannot establish a temperature, power or camera-to-eye improvement.

## Low latency (beta)

Off by default. The idea of measuring the backlog in time and splitting decoding follows
[Raven v0.1.06](https://github.com/raven-analog/raven/releases/tag/v0.1.06).
This implementation uses the existing cleaner and decoder threads. The cleaner processes
FM phase, clicks and noise for the next block while the decoder handles sync and colour
in order. The scaler already receives growing fields and the end of each field immediately.
No extra worker, affinity setting or batch wait is needed. The ring reserves about 1 MiB
more address space for the intermediate samples. Changing the setting restarts the picture.

When the oldest and newest timestamps in the decoder queue span more than 12 ms,
skip toward 6 ms of backlog. Keep at least one block. Advance sync over the gap,
including earlier losses. The thresholds need bench validation. Replay never trims.

Read the ten-second perf records with the same source, bandwidth and camera for each run.
Compare CPU use, missed clear fields, skipped_blocks, backlog_max_ms and line_panel_p50_ms,
line_panel_p95_ms and line_panel_p99_ms. These are estimates for row groups in chase mode
rounded to the nearest millisecond. 64 includes the upper tail and -1 means no samples.
They cannot establish end-to-end latency. Compare actual video, power and temperature
before enabling this by default. Hardware checks for the new path are pending.

## Viewer work

- AArch64 NEON computes 16 phase differences at a time. It measures noise relative to the mean of each 64-step block, including a shorter final block.
- DC correction skips the sample lookup whenever the quantized map leaves all 256 values unchanged. Forgetting an offset clears the flag without rebuilding the table.
- Each queue signals its consumer when the first item arrives. The decoder signals the cleaner when a full queue has space. The scaler has one waiter. Queue capacities, priorities and screen pacing stay the same.
- The horizontal scaler computes edge indices once. All 16-byte loads stay within the source row, including the first and last groups. Two available luma lines or the two chroma planes share the same indices and cubic weights. A single available luma line is processed immediately.
- When the display owns every buffer, the scaler checks again on each decoder update through the end of the field. It retains the decoded lines and catches up from the first one if a buffer returns. There is no extra waiting period or extra buffer.
- The cleaner publishes signal and antenna statistics under the queue lock. Service mode skips the per-block and per-row timings used by the interactive console. The decoder polls radio statistics at most four times a second during playback and checks once more on stream failure.

## Reading `radio.log`

Match the ordinary report and the `perf` line by wall time and elapsed seconds `t`. The viewer resets `t` on startup. Each line has a separate slot in the bounded writer and can be dropped if its slot is busy. Queue peaks and counters cover the current `window` in seconds even if a previous line was dropped. Startup samples discarded before decoding are excluded from the first interval.

- `process_cpu_pct` measures CPU time across viewer threads. One busy core is 100%. `decoder_cpu_pct` is the main thread's share in the same units. A value of -1 means unavailable. Stock services and Sparrow2 run separately.
- `usb_frame_MiB_s` counts validated frame bytes, including headers and frames discarded when the queue is full. It excludes other USB traffic. Compare like antenna modes because their payload formats differ.
- `radio_queue` and `decoder_queue` count pending frames and blocks, including an item being consumed. `radio_peak` and `decoder_peak` start each window at its initial depth. `radio_overruns` counts frames discarded by the viewer. The ordinary report counts lost samples as the decoder consumes the next block carrying the gap.
- `shown_fields` counts fields submitted to the screen or completed while following the panel. `late_fields` counts fields started without a free scaler slot. `no_buffer` counts fields that still lacked a screen buffer at the end. `recovered_fields` is the subset of `shown_fields` submitted after an earlier buffer request failed. Earlier builds dropped the field on the first failed request.
- `line_panel_mean_ms` and `line_panel_max_ms` estimate the internal delay for `line_groups` groups of rows while the panel follows the picture. `missed_groups` counts estimated misses. A delay of -1 with zero groups means no valid measurement. External camera-to-eye latency needs a separate test.
- `missed_fields` counts shown fields with at least one estimated miss. `missed_clear_fields` counts the subset the decoder classified as clear. These fields can still be in sync. The group counter updates as rows are written and the field counters update at completion, so a field may cross a reporting boundary.

## Bench comparison

Use the same video source, bandwidth, antenna mode, brightness, cooling and ambient temperature on both builds. Compare the current release against this change with Low latency off, then on. Record power and temperature over matching intervals. Stop on any thermal warning.

Check PAL and NTSC with a clear picture, a fade and reacquisition. Compare sample loss, backlog, missed clear fields and display timing. Verify recordings, playback and returning to O4. For end-to-end delay, film the source and the display together with a high-speed camera. Report the sample count, timing resolution and tail percentiles alongside the median.

The web panel reads only the latest status file. It waits for the report timestamp to advance and hides performance values after 15 seconds without another update. A channel change or lost link invalidates the previous report.
