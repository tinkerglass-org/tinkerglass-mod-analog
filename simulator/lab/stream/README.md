# Native streaming benchmark

Build the Linux or WSL checks from the repository root.

```sh
cc -std=c11 -O3 -Wall -Wextra -DCVBS_OUT_YUV \
  simulator/lab/stream/stream.c simulator/lab/stream/stream_test.c \
  simulator/channel.c simulator/lab/stream/display.c \
  view/fm_cvbs_demod.c view/picture.c -lm -o /tmp/tg-stream-test
/tmp/tg-stream-test
```

The test compares every completed clean NTSC and PAL picture against the original
whole-field bench and checks the read buffer partway through the following field.
It also checks independent stream clocks, multi-field skips, history-preserving
statistics reset and the timing of a deliberately buffered control.

## Integration

Pass each packet of 15.36 MS/s phase bytes to `stream_push` once for A and once
for B. Path 2 receives the independent clean signal when available. Specify the
number of missing samples immediately before the packet with `lost`. A positive
gap calls upstream `fm_cvbs_skip`, advances parity across multiple field boundaries
and resets private experimental state. Only one picture is published on a
multi-field skip. `stream_fields` includes predicted boundaries and `stream_last`
is the exclusive end of the piece reporting the latest one. Compare snapshots
on the same sample clock. The Y and UV pointers always expose the most recent
completed 1440 × 1080 NV12 output. The reference never runs an experiment.

To benchmark one experiment, add `-DLAB_TRIAL -I/path/to/experiment` and that
experiment's C source to the compiler invocation. Choose one mode at reset.

* `STREAM_BASE` uses the unmodified phase decoder and display for every path.
* `STREAM_TRIAL` calls B's packet-level `lab_process` only. Use it for sync
  recovery. A trial that needs `lab_picture` would be bypassed in this mode.
* `STREAM_FIELD` also calls `lab_picture` on the field boundary. The adapter
  receives the height latched at field start and each row as first received,
  even if the decoder revisits a line while acquiring sync. Without `LAB_TRIAL`,
  this mode measures holding alone with the same baseline pixels.
* `STREAM_ROWS` uses the trial's `rows.c` and `-DLAB_ROWS` on B. It requires
  no whole-field implementation or decoder snapshot. The unmodified decoder
  supplies a stable prefix of raw rows, staged in the display's existing field.
* `STREAM_COMPARE` links both methods with both defines. A uses the original
  whole-field algorithm and B uses streaming. Both share input bytes only.

The streaming API in `rows.h` exposes four functions. Initialize with
`lab_rows_reset()`. Call `lab_rows_ready(decoder, height, arrived, finish, strength)`
on the received prefix. The exclusive ready limit must never decrease or
exceed `arrived` and must equal the field height on finish. Call
`lab_rows_apply(field, decoder, first, end, strength)` on each released batch
before upstream picture filters. It must leave the decoder, other planes and
rows outside the batch untouched. `lab_rows_bytes()` reports private storage.
Use the field's latched height because the decoder can already be reporting
the following standard. A gap or decoder line rewind resets filter history.
The field adapter bypasses that partial field. The streaming adapter bypasses
the remaining rows and cannot undo rows already released. Check the matched
interval count before interpreting differences during signal loss.
Non-ending skips wait for the following packet before advancing the display.

## Reading the measurements

The decoder consumes at most 2,016 samples at a time. As lines become available
the scaler takes batches of up to eight in order. It calls upstream `field_calm`,
`picture_across`, `picture_ready` and `picture_down`. Field-only experiments save
the input availability times and replay the same batch boundaries after the
whole field arrives. No candidate receives extra time for holding its output.

* Decoder timing includes skips and streaming trial processing. Filter timing
  includes line copies, temporal and spark filtering, line retention and scaling.
  Row staging is included in total filter time and excluded from the batch
  percentiles. Trial timing counts the field callback and its copy, or the
  calls to check readiness and process streaming batches. Compare total trial
  time per field across modes since a call covers different amounts of work.
  Measurements use monotonic elapsed host time. p99 is the upper bin containing the nearest
  rank, at most 0.8% bin width or 1 ns. Maxima use the original measurements.
* The deadline model simulates a serial decoder worker and a serial scaler
  worker per path at the incoming sample rate. The scaler waits for decoding
  and the preceding batch. Each output batch is due at the arrival time of
  the piece providing its last required input line plus `lead_us`. Late rows
  and batches include compute and queueing. Buffer delay counts only the
  extra wait for later input lines or a field boundary, averaged by output row.
  A zero wait still leaves the intrinsic decoder and scaler latency.
* `pending_peak` counts received input lines still waiting after each packet.
  Hold percentiles are weighted by the number of released display rows.
  `blocked_rows` counts rows that spent more than the lead budget waiting for
  input alone. `late_rows` includes the host processing and queueing costs too.
  A gap or missing sync can increase the elapsed wait for just one later line.
  `row_state_bytes` is the extra persistent row-filter storage.
* `stream_clear_stats` keeps decoder history, timing queues and partial fields.
  Output rows can arrive before their field is marked complete. A short
  measurement window can contain a partial field at either end.
* `state_bytes` is the per-path DSP and staging allocation, including the two
  NV12 buffers and the decoder snapshot for a whole-field trial.
  It excludes the instrumentation histograms, caller buffers,
  shared tables, stack and the linked experiment's private data. Compare
  `size` on baseline and experiment builds to inspect the latter separately.

This models phase input through display-row availability on the host. It omits
RF processing time, concurrent CPU contention, transport, screen scanout and
hardware scheduling. A simulated deadline miss does not drop a picture.
