# N3 CEVA receiver

The service starts this worker only on Goggles N3 with firmware 01.00.0900,
all four antennas, CP offload enabled and an explicit CEVA selection.
CP remains the default. The viewer, receive hook and CP hook form one
package. Keep them together.

## What to review

1. [The supervisor](../../view/service.c) owns the radio lock through
   startup, viewing and recovery. A retune, pause, settings restart or
   failed CEVA viewer must return to stock before another session.
   A new digital command during startup takes precedence over viewing.
   The service rereads engine settings after loading. The viewer also
   checks its launch arguments against the settings before opening USB.
2. [Startup](../../view/mrs.c) checks the radio state and CP interface,
   verifies the staged data by reading it back, then compares all 4,032
   output bytes for a fresh input. The CP gets a single-use token for the
   selected bandwidth only after the comparison and cleanup succeed.
3. [The CP](../../hook/mrs_cp.h) submits complete, contiguous blocks with
   time to finish. The worker reads from the ring and writes to a separate
   result buffer. The CP checks the reply and one rotating sample before
   publishing. Ring splits and skipped submissions use CP for that block.
   A failed job latches CP for the stream and recomputes the same block
   with the same weights.
4. [The viewer](../../view/mrc_report.h) validates the producer slot,
   frame sequence and USB completion marker. The HUD expires a stale
   reading after 500 ms. Loss of progress or a broken stream ends the
   CEVA viewer.

## Recovery

The service records DSP ownership before preparation. On a cancelled
startup it can revoke an unused token and stop the startup job. Once a
viewer has used the token, only CP can issue STOP. The service checks
CP's acknowledgement and reads the complete matching STOP reply twice
before asking DJI to restore the radio.

A dead service, uncertain trigger or missing STOP keeps the DSP pages
reserved. Restoration of O4 is still attempted when disarmed. Even if
that succeeds, the service refuses another session for the rest of this
boot. Never clear the marker by hand. A valid ID from a different boot
can expire. Unreadable and malformed markers cannot.

For CEVA recovery, the service observes the boot ROM with DJI's agent
stopped and the old runtime absent. It restarts the agent and watches
for the download loader, then the runtime alone. Only DJI supplies
firmware on this path. The service claims the new receive interface,
checks both bulk endpoints and reads the active USB configuration with
a standard control transfer. It checks that the agent is still running.

A failed check blocks further sessions for this boot. This prevents
the launcher from repeatedly resetting the radio. A requested shutdown
can defer verification to the next service without changing the saved
mode. Never remove a recovery marker manually.

## Reproduce the images offline

The regular SDK build consumes [mrs_image.h](../../view/mrs_image.h).
To verify it, point `OPENOFDM` at a checkout of
[OpenOFDM 4790ad2](https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/tree/4790ad2bd8a533cefb4eb6c18c078f6cf300b849).
The generator checks the source hashes before importing the assembler
and simulator. Run from the Analog repository root with Python 3.11 or later
and NumPy installed.

```sh
OPENOFDM=/path/to/checkout python3 -B tools/ceva/shared_image.py --check
```

Both widths must pass simulated startup, two known-answer jobs and STOP.
Omit `--check` to regenerate the header after a source change. See
[third-party credits](THIRD-PARTY.md).

## Comparing two runs

The N3 radio log reports ten-second intervals. Compare equal windows
after start-up with sync on the same channel and standard. Weight
`ring_to_usb_us` by `n` and `last_to_queue_us` by `fields`. The first
measures the last sample in a piece through radio USB submission.
The second measures arrival of the last decoder block of a field through
return from the screen queue call. These intervals cover different units
of work. Do not add them or treat them as camera-to-display latency.
The engine counters and overruns are per interval. Display drops, errors
and the CP maximum are cumulative for the viewer session.

## Validation limits

On one N3 with synchronized NTSC, CPU and DSP each ran at 10 and 20 MHz
for a 60-second measurement window per configuration. Both DSP runs
acknowledged STOP and verified stock radio recovery. These measurements
predate the selector rename. The renamed selector was also checked during
analog reception. No camera-to-screen measurement was made.

The simulator models DMA as instantaneous. It cannot measure contention
or establish that a crashed worker has stopped. Recovery from interruption
during active DMA remains unverified. Keep this experiment on the bench.
PAL at both widths, search, retuning and transitions to O4 still need
hardware checks.
