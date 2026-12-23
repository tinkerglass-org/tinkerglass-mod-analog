# Reception HUD after signal loss

On a sample with no video, the HUD clears its remembered signal level,
antenna levels and sync percentage. The first picture then sets fresh
bars and colour. Continuous reception keeps the usual smoothing.

The host regression uses synthetic samples on the N3 and Goggles 3 antenna
layouts. A change from −75 to −76 dB and 80% to 79% sync stays filtered
during reception. After NO SIG the same readings give one bar on A2
and amber. Both layouts passed on Linux and under AArch64 QEMU.

Physical display behaviour remains unverified. For a bench check, keep
the aircraft off and use an independent video source. Check that NO SIG
clears the bars and that the first returning picture shows fresh readings.
The HUD change does not alter tuning or radio control.

The SDK dd24012 strict N3 source check flags radio.c for SELinux access
and warns about execution paths in entry.c and screen.c. The same findings
occur on unchanged Analog 95fd2c1. Package checks alone cannot clear them.

## Antenna changes and stalled video

A pair shares one measured level. Both rows now use the same smoothed
value even if one antenna changes. Four-antenna reception still displays
each antenna's own level. Switching modes discards the previous mode's
bar history.

The sync window starts again when the HUD sees NO SIG or the decoder
counters stand still for two samples. One missed sample still leaves the
window intact. In a synthetic test, the first interval with 5% of lines
on time after a stall reports 5%, even after a clean stream.

The HUD tests passed for both layouts under AArch64 QEMU and with native
address and undefined behaviour sanitizers. Counter wrap and mode changes
were simulated. Neither change has been verified on physical goggles.

## Battery reports

The HUD checks the file identity, report position, percentage and charging
state. It accepts a changed report after a rewrite and the same reading
from a replacement log. It remembers expired reports so unrelated writes
cannot bring a stale battery percentage back. An identical rewrite at the
same position in the same file is indistinguishable from an old report.

Host tests use synthetic logs, including incomplete fields, a replacement
file and counters at 0% and 100%. Actual N3 log rotation remains unverified.
