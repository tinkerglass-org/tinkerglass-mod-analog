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
