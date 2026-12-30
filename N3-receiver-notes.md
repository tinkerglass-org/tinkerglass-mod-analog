# N3 receiver evaluation

What was measured for the Goggles N3 and why the port does what it does. The mod runs on 01.00.1500; what was measured on
01.00.0900 says so and was not measured again.

## The radio's own DC correction

The radio corrects the offset itself: a quick way that sets a new value every
millisecond, and a slow one. For the first 32 samples of each millisecond the
quick one leaves its correction out, so the signal is there with the
receiver's raw offset (500 to 1120 steps, several times a weak carrier), and
each new value is a step of 0.16 to 0.20 of the carrier's radius. In the
picture that was a short dark dash every millisecond and stripes between them.

The switch in the calibration tables, which turns it off on the Goggles 3,
does not reach the receivers on the N3. One word of the radio's program does
(`quick_dc` in contract.json). Measured with a transmitter on 01.00.0900
(2026-12-19, 3 captures before, 2 after): the offset in those 32 samples went
from 500 to 1120 steps to below 5, the steps to 0.01 to 0.02 of the radius.
With the slow one off too there is no gap either, but a steady offset of up
to 1210 that takes away from the range.

What the slow correction leaves is a few percent of the signal, as on the
Goggles 3 (median 2.2 to 3.0 steps in noise of 26 to 29 at the highest gain),
and the goggles take it out there too (`view/offset.c`). The radio follows no
offset any more. Error of the phase steps in 1/256 turn, from 43 ms of real
signal with real noise of the receiver added, through the radio's code:

| Carrier to noise, each antenna | None, as now | The tracker before | OpenN3Display's | No offset at all |
| ---: | ---: | ---: | ---: | ---: |
| 4 dB | 16.41 | 17.76 | 16.50 | 16.34 |
| 8 dB | 9.37 | 9.75 | 9.39 | 9.34 |
| 14 dB | 4.58 | 4.71 | 4.56 | 4.55 |
| 26 dB | 1.32 | 1.29 | 1.26 | 1.26 |
| no noise added | 0.69 | 0.58 | 0.57 | 0.57 |

## Path alignment

The radio writes every sample twice (the 16-byte DUAL format) when its
antennas have different delays. The hook brings them to one delay before
tuning (`pk_cal_align`, as on the Goggles 3), looks at the first samples of a
stream, and takes a new receive window where they still come twice. The mode
conversion folds the final tap into its neighbour, so it only applies to small
final taps. On our goggles (01.00.0900, 2026-12-18) it was needed in about
half of the starts and always worked.

## Four antennas

DJI's firmware receives with two of the four and calibrates only those. The
other two get noise for their I/Q correction, marked as valid: a mirror image
as strong as the signal. The hook gives them none at all (2026-12-19).

## The search and the bandwidth

Since 01.00.1500 the N3's search is the Goggles 3's: a list of two entries,
each a channel with its bandwidth, 480 ms an entry. The hook writes the entry
the search is not on, moves the search's count of milliseconds there, waits
35 ms and holds it with the Goggles 3's own word. Held any other way the
stream paused for 6 ms every 2 to 3 s. 24 starts with changing channel and
bandwidth (2026-12-29): all there, the first frame after 60 to 110 ms, all four
receivers on. 20 s each at 10 and 20 MHz and 11 minutes at 20 MHz: nothing lost.

Core cycles a sample with small pieces, of 40.6: 5 on the first core, 63 to 75
on the second for its longest piece.
