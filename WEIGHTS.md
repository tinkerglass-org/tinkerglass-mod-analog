# How the four antennas are weighed

`hook/cp_mrc4.h`, on the radio's second core (`cp_offload`) or, with that off, on the goggles (`view/mrc4.c`): the same code.

The best sum of four antennas gives each the weight conj(h) / N: h its signal, N its noise. Until now N was taken to be equal and
h was the correlation with the strongest antenna, smoothed over some 0.5 ms. That had four faults:

- **The noise is not equal.** Goggles 3 on a desk, no transmitter, gain 35, eight raceband channels (2026-12-22): the antennas in
  the middle 6.7 to 7.6 and 10.8 to 12.5 dB, the fold-outs 10.2 to 11.8 and 8.7 to 11.3 dB (of a step squared). The same at
  gain 20 and 40, so it comes in before the gain. Elsewhere it was another pattern (5.5, 7.8, 8.6, 7.6 dB), so it has to be measured
  as the picture runs; constants would not do.
- **The strongest antenna's own noise counted as signal**: its correlation with itself is all of its power.
- **The samples' bias** (3/4 of a step in I and Q) looked like a signal common to all four.
- **A Wi-Fi beacon** held the smoothed weights for about 5 ms, 75 lines.

## The method

Per piece of 2016 samples (0.13 ms on the radio with `cp_offload`, or 3966 samples / 0.26 ms per four-antenna frame on the goggles with `cp_offload` off), from every 32nd, in integers:

1. y = the samples combined with the last piece's weights. c = each antenna's correlation with y. As y is cleaner than any one
   antenna, 63 samples are enough (124 on the 3966-sample goggles frame) without smoothing, and the weights follow antennas that turn quickly.
2. Signal S = |c|² / |y|², less what chance and the antenna's own part in y add. Where S is over a quarter of the power p2, FM's
   constant envelope says it more exactly: S = sqrt(2 p2² - p4), with p4 the mean 4th power.
3. Noise = p2 - S, averaged with an age-dependent shift (reaching 6 once settled at age 40: ~8 ms on `cp_offload`, ~17 ms on the goggles).
   Once settled, one piece clamped to 4× the previous noise moves it by ~5 % at most (`3/64`); early on adaptation is faster (at age 16,
   shift 3, an estimate 4× the previous noise raises the stored value by 37.5 %).
4. Weights in proportion to conj(c) / N, 8 bits.
5. A burst requires both conditions: at least one antenna is over 4 times the strongest antenna's last power, and at least one antenna's
   current power is less than twice its own previous power. For up to 48 pieces (~6.3 ms on `cp_offload`, ~12.4 ms on the goggles at 15.36 MS/s;
   Wi-Fi sends for 5.5 ms at most) the signal is taken to be as it was before, and all else is noise, so that antennas the burst hardly reaches still give a picture.

   After that the weights go on from the ones before, on purpose, and do not start again from the strongest antenna: with an interferer that
   stays on one antenna (simulated, 10 to 22 dB over a signal all four have) the sum keeps 9 dB, the best there is; started again by
   power it takes the interferer for the signal (-6 to -21 dB). A signal that appears at once after silence is in the sum after ~8 ms on
   `cp_offload` (~17 ms on the goggles) at most, with the other antennas up to 20 dB weaker.

The idea of weighing by noise from the 2nd and 4th moments came up through fpvDROID (Auburn), which has it from Play RX; the method
and the code here are our own.

## Numbers

Simulated, dB below the best possible sum (mean; CNR of an average antenna; noise as measured on the desk):

| | before | now |
|---|---|---|
| still antennas, 0 dB | 1.5 | 0.05 |
| still antennas, 4 dB | 0.7 | 0.02 |
| fading at 150 Hz, 0 dB | 2.9 | 0.06 |
| fading at 600 Hz, 4 dB | 2.1 | 0.03 |
| equal noise, still, 12 dB | 0.01 | 0.00 |

Recordings of a Goggles 3 (four antennas, 2026-12-09 and 11) through this mod's filter and decoder. Noise is the difference of
fields two apart, of a still camera:

| | noise before | now | pixels off by over 60 before | now |
|---|---|---|---|---|
| weak1 | 15.2 | 13.2 | 1.36 % | 0.43 % |
| weak2 | 19.1 | 12.1 | 3.64 % | 0.23 % |
| kitchen5 | 11.9 | 11.6 | 0.52 % | 0.41 % |
| out4 (strong) | 5.8 | 5.3 | 0.07 % | 0.06 % |

On a Goggles 3 (2026-12-22, no transmitter): 0 samples lost in 55 000 pieces, the radio's delay 116 → 123 us. Nothing runs on the
goggles' own cores. The hook has only the stack of its core's idle task: 404 bytes are known to be there, a version with 700
stopped the core. mod.json's `-Wframe-larger-than` keeps each function small; the deepest path is 400.

On the Goggles 3 the whole mod ran with it for two minutes without a transmitter (nothing lost, no restart), and O4 mode came
back afterwards.

Flown three times with the rest of the weak-signal changes, twice on a Goggles 3 and once on a Goggles N3 (2026-12-23,
[FOLLOW.md](FOLLOW.md)). Not tested yet: a link to an O4 aircraft afterwards.
