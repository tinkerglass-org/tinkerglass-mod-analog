# Synthetic RF bench

`rf_reset(pal, seed, bandwidth_mhz)` starts one deterministic stream.
Use 0 for NTSC or 1 for PAL and 10 or 20 MHz. Pass one packed RGBA field to
`rf_field` at a time, 640 × 240 or 640 × 288. Supply two independent buffers
of at least `RF_CAPACITY` bytes each. Both return phase in 1/256 turns at
15.36 MS/s. Process the **returned count** on each stream. Never infer a
field boundary from the nominal count when testing timing changes.

For a first run try seed 1337, 20 MHz, CNR 10 dB, echo 0.12, interference 0.20,
fade 0.12, 240 impulse events, clock error +20 ppm, restart 0. Start from a
fresh reset when comparing different settings. Gain and filter history carry
over when changing the channel midstream.

| Input | Interpretation |
| --- | --- |
| CNR | Nominal direct carrier to complex noise power ratio in dB after ideal combining and pair averaging, before analog filtering or fading. At 60 dB the added noise is off. Below 10 dB the carrier weakens against a fixed floor. |
| Echo | Reflected carrier amplitude relative to each direct path, 0–1. Per-antenna delays vary by fractional samples. Rotating phase can reinforce or cancel the direct path. |
| Interference | Relative voltage of a frequency-dithered adjacent signal around +5.8 MHz, 0–1. Bursts repeat at 11.3 and 102.4 ms intervals with seeded start phases. |
| Fade | Depth of smooth dips on four direct paths at different rates and starting phases, 0–1. |
| Hits | Count of short strong interferers, each dominating the incident waveform for 4–16 samples at the output rate. They may overlap and clip at the ADC. |
| Clock error | Camera speed in ppm, bounded to ±1000. Positive error makes the field shorter. Fractional time carries into the next field. |
| Restart | Nonzero for **one call** restarts camera timing, inserts 4,543 sample times of unmodulated carrier and begins a new field. Both arms receive the same discontinuity and retain their receiver histories. |

## What runs

The existing camera in `simulator/channel.c` supplies a clean FM phase trace.
The bench interpolates it on the shorter phase arc. Four fixed antenna phases
and relative powers (36%, 25%, 25%, 14%) are a test scenario. Each receiver
has independent complex Gaussian noise. A small slowly drifting DC bias models
residual zero-IF leakage on the impaired path. The 10 MHz profile uses a short
FIR before quantization at 15.36 MS/s. The 20 MHz profile samples at 30.72 MS/s
and averages pairs inside upstream's four-antenna integer combiner.

Each arm has its own upstream gain controller, combining state, channel filter,
phase conversion and offset measurements. The gain decision takes effect one
block later. Both use file-replay offset tracking. The last block in a call
may be shorter than 2016 samples. The clean reference shares camera drift and
restart timing, with no added impairments. A clean run from reset (CNR 60 dB,
all other impairments zero) produces identical phase streams.

This is a repeatable stress model with assumed propagation, gain latency,
front-end bandwidth and offset levels. The source is quantized to eight-bit
phase before interpolation. This limits high-frequency precision, especially
for the oversampled profile. The model has no calibration against an N3 antenna
array or transmitter. The adjacent signal does not reproduce any particular
wireless protocol. Receiver sample loss, physical transport, display timing,
radio control and access to real hardware are outside this component.

## Native tests

From the repository root on Linux or WSL run

```sh
cc -O3 -std=c11 -DCVBS_OUT_YUV -DIQP_NO_STDINT \
  simulator/lab/rf/rf.c simulator/lab/rf/test.c simulator/channel.c \
  view/iqlp.c view/fm_cvbs_demod.c -lm -o /tmp/rf_test
/tmp/rf_test
```

The bench includes `view/offset.c` directly to reset the private measurement
cadence on replay. Leave `view/offset.c` out
of the link line. The tests cover both video standards and both bandwidths,
clean equality, lock and brightness, fractional drift, restart, deterministic
replay after severe impairment and reference isolation. To check memory and
arithmetic, add `-fsanitize=address,undefined,float-cast-overflow` and
`-fno-sanitize-recover=all` with a supporting native compiler.
