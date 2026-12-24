# Offline radio recordings

The receiver lab accepts regular files containing **IQP1 packets in sampling order**. A goggles DVR movie is already decoded video. It can provide a scene for synthetic RF tests, but it cannot recover the original antenna samples. No live input or device setup is involved here.

## Input formats

Each packet begins with the little-endian 16-byte header defined in [view/iq_pack.h](../../../view/iq_pack.h). The reader expects the four literal bytes `IQP1`, a 16-bit sequence number, an 8-bit format, an 8-bit shift or gain value, a 16-bit sample count `n`, a 16-bit peak and a 32-bit missing-sample count `lost`. Gain and peak are metadata. The low four bits of the format select the representation. Bits 4 and 5 select the antenna and bit 7 marks a pause.

| Format | Compact bytes following the header | Treatment |
| --- | ---: | --- |
| PHASE8 (1) | n | Phase in 1/256 turn per code |
| IQ44 (2) | n | Upstream packed-I/Q phase table |
| PH8X2 (3) | 4 + 2n | Two-antenna prelude and paired phases, upstream pair combiner |
| IQ8X4 (4) | 8n | Four signed I/Q pairs, upstream combiner and low-pass filter |
| IQ8_MRC4 (5) | 16 + 2n | Four little-endian power words, signed combined I/Q, upstream scaling and low-pass filter |

`replay_open(path)` uses compact packets and the 20 MHz profile. `replay_open_mode(path, bandwidth_mhz, small_cp)` selects 10 or 20 MHz for the IQ8X4 bias correction, which the file header cannot specify. Both use a 15.36 MS/s decoder clock. With `small_cp=1` each record must be a complete 4,096-byte IQ8_MRC4 piece with 2,016 samples, 28 trailing bytes and a nonzero completion word. No other transport padding, request headers or trailing statistics are expected.

The upstream viewer's file loop reads `n` payload bytes. For formats with multiple bytes per sample, this reader follows the actual packet definitions above. One-byte formats can contain up to 65,520 samples, processed in offset blocks of up to 8,192. Multibyte formats must fit the receiver's 8,192-sample processing block and 65,520-byte payload limit. Use one format and one continuous sequence per file. Sequence numbers wrap from 65,535 to 0.

## Replay and scoring

Opening a recording checks the entire file, rewinds it and resets DSP state. A read returns the packet's sample count and the total number of missing samples **before** it. Apply that gap once to each decoder. Empty packets carry their lost samples to the next packet. Sequence gaps, truncated packets, invalid sizes, mixed formats, a dangling gap at EOF and invalid preludes fail the run. The format contains no payload checksum. Well-formed sample corruption cannot always be detected.

The lab uses upstream file-mode offset learning and antenna joins. The upstream join helper skips one-sample packets, so the reader handles those locally. It applies the antenna rotation and estimates the phase step from the previous corrected sample when there is no gap. A pause resets I/Q filter history. Its duration remains in the sample clock. Playback reaches EOF once and does not loop. The benchmark runs as fast as the host permits.

For a PHASE8 recording exported by this simulator, `replay_open_derived(path)` preserves the exact bytes already passed to the decoder. This explicitly skips a second offset correction and antenna join. Other formats are rejected. Raw and processed PHASE8 have the same packet header, so choose this mode only for a known processed stream.

Real recordings have no simultaneous clean reference. A repeatable A/B run can compare recovered locks, timing, dropouts and what the two paths display. A difference between those pictures alone cannot establish which one is closer to the true scene.

## Native test

From the repository root on Linux or WSL, run

```sh
cc -O3 -std=gnu11 -DCVBS_OUT_YUV -DIQP_NO_STDINT \
  simulator/lab/replay/replay.c simulator/lab/replay/test.c \
  view/iqlp.c view/mrc4.c view/pair.c -lm -o /tmp/lab-replay
/tmp/lab-replay
```

The test creates temporary synthetic fixtures for all five formats. It checks output against upstream DSP functions, both bandwidths, compact and padded CP pieces, sequence wrap, retained gap time, filter resets, long phase frames, repeated opening and malformed input. Physical radio captures are still needed to verify field behavior.
