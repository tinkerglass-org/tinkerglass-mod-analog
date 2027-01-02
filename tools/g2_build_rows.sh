#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# Ported from tinkerglass-org/tinkerglass#382 (mishanw): build offline row filters.
# Cross-build standalone Cortex-A7 Linux pipe filters, with no deployment.
set -euo pipefail
cd "$(dirname "$0")/.."
out=${1:-out/g2-bench/rows}
mkdir -p "$out"
zig=${ZIG:-$(command -v zig || true)}
flags=(-std=gnu11 -O3 -ffp-contract=off -Wall -Wextra -DCVBS_OUT_YUV -DCVBS_ROW_SINK -DTG_RECEIVER_LAYOUT=2)
units=(pigeon/worker.c pigeon/sender.c pigeon/encoder.c view/fm_cvbs_demod.c)
receiver=(pigeon/unpack.c pigeon/receiver.c)
cc -O2 test/g2_rows_signal.c -lm -o "$out/signal"
cc "${flags[@]}" "${units[@]}" -lm -o "$out/rows-host"
cc -O3 -Wall -Wextra -DTG_RECEIVER_LAYOUT=2 "${receiver[@]}" -o "$out/unpack-host"
if [ -n "$zig" ]; then
  "$zig" cc -target arm-linux-musleabi -mcpu=cortex_a7 -static -s "${flags[@]}" "${units[@]}" -lm -o "$out/rows-arm"
  "$zig" cc -target aarch64-linux-musl -static -s -O3 -DTG_RECEIVER_LAYOUT=2 "${receiver[@]}" -o "$out/unpack-arm64"
  file "$out/rows-arm" "$out/unpack-arm64"
else
  echo "zig not found; built host tools only" >&2
fi
