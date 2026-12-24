# SPDX-License-Identifier: AGPL-3.0-or-later
"""Compile the live modules and, when available, exercise them in Node."""
import os
import shutil
import subprocess
from pathlib import Path

import preview


def verify(test):
    clang = shutil.which(os.environ.get("CLANG", "clang"))
    if not clang or not shutil.which("wasm-ld", path=os.path.dirname(clang) + os.pathsep + os.environ["PATH"]):
        test.skipTest("live preview needs clang and wasm-ld")
    example = preview.HERE / "example"
    for i, trial in enumerate([None, example, *test.trials]):
        binary = test.temp / f"player-{i}.wasm"
        preview.build(trial, binary)
        data = binary.read_bytes()
        test.assertEqual(data[:8], b"\0asm\x01\0\0\0")
        for name in ("memory", *preview.EXPORTS):
            test.assertIn(name.encode(), data)
        if shutil.which("node"):
            subprocess.run(["node", "-e", SMOKE, binary, str(i)], check=True)


SMOKE = """
const assert = require('assert').strict;
const moduleBytes = require('fs').readFileSync(process.argv[1]);
const sim = new WebAssembly.Instance(new WebAssembly.Module(moduleBytes), {env: Math}).exports;
for (const pal of [0, 1]) {
  const height = pal ? 288 : 240;
  const frame = i => Buffer.from(new Uint8Array(sim.memory.buffer, sim.sim_output(i), 640 * height * 4));
  const stats = new Float32Array(sim.memory.buffer, sim.sim_stats(), 22);
  sim.sim_reset(pal, 1337);
  sim.draw_target(sim.sim_input(), height, 0);
  for (let n = 0; n < 12; n++) sim.sim_step(60, 0, 0, 0, 1, 0, 1);
  sim.sim_render(1);
  assert(stats.every(Number.isFinite));
  assert.equal(stats[12], height);
  const a = frame(0), b = frame(1);
  assert(a.equals(frame(2)), 'clean upstream differs from reference');
  if (process.argv[2] === '0') assert(a.equals(b), 'baseline mismatch');
  if (process.argv[2] === '1') assert(!a.equals(b), 'example failed to alter color');
  sim.sim_render(0);
  assert(a.equals(frame(1)), 'bypass mismatch');
  sim.sim_render(1);
  assert(b.equals(frame(1)), 'toggle changed history');
}
"""
