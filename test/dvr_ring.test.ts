// Rolling DVR recovery ring buffer: rate limiting, wraparound, window slicing, and signal-loss freeze.
// Run: pnpm test (or tsx --test mods/analog/test/dvr_ring.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdtempSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = mkdtempSync(join(tmpdir(), "tg-dvr-ring-"));

before(() => {
  execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-std=gnu11",
    "-o", join(BIN, "dvr_ring_test"), join(DIR, "dvr_ring_test.c")], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("dvr_ring: rolling buffer, signal-loss freeze, suggestion trigger, and replay window", () => {
  const r = spawnSync(join(BIN, "dvr_ring_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
