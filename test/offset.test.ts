// The DC offset after a change of gain: learnt again within a few blocks (offset_regain).
// Run: pnpm test (or tsx --test mods/analog/test/offset.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-offset-");

before(() => {
  execFileSync("cc", [
    "-O2", "-Wall", "-Wextra", "-std=gnu11",
    "-o", join(BIN, "offset_test"), join(DIR, "offset_test.c"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("the offset is learnt again after a change of gain", () => {
  const r = spawnSync(join(BIN, "offset_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

const haveA64 = ["aarch64-linux-gnu-gcc", "qemu-aarch64"].every(t => spawnSync("sh", ["-c", `command -v ${t}`]).status === 0);
test("NEON offset correction matches all 256 phases and partial vectors", { skip: !haveA64 }, () => {
  const bin = join(BIN, "offset_test_a64");
  execFileSync("aarch64-linux-gnu-gcc", ["-O3", "-std=gnu11", "-static", "-o", bin, join(DIR, "offset_test.c"), "-lm"]);
  execFileSync("qemu-aarch64", [bin], { timeout: 120000 });
});
