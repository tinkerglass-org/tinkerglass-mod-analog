// Per-epoch N3 RFIC gain decision loop (n3_agc_step.h).
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdtempSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";

const { after, before, test } = linuxC;
const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = mkdtempSync(join(tmpdir(), "tg-n3-agc-"));

before(() => {
  execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-std=gnu11", "-o", join(BIN, "n3_agc_step_test"), join(DIR, "n3_agc_step_test.c")], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("n3_agc_step: fast unlocked step-down, locked cooldown and in-band stale handling", () => {
  const r = spawnSync(join(BIN, "n3_agc_step_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
