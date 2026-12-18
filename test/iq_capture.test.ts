// iq_capture.c, raw baseband capture: payload sizes, all 4 IQP formats roundtrip, and non-blocking drop accounting.
// Run: pnpm test (or tsx --test mods/analog/test/iq_capture.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdtempSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = mkdtempSync(join(tmpdir(), "tg-iq-capture-"));

before(() => {
  execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-std=gnu11", "-pthread",
    "-o", join(BIN, "iq_capture_test"), join(DIR, "iq_capture_test.c")], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("iq_capture: all 4 IQP formats roundtrip and non-blocking ring writer", () => {
  const r = spawnSync(join(BIN, "iq_capture_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
