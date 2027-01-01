// The analog viewer's measurement log (view/measure.h): its rows, and that it is on only while its flag file is there.
// Run: pnpm test (or tsx --test mods/analog/test/measure.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { hostC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = hostC;
const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-measure-");

before(() => {
  execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-Wno-unused-function", "-std=gnu11", "-o", join(BIN, "measure_test"), join(DIR, "measure_test.c"), "-lm", "-lpthread"], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("measure: a row matches its header, the flag file turns it on and off, a full file is moved aside", () => {
  const r = spawnSync(join(BIN, "measure_test"), [BIN], { encoding: "utf8", timeout: 20000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
