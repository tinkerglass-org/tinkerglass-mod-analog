// beeper.c on the host, DJI's player replaced: what the analog programs send over the socket is played, the newest pattern
// first and nothing broken.
// Run: pnpm test (or tsx --test mods/analog/test/beeper.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-beeper-");

before(() => {
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-std=gnu11", "-I", join(DIR, "../../../device/sdk"),
    "-o", join(BIN, "beeper_test"), join(DIR, "beeper_test.c"), "-ldl", "-lpthread",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("beeps over the socket: the newest one plays, others and broken ones do not", () => {
  const r = spawnSync(join(BIN, "beeper_test"), { encoding: "utf8", timeout: 60000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
