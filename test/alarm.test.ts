// The signal alarm (view/alarm.h): armed by a good picture, one alarm for a fading signal, silence once a picture is gone for
// good. And that the setting's options are the viewer's.
// Run: pnpm test (or tsx --test mods/analog/test/alarm.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { readFileSync, rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { hostC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = hostC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-alarm-");

before(() => {
  execFileSync("cc", ["-O1", "-Wall", "-Wextra", "-std=gnu11", "-o", join(BIN, "alarm_test"), join(DIR, "alarm_test.c")], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("when the alarm sounds", () => {
  const r = spawnSync(join(BIN, "alarm_test"), { encoding: "utf8", timeout: 60000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

test("the setting's options are the viewer's", () => {
  const f = JSON.parse(readFileSync(join(DIR, "../mod.json"), "utf8")).config.signal_alarm;
  assert.deepEqual(f.options, ["Off", "Soft", "Loud"]);
  assert.equal(f.default, "Soft");
  assert.match(readFileSync(join(DIR, "../view/settings.c"), "utf8"), /ALARM\[\] = \{ "Off", "Soft", "Loud", NULL \}/);
});
