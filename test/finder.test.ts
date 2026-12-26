// The finder: its logic (finder.h), and the quick bar's way to it and back with the toolkit's host build: keys from
// $TG_UI_KEYS, nothing tuned, its socket gone after.
// Run: pnpm test (or tsx --test mods/analog/test/finder.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdirSync, readdirSync, readFileSync, rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const MOD = resolve(DIR, "..");
const REPO = resolve(DIR, "../../..");
const CONTRACT = JSON.parse(readFileSync(join(REPO, "contract/device.json"), "utf8"));
const { analog_dir: DATA, log: LOG, run: RUN } = CONTRACT.paths;
const TMP = tmpDir("tg-finder-");

before(() => {
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-std=gnu11", "-I", join(REPO, "device/sdk"), "-I", join(REPO, "device/runtime/common"),
    "-I", join(REPO, "device/lib/ui"), "-o", join(TMP, "finder_test"), join(DIR, "finder_test.c"), "-lm",
  ], { stdio: "inherit" });
  const { src } = JSON.parse(readFileSync(join(MOD, "mod.json"), "utf8")).build.bins.quickbar as { src: string[] };
  execFileSync("cc", [
    "-DTG_HOST", "-O1", "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-format-truncation", "-std=gnu11",
    "-I", join(REPO, "device/sdk"), "-I", join(REPO, "device/runtime/common"), "-I", join(REPO, "device/lib/ui"),
    "-o", join(TMP, "quickbar"), ...src.map((f) => join(MOD, f)), join(REPO, "device/lib/ui/ui.c"),
    join(REPO, "device/lib/ui/draw.c"), join(REPO, "device/runtime/common/tgc.c"), "-lm", "-lpthread",
  ], { stdio: "inherit" });
});
after(() => rmSync(TMP, { recursive: true, force: true }));

test("what the finder hears, and how fast it beeps", () => {
  const r = spawnSync(join(TMP, "finder_test"), { encoding: "utf8", timeout: 60000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

test("the quick bar opens it and nothing is tuned", () => {
  const root = join(TMP, "root");
  for (const d of [DATA, LOG, join(RUN, "analog"), join(RUN, dirname(CONTRACT.files.popup))]) mkdirSync(join(root, d), { recursive: true });
  const r = spawnSync(join(TMP, "quickbar"), {
    env: { ...process.env, TG_ROOT: root, TG_RUN_ROOT: join(root, RUN), TG_UI_KEYS: "LEFT,LEFT,LEFT,LEFT,RIGHT,OK,TIMEOUT,OK,LEFT,BACK", TG_UI_FONTS: join(REPO, "device/lib/ui/font") },
    encoding: "utf8", timeout: 20000,
  });
  assert.equal(r.status, 0, `quickbar failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
  const log = readdirSync(join(root, LOG)).map((f) => readFileSync(join(root, LOG, f), "utf8")).join("");
  assert.match(log, /finder: open[^]*finder: closed, nothing heard/);
  assert.deepEqual(readdirSync(join(root, DATA)), []);
  assert.deepEqual(readdirSync(join(root, RUN, "analog")), []);
});
