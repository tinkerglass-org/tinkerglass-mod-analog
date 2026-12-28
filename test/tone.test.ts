// The picture's brightness, contrast and colour: the file, the levels and the filters (tone.h, view/picture.c), and the quick
// bar's way to them and back with the toolkit's host build: keys from $TG_UI_KEYS, what they change saved for the camera.
// Run: pnpm test (or tsx --test mods/analog/test/tone.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdirSync, readdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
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
const TMP = tmpDir("tg-tone-");

before(() => {
  execFileSync("cc", [
    "-O2", "-Wall", "-Wextra", "-Wno-unused-function", "-std=gnu11", "-I", join(REPO, "device/lib/ui"), "-I", join(REPO, "device/sdk"),
    "-o", join(TMP, "tone_test"), join(DIR, "tone_test.c"), "-lm",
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

test("the file, every setting at every level, and the filters before it", () => {
  const r = spawnSync(join(TMP, "tone_test"), { encoding: "utf8", timeout: 60000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

test("the quick bar draws in the theme's colours", () => {
  const root = join(TMP, "themed");
  const palette = join(root, RUN, CONTRACT.files.ui_palette);
  for (const d of [DATA, LOG, join(RUN, "analog"), join(RUN, dirname(CONTRACT.files.popup)), dirname(join(RUN, CONTRACT.files.ui_palette))])
    mkdirSync(join(root, d), { recursive: true });
  // tg_palette_file: magic, version, 16 colours; the accent (role 4, the focus frame) is pure magenta
  const file = Buffer.alloc(8 + 16 * 4);
  file.writeUInt32LE(0x5447504c, 0);
  file.writeUInt32LE(1, 4);
  for (let i = 0; i < 16; i++) file.writeUInt32LE(i === 4 ? 0xffff00ff : 0xff202020, 8 + i * 4);
  writeFileSync(palette, file);
  const dump = join(root, "frame-%02d.ppm");
  const r = spawnSync(join(TMP, "quickbar"), {
    env: { ...process.env, TG_ROOT: root, TG_RUN_ROOT: join(root, RUN), TG_UI_KEYS: "BACK", TG_UI_DUMP: dump, TG_UI_FONTS: join(REPO, "device/lib/ui/font") },
    encoding: "utf8", timeout: 20000,
  });
  assert.equal(r.status, 0, `quickbar failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
  const frame = readdirSync(root).filter((f) => f.endsWith(".ppm")).sort().at(-1)!;   /* the first is the empty popup */
  assert.ok(readFileSync(join(root, frame)).includes(Buffer.from([255, 0, 255, 255, 0, 255])), "no accent in the frame");
});

test("the quick bar's pointer: tiles, their arrows and the adjuster's halves", () => {
  const root = join(TMP, "pointer");
  for (const d of [DATA, LOG, join(RUN, "analog"), join(RUN, dirname(CONTRACT.files.popup))]) mkdirSync(join(root, d), { recursive: true });
  const run = (keys: string) => {
    const r = spawnSync(join(TMP, "quickbar"), {
      env: { ...process.env, TG_ROOT: root, TG_RUN_ROOT: join(root, RUN), TG_UI_KEYS: keys, TG_UI_FONTS: join(REPO, "device/lib/ui/font") },
      encoding: "utf8", timeout: 20000,
    });
    assert.equal(r.status, 0, `quickbar failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
  };
  // Picture, then brightness' upper half twice and contrast's lower half; beside the bar saves and closes
  run("CLICK@607:960,CLICK@726:880,CLICK@726:880,CLICK@960:950,CLICK@5:5");
  assert.equal(readFileSync(join(root, DATA, "picture.conf"), "utf8"), "camera=1\n1=2 -1 0\n2=0 0 0\n3=0 0 0\n4=0 0 0\n");
  // the channel tile's upper arrow, then Frequency tunes what it shows
  run("CLICK@1134:920,CLICK@1313:960");
  assert.equal(readFileSync(join(root, DATA, "analog.cmd"), "utf8"), "set-mode analog band R ch 2 freq 5695\n");
});

test("the quick bar opens the adjuster, and each camera keeps its own values", () => {
  const root = join(TMP, "root");
  for (const d of [DATA, LOG, join(RUN, "analog"), join(RUN, dirname(CONTRACT.files.popup))]) mkdirSync(join(root, d), { recursive: true });
  const run = (keys: string) => {
    const r = spawnSync(join(TMP, "quickbar"), {
      env: { ...process.env, TG_ROOT: root, TG_RUN_ROOT: join(root, RUN), TG_UI_KEYS: keys, TG_UI_FONTS: join(REPO, "device/lib/ui/font") },
      encoding: "utf8", timeout: 20000,
    });
    assert.equal(r.status, 0, `quickbar failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
    assert.deepEqual(readdirSync(join(root, DATA)), ["picture.conf"]);          /* nothing tuned */
    return readFileSync(join(root, DATA, "picture.conf"), "utf8");
  };
  // the page opens on brightness; Left of it is the camera
  assert.equal(run("LEFT,OK,UP,UP,RIGHT,DOWN,BACK"), "camera=1\n1=2 -1 0\n2=0 0 0\n3=0 0 0\n4=0 0 0\n");
  assert.equal(run("LEFT,OK,LEFT,UP,RIGHT,RIGHT,RIGHT,UP,BACK"), "camera=2\n1=2 -1 0\n2=0 0 1\n3=0 0 0\n4=0 0 0\n");
  assert.equal(run("LEFT,OK,LEFT,DOWN,RIGHT,RIGHT,RIGHT,RIGHT,OK,BACK"), "camera=1\n1=0 0 0\n2=0 0 1\n3=0 0 0\n4=0 0 0\n");
});
