// The reception HUD (view/hud.c): its settings, the antennas in use and their bars, its places, and the overlay frame
// file it publishes for core.display (only on change, a new file when it moves, none when off).
// Run: pnpm test (or tsx --test mods/analog/test/hud.test.ts)
import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";
import { contractOf } from "./host-contract.ts";

const { after, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-analog-hud-");

after(() => rmSync(BIN, { recursive: true, force: true }));

for (const platform of ["zv300", "zv902"] as const) {
  test(`hud (${platform}): settings, mapping, signal recovery and change-only publishing`, () => {
    const exe = join(BIN, "hud_test-" + platform);
    execFileSync("cc", [
      "-O1", "-Wall", "-Wextra", "-std=gnu11", "-D_GNU_SOURCE", "-I", join(DIR, "../../../device/sdk"),
      "-include", contractOf(BIN, platform), "-o", exe, join(DIR, "hud_test.c"), "-lpthread", "-lm",
    ], { stdio: "inherit" });
    execFileSync(exe, [], { stdio: "inherit" });
  });
}
