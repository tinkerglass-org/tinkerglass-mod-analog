// The analog entry decision table on the host: decide() over text buffers,
// exactly as the worker reads the files on the goggles.
// Run: pnpm test (or tsx --test mods/analog/test/entry.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync, writeFileSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { linuxC } from "../../../host/testing.ts";
import { genHeader } from "../../../host/cli/src/gen.ts";
import { contractOf, g3Contract } from "./host-contract.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-entry-");

before(() => {
  execFileSync("cc", [
    "-include", g3Contract(BIN),
    "-O1", "-Wall", "-Wextra", "-Wno-unused-parameter", "-std=gnu11",
    "-I", join(DIR, "../../../device/sdk"), "-I", join(DIR, "../gen"),
    "-o", join(BIN, "entry_test"), join(DIR, "entry_test.c"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("each platform starts its own installed viewer with a separate hook argument", () => {
  for (const platform of ["zv300", "zv902"] as const) {
    writeFileSync(join(BIN, "tg_contract.h"), genHeader(platform));
    const bin = join(BIN, "launcher-" + platform);
    execFileSync("cc", [
      "-include", contractOf(BIN, platform), "-I", BIN, "-Wall", "-Werror",
      "-Wl,--wrap=execve", "-o", bin, join(DIR, "viewer_launcher_test.c"),
    ]);
    execFileSync(bin);
  }
});

test("freshness, armed, the entry table, and the tune command", () => {
  const r = spawnSync(join(BIN, "entry_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
