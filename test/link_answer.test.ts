// The radio's answer for usb_live_view: only DJI's own word is changed, and a spoilt one stops the start.
// Run: pnpm test (or tsx --test mods/analog/test/link_answer.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdirSync, rmSync, writeFileSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";
import { contractOf } from "./host-contract.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-link-answer-");

before(() => {
  // Android's property calls, which load.c makes elsewhere
  mkdirSync(join(BIN, "sys"));
  writeFileSync(join(BIN, "sys/system_properties.h"), [
    "#define PROP_VALUE_MAX 92",
    "static inline int __system_property_get(const char *n, char *v) { (void)n; v[0] = 0; return 0; }",
    "static inline int __system_property_set(const char *n, const char *v) { (void)n; (void)v; return -1; }",
  ].join("\n"));
});
after(() => rmSync(BIN, { recursive: true, force: true }));

for (const platform of ["zv902", "zv300"] as const) {
  test(`usb live view's link answer on ${platform}`, () => {
    const exe = join(BIN, `link_answer_${platform}`);
    execFileSync("cc", [
      "-include", contractOf(BIN, platform), "-O1", "-Wall", "-Wextra", "-Wno-unused-function", "-std=gnu11", "-D_GNU_SOURCE",
      "-I", BIN, "-I", join(DIR, "../../../device/sdk"), "-o", exe, join(DIR, "link_answer_test.c"), "-lpthread",
    ], { stdio: "inherit" });
    const r = spawnSync(exe, { encoding: "utf8", timeout: 60_000 });
    assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
  });
}
