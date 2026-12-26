// The service that looks after the radio, on the host with a pretended radio: crashes, hangs, a stop
// at any moment and a killed service all end with the radio back in its stock state.
// Run: pnpm test (or tsx --test mods/analog/test/service.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";
import { contractOf } from "./host-contract.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-analog-service-");

before(() => {
  for (const platform of ["zv902", "zv300"] as const) {
    execFileSync("cc", [
      "-O1", "-Wall", "-Wextra", "-std=gnu11", "-D_GNU_SOURCE", "-I", join(DIR, "../../../device/sdk"),
      "-include", contractOf(BIN, platform),
      "-o", join(BIN, platform), join(DIR, "service_test.c"), "-lpthread",
    ], { stdio: "inherit" });
  }
});
after(() => rmSync(BIN, { recursive: true, force: true }));

for (const platform of ["zv902", "zv300"]) test(`${platform} radio service returns to stock`, () => {
  const r = spawnSync(join(BIN, platform), { encoding: "utf8", timeout: 60_000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

test("stock verification requires a claimed, configured interface without sending hook commands", () => {
  const bin = join(BIN, "stock_probe");
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-std=gnu11", "-D_GNU_SOURCE", "-I", join(DIR, "../../../device/sdk"),
    "-include", contractOf(BIN, "zv300"), "-Wl,--wrap=ioctl",
    "-o", bin, join(DIR, "stock_probe_test.c"), "-lpthread",
  ], { stdio: "inherit" });
  execFileSync(bin);
});

test("recovery observes the ROM, DJI loader and a fresh runtime before reuse", () => {
  const bin = join(BIN, "stock_return");
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-std=gnu11", "-D_GNU_SOURCE", "-I", join(DIR, "../../../device/sdk"),
    "-include", contractOf(BIN, "zv300"), "-ffunction-sections", "-Wl,--gc-sections",
    "-o", bin, join(DIR, "stock_return_test.c"),
  ], { stdio: "inherit" });
  execFileSync(bin, [], { cwd: BIN });
});
