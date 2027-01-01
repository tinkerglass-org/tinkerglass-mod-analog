// SPDX-License-Identifier: AGPL-3.0-or-later
import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import { rmSync } from "node:fs";
import { join } from "node:path";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const bin = tmpDir("tg-flight-");
linuxC.after(() => rmSync(bin, { recursive: true, force: true }));

linuxC.test("flight_report counts restarts per interval and announces each observed change once", () => {
  const exe = join(bin, "flight_test");
  execFileSync("cc", [
    "-O2", "-Wall", "-Wextra", "-std=gnu11", "-Wno-unused-function", "-D_GNU_SOURCE", "-DCVBS_OUT_YUV",
    "-I", join(import.meta.dirname, "../../../device/sdk"),
    "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections",
    "-o", exe, join(import.meta.dirname, "flight_test.c"), "-pthread", "-lm",
  ], { stdio: "inherit" });
  const lines = execFileSync(exe, { encoding: "utf8" }).trim().split("\n");
  assert.deepEqual(lines.map((line) => [parseInt(line, 10), line.match(/starting it again|given up|restarts \d+/)?.[0]]), [
    [3, "starting it again"], [5, "starting it again"], [10, "restarts 2"],
    [20, "restarts 0"],
    [30, "starting it again"], [30, "restarts 1"],
    [32, "starting it again"], [40, "restarts 2"],
    [42, "given up"], [50, "restarts 0"],
  ]);
});
