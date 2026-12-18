// SPDX-License-Identifier: GPL-3.0-or-later
import { execFileSync } from "node:child_process";
import { join } from "node:path";
import { tmpDir } from "../../../host/leftovers.ts";
import { linuxC } from "../../../host/testing.ts";

const bin = tmpDir("tg-n3-dcf-");

function run(name: string, ...flags: string[]) {
  const exe = join(bin, name);
  execFileSync("cc", ["-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", ...flags,
    join(import.meta.dirname, name + "_test.c"), "-lm", "-o", exe], { stdio: "inherit" });
  execFileSync(exe, [], { stdio: "inherit" });
}

linuxC.test("N3 DC tracker handles negative offsets and blanking pulses", () => run("n3_dcf"));
linuxC.test("N3 chord fit handles fades, sync and dual input", () => run("n3_chord_dcf"));
for (const mode of [0, 1]) {
  linuxC.test(`N3 FM8 describes every sample in both ring layouts (chord=${mode})`, () => {
    run("n3_fm8_dc", "-DN3_CHORD_DCF=" + mode);
  });
}
