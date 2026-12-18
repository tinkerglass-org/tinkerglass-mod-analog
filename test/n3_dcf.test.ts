// SPDX-License-Identifier: GPL-3.0-or-later
import { execFileSync } from "node:child_process";
import { join } from "node:path";
import { tmpDir } from "../../../host/leftovers.ts";
import { linuxC } from "../../../host/testing.ts";

const bin = tmpDir("tg-n3-dcf-");

linuxC.test("N3 DC tracker handles negative offsets and blanking pulses", () => {
  const exe = join(bin, "n3_dcf");
  execFileSync("cc", ["-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
    join(import.meta.dirname, "n3_dcf_test.c"), "-lm", "-o", exe], { stdio: "inherit" });
  execFileSync(exe, [], { stdio: "inherit" });
});
