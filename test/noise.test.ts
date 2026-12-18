// Both implementations measure phase steps relative to the mean of each block.
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, test } = linuxC;
const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-noise-");
const SRC = join(DIR, "noise_test.c");
after(() => rmSync(BIN, { recursive: true, force: true }));

test("noise jump count matches the block mean reference", () => {
  const bin = join(BIN, "noise_test");
  execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-std=gnu11", "-o", bin, SRC], { stdio: "inherit" });
  const r = spawnSync(bin, { encoding: "utf8", timeout: 120000 });
  assert.equal(r.status, 0, r.stdout + r.stderr);
});

const haveA64 = ["aarch64-linux-gnu-gcc", "qemu-aarch64"].every((t) => spawnSync("sh", ["-c", `command -v ${t}`]).status === 0);
test("NEON noise jump count matches the block mean reference", { skip: haveA64 ? false : "needs aarch64-linux-gnu-gcc and qemu-aarch64" }, () => {
  const bin = join(BIN, "noise_test_a64");
  execFileSync("aarch64-linux-gnu-gcc", ["-O3", "-Wall", "-Wextra", "-std=gnu11", "-static", "-o", bin, SRC], { stdio: "inherit" });
  const r = spawnSync("qemu-aarch64", [bin], { encoding: "utf8", timeout: 120000 });
  assert.equal(r.status, 0, r.stdout + r.stderr);
});
