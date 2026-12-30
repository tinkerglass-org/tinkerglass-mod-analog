// The grain filter (setting grain_filter, view/grain.c): grain in level parts goes; strokes, edges, a clean picture and the
// brightness stay; and the goggles' NEON code gives the plain C's bytes.
// Run: pnpm test (or tsx --test mods/analog/test/grain.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { hostC, linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, test } = process.platform === "darwin" ? hostC : linuxC;

const SRC = join(resolve(dirname(fileURLToPath(import.meta.url))), "grain_test.c");
const BIN = tmpDir("tg-grain-");
after(() => rmSync(BIN, { recursive: true, force: true }));

function run(cc: string, flags: string[], runner: string[]): void {
  const bin = join(BIN, cc);
  execFileSync(cc, ["-O3", "-Wall", "-Wextra", "-std=gnu11", "-ffp-contract=off", ...flags, "-o", bin, SRC, "-lm"], { stdio: "inherit" });
  const [cmd, ...args] = [...runner, bin];
  const r = spawnSync(cmd, args, { encoding: "utf8", timeout: 600000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
}

test("grain goes, the picture stays", () => run("cc", [], []));

const haveA64 = ["aarch64-linux-gnu-gcc", "qemu-aarch64"].every((t) => spawnSync("sh", ["-c", `command -v ${t}`]).status === 0);
test("the same with NEON", { skip: haveA64 ? false : "needs aarch64-linux-gnu-gcc and qemu-aarch64" }, () =>
  run("aarch64-linux-gnu-gcc", ["-static"], ["qemu-aarch64"]));
