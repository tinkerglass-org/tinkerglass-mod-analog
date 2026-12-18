// Exercise both blocked sides and wraparound with the same notification helpers as the viewer.
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, test } = linuxC;
const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-queue-notify-");
after(() => rmSync(BIN, { recursive: true, force: true }));

test("single producer and consumer wake on empty/full transitions", () => {
  const bin = join(BIN, "queue_notify_test");
  execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-std=gnu11", "-pthread", "-o", bin, join(DIR, "queue_notify_test.c")], { stdio: "inherit" });
  const r = spawnSync(bin, { encoding: "utf8", timeout: 30000 });
  assert.equal(r.status, 0, r.stdout + r.stderr);
});
