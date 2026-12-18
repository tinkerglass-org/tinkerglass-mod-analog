// SPDX-License-Identifier: AGPL-3.0-or-later
import assert from "node:assert/strict";
import { test } from "node:test";
import { reportReader, videoStatus } from "../web/monitor.ts";

test("analog status shows a picture only when both link and video are present", () => {
  const text = "state=viewing\nlink=1\nvideo=1\nsync=100\nsignal_db=-43\nstandard=NTSC\nchannel=R5\n";
  assert.deepEqual(videoStatus(text), { label: "NTSC", channel: "R5", live: true, signal: -43, sync: 100 });
  assert.equal(videoStatus(text.replace("NTSC", "PAL")).label, "PAL");
  for (const key of ["link", "video"]) {
    const status = videoStatus(text.replace(key + "=1", key + "=0"));
    assert.equal(status.label, "No video");
    assert.equal(status.signal, null);
    assert.equal(status.sync, null);
  }
  assert.equal(videoStatus("state=searching\nlink=0").label, "Searching for video…");
  assert.equal(videoStatus("").live, false);
});

const perf = (t: number) => `state=viewing\nperf=${t},214.7,3.141,0,0,0\n`;

test("show advancing reports and expire stalled, missing or partial status", () => {
  const read = reportReader();
  const expected = { cpu: 214.7, delay: 3.141, issues: [] };
  assert.equal(read(perf(50), 0), null);
  assert.equal(read(perf(50), 3000), null);
  assert.deepEqual(read(perf(60), 6000), expected);
  assert.deepEqual(read(perf(60), 18000), expected);
  assert.equal(read(perf(60), 22000), null);
  assert.equal(read("state=starting", 23000), null);
  assert.equal(read(perf(70), 33000), null);
  assert.deepEqual(read(perf(80), 43000), expected);
  assert.equal(read("perf=90,1.0,3.000,0", 53000), null);
});

test("unavailable metrics and loss indicators apply to their window only", () => {
  const read = reportReader();
  read(perf(10), 0);
  assert.deepEqual(read("perf=20,-1.0,-1.000,1,1,1", 1),
    { cpu: null, delay: null, issues: ["Dropped fields", "Late rows", "Sample loss"] });
  assert.deepEqual(read(perf(30), 10001)?.issues, []);
  assert.equal(read("perf=40,0.0,0.000,0,0,0", 20001)?.cpu, 0);
});
