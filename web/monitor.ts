// analog.status is replaced by the service. A search or a stopped viewer has no video statistics.
const states: Record<string, string> = {
  digital: "Analog off", starting: "Starting analog…", paused: "Video paused",
  searching: "Searching for video…", searched: "Select a channel", failed: "Viewer stopped",
};

export function videoStatus(text: string) {
  const values = Object.fromEntries(text.trim().split(/\s+/).map((s) => s.split("=")));
  const viewing = values.state === "viewing";
  const live = viewing && values.video === "1" && values.link === "1";
  const standard = /^(NTSC|PAL)$/.test(values.standard) ? values.standard : "";
  const channel = viewing ? values.channel ?? "" : "";
  const label = live ? standard || "Video" : viewing ? "No video" : states[values.state] ?? "Analog off";
  const signal = Number(values.signal_db), sync = Number(values.sync);
  return {
    label, live, channel,
    signal: live && values.signal_db && Number.isFinite(signal) ? signal : null,
    sync: live && values.sync && sync >= 0 && sync <= 100 ? sync : null,
  };
}

export type Report = { cpu: number | null; delay: number | null; issues: string[] };

// Wait for an advancing report so an old status file cannot show stale CPU or timing.
export function reportReader() {
  let previous: string | undefined;
  let received: number | undefined;
  return (status: string, now: number): Report | null => {
    const perf = /^perf=(\d+),(-?\d+\.\d),(-?\d+\.\d{3}),([01]),([01]),([01])$/m.exec(status);
    if (previous !== perf?.[1]) {
      received = previous === undefined ? undefined : now;
      previous = perf?.[1];
    }
    if (!perf || received === undefined || now - received > 15_000) return null;
    const [, , cpu, delay, dropped, late, loss] = perf;
    const issues: string[] = [];
    if (+dropped) issues.push("Dropped fields");
    if (+late) issues.push("Late rows");
    if (+loss) issues.push("Sample loss");
    return { cpu: +cpu >= 0 ? +cpu : null, delay: +delay >= 0 ? +delay : null, issues };
  };
}
