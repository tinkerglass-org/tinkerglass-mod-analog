// SPDX-License-Identifier: AGPL-3.0-or-later
let sim, width, height;
function picture(i, recycled) {
  const start = sim.sim_output(i);
  const size = width * height * 4;
  const buffer = recycled?.byteLength === size ? recycled : new ArrayBuffer(size);
  new Uint8Array(buffer).set(new Uint8Array(sim.memory.buffer, start, size));
  return buffer;
}
self.onmessage = async ({ data }) => {
  try {
    if (data.trial) {
      const response = await fetch('/preview/' + encodeURIComponent(data.trial));
      if (!response.ok) throw Error(await response.text());
      const module = await WebAssembly.instantiate(await response.arrayBuffer(), {env: Math});
      sim = module.instance.exports;
      self.postMessage({ ready: true });
      return;
    }
    const { reset, frame, seed, pal, channel, enabled, revision, position } = data;
    if (data.referenceOnly) {
      const reference = picture(2);
      self.postMessage({ reference, revision, width, height }, [reference]);
      return;
    }
    if (reset) {
      width = 640;
      height = pal ? 288 : 240;
      sim.sim_reset(pal, seed);
    }
    if (frame || data.chart) {
      if (data.chart) sim.draw_target(sim.sim_input(), height, position);
      else new Uint8Array(sim.memory.buffer, sim.sim_input(), frame.byteLength).set(new Uint8Array(frame));
      // On a discontinuity, acquire sync and settle auto detection on this frame.
      for (let n = 0; n < (reset ? 12 : 1); ++n) sim.sim_step(...channel);
    }
    sim.sim_render(enabled);
    const stats = Array.from(new Float32Array(sim.memory.buffer, sim.sim_stats(), 22));
    // Keep both comparison images available for PNG export. The clean signal
    // is always scored but only converted to RGBA when it is visible.
    const pixels = [picture(0, data.recycle[0]), picture(1, data.recycle[1])];
    if (data.showReference) pixels.push(picture(2, data.recycle[2]));
    self.postMessage({ stats, pixels, revision, position, width, height }, pixels);
  } catch (error) {
    self.postMessage({ error: String(error) });
  }
};
