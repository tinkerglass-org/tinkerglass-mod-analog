// SPDX-License-Identifier: AGPL-3.0-or-later
import {setupBenchmark} from './benchmark.js';

async function boot() {
  const config = await (await fetch('/config')).json();
  const $ = (id) => document.getElementById(id);
  const icons = {
    clock: '<circle cx="12" cy="12" r="9"/><path d="M12 6v6l4 2"/>',
    help: '<circle cx="12" cy="12" r="9"/><path d="M9.4 9a2.7 2.7 0 1 1 4.7 1.9c-1.1 1-2.1 1.3-2.1 2.6M12 17v-.1"/>',
    download: '<path d="M12 3v12m-5-5 5 5 5-5M4 15v4a1 1 0 0 0 1 1h14a1 1 0 0 0 1-1v-4"/>',
    upload: '<path d="M12 16V3m-5 5 5-5 5 5M4 15v4a1 1 0 0 0 1 1h14a1 1 0 0 0 1-1v-4"/>',
    chevron: '<path d="m6 9 6 6 6-6"/>',
    film: '<rect x="3" y="4" width="18" height="16" rx="2"/><path d="m10 9 5 3-5 3z"/>',
    side: '<rect x="2" y="4" width="8" height="16" rx="1"/><rect x="14" y="4" width="8" height="16" rx="1"/>',
    wipe: '<path d="M12 2v20M8 5H3v14h5M16 5h5v14h-5"/>',
    image:
      '<rect x="3" y="4" width="18" height="16" rx="2"/><circle cx="9" cy="10" r="2"/><path d="m5 20 10-9 6 5"/>',
    expand: '<path d="M8 4H4v4m12-4h4v4M4 16v4h4m12-4v4h-4"/>',
    arrows: '<path d="m8 8-4 4 4 4m8-8 4 4-4 4"/>',
    pause: '<path d="M6 4h4v16H6zm8 0h4v16h-4z"/>',
    play: '<path d="M7 4v16l13-8z"/>',
    restart: '<path d="M6 5v14m13-1L9 12l10-6z"/>',
    step: '<path d="M18 5v14M5 18l10-6L5 6z"/>',
    loop: '<path d="M3 12V9a3 3 0 0 1 3-3h14l-3-3m0 6 3-3M21 12v3a3 3 0 0 1-3 3H4l3 3m0-6-3 3"/>',
    camera:
      '<path d="M4 7h3l2-3h6l2 3h3a2 2 0 0 1 2 2v9a2 2 0 0 1-2 2H4a2 2 0 0 1-2-2V9a2 2 0 0 1 2-2z"/><circle cx="12" cy="13" r="4"/>',
    signal: '<path d="M4 19v-2m5 2v-6m5 6V9m5 10V4" style="stroke-width:2.6"/>',
    reset: '<path d="M3 5v6h6M3.3 11a9 9 0 1 1 1.8 6"/>',
    wave: '<path d="M2 12h5l3-9 4 18 3-9h5"/>',
    chart: '<path d="M3 3v17h18M6 14l4-5 4 3 6-7"/>',
    info: '<circle cx="12" cy="12" r="9"/><path d="M12 11v5m0-9v.2"/>',
    tune: '<path d="M3 7h3m5 0h10M3 17h10m5 0h3"/><circle cx="8.5" cy="7" r="2.5"/><circle cx="15.5" cy="17" r="2.5"/>',
    close: '<path d="M5 5l14 14M5 19 19 5"/>',
  };
  function drawIcon(el, key) {
    el.innerHTML = `<svg aria-hidden="true" viewBox="0 0 24 24">${icons[key]}</svg>`;
  }
  document.querySelectorAll('[data-icon]').forEach((i) => drawIcon(i, i.dataset.icon));
  const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
  const pct = (n) => Math.round(100 * n) + '%';
  const experiments = config.catalog;
  const metrics = {
    luma: ['Luma error', 0, 2, 'Mean brightness error against the clean decode.'],
    chroma: ['Chroma error', 17, 2, 'Mean color error against the clean decode.'],
    large: ['Large errors', 2, 0, 'Pixels differing from clean brightness by more than 64 codes.'],
  };
  const validField = (s,h) => [0,1].every(i =>
    s[6+i] && s[8+i] && s[10+i] === 1 && s[12+i] === h && s[14+i] >= 0 && s[14+i] <= 1);
  let worker, experiment, column, decimals, current;
  const mode = 'preview';
  let recycle = [], clockStart = null;
  const canvas = document.createElement('canvas');
  canvas.width = 640;
  const ctx = canvas.getContext('2d', { willReadFrequently: true, alpha: false });
  const contexts = ['screenA', 'screenB', 'screenC'].map((name) =>
    $(name).getContext('2d', { alpha: false })
  );
  let eventStart = -1,
    eventEnd = -1;
  const presets = config.presets;
  let presetName = 'weak';
  for (const name of Object.keys(presets)) {
    const b = document.createElement('button');
    b.dataset.value = name;
    b.textContent = name[0].toUpperCase() + name.slice(1);
    $('presets').append(b);
  }
  const controls = ['cnr', 'echo', 'interference', 'fade'];
  let source,
    loading = true,
    ready = false,
    busy = false,
    revision = 0,
    playing = true,
    loop = true;
  let position = 0,
    rendered = -1,
    pal = false,
    enabled = true,
    seed = 1337;
  let revisionMedia = 0,
    duration = 10,
    history = [],
    last,
    playbackTimer,
    toastTimer,
    renderTimes = [];
  const fps = () => (pal ? 50 : 60000 / 1001);
  const count = () => Math.max(1, Math.round(duration * fps()));
  const stamp = (seconds) =>
    new Date(Math.round(seconds * 1000)).toISOString().slice(seconds >= 3600 ? 11 : 14, 22);
  const baseSettings = () => [...controls.map((id, i) => Number($(id).value) / (i ? 100 : 1)), 1];
  const settings = () => ({
    version: 2,
    mode,
    lab: experiment.name,
    amount: +$('amount').value,
    standard: pal ? 'pal' : 'ntsc',
    seed,
    burst: 100,
    preset: presetName,
    enabled,
    strength: +$('strength').value,
    channel: controls.map((id) => +$(id).value),
  });
  function notify(message) {
    $('notice').textContent = message;
    $('notice').hidden = false;
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => ($('notice').hidden = true), 5000);
  }
  function fail(message) {
    stopClock();
    playing = false;
    $('loading').hidden = false;
    $('loading').textContent = message;
    $('runStatus').textContent = 'Stopped';
    $('light').className = '';
  }
  function marking(id, value) {
    $(id)
      .querySelectorAll('button')
      .forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.value === value)));
  }
  function fill(input) {
    input.style.setProperty('--pct', pct((+input.value - input.min) / (input.max - input.min || 1)));
  }
  function addControl(id, title, min, max, value, slot = 'sliders') {
    const label = document.createElement('label');
    label.className = 'control';
    label.innerHTML = `<span></span><output id="${id}Val" for="${id}"></output><input type="range" id="${id}" min="${min}" max="${max}" value="${value}">`;
    label.firstChild.textContent = title;
    label.querySelector('input').setAttribute('aria-label', title);
    if (slot === 'sliders') label.append(label.querySelector('output'));
    $(slot).append(label);
    setControl(id, value);
    $(id).oninput = () => {
      setControl(id, +$(id).value);
      if (id === 'strength') return changeSignal();
      updatePreset();
      changeSignal();
    };
  }
  function setControl(id, n) {
    $(id).value = n;
    $(id + 'Val').value =
      id === 'amount' ? String(n) : id === 'cnr' ? (n === 60 ? 'No noise' : n + ' dB') : n + '%';
    fill($(id));
  }
  addControl('cnr', 'Carrier / noise', -30, 60, 10);
  addControl('echo', 'Multipath', 0, 100, 12);
  addControl('interference', 'Interference', 0, 100, 20);
  addControl('fade', 'Fade depth', 0, 100, 12);
  addControl('amount', 'Impulses per field', 0, 2000, 0, 'amountSlot');
  const saved = new Map();
  function selectExperiment(key) {
    if (current === key) return;
    if (current) saved.set(current, settings());
    current = key;
    experiment = experiments[key];
    const [metric, index, digits, scoring] = metrics[experiment.preview_metric || 'luma'];
    column = index;
    decimals = digits;
    const slider = experiment.controls?.[0];
    document.title = 'Analog Lab · ' + experiment.name;
    $('experiment').setAttribute('aria-label', 'Experiment · ' + experiment.name);
    for (const item of $('experiments').children) {
      item.classList.toggle('current', item.dataset.key === key);
      item.setAttribute('aria-pressed', String(item.dataset.key === key));
    }
    for (const [id, text] of Object.entries({
      name: experiment.name, method: experiment.name, metric,
      how: experiment.name, explain: experiment.description, score: scoring,
      summaryHint: 'Lower is better. Scores exclude unstable or incomplete fields. For final display measurements run a native benchmark.',
      label1: 'Y samples changed', label2: 'Line sync · A / B',
    })) $(id).textContent = text;
    $('strengthSlot').replaceChildren();
    const previous = saved.get(key);
    addControl('strength', slider?.label || 'Strength', 0, 100,
               previous?.strength ?? slider?.default ?? 100, 'strengthSlot');
    enabled = previous?.enabled ?? true;
    $('enabled').hidden = key === 'upstream';
    $('baselineNote').hidden = key !== 'upstream';
    $('strengthSlot').hidden = !slider;
    $('action').hidden = experiment.stage !== 'packet';
    $('action').onclick = runEvent;
    updateEnabled();
    bench.selectTrial(key);
    startDecoder();
  }
  function startDecoder() {
    // A new module owns its own decoder state. Ignore any work from the old one.
    worker?.terminate();
    recycle = [];
    ready = busy = false;
    worker = new Worker('/worker.js');
    worker.onerror = (e) => fail(e.message || 'The decoder worker stopped.');
    worker.onmessage = receive;
    worker.postMessage({trial: current});
    $('loading').textContent = 'Preparing signal…';
    $('loading').hidden = false;
    $('syncWarning').hidden = true;
    last = null;
    for (const id of ['value1','value2','delta','aError','bError']) $(id).textContent = '—';
    $('delta').className = '';
    initTimeline();
    plot();
  }
  function updatePreset() {
    const [cnr, echo, interference, fade, hits] = presets[presetName];
    const expected = [cnr, echo * 100, interference * 100, fade * 100, hits];
    const same = [...controls, 'amount'].every((key, i) => Math.abs(+$(key).value - expected[i]) < 1e-5);
    marking('presets', same ? presetName : '');
  }
  function preset(name) {
    presetName = name;
    const values = presets[name];
    controls.forEach((id,i) => setControl(id,Math.round(values[i] * (i ? 100 : 1))));
    setControl('amount', values[4]);
    $('setup').elements.ppm.value = values[5];
    updatePreset();
    changeSignal();
  }
  function updateEnabled() {
    $('enabled').setAttribute('aria-checked', String(enabled));
    $('strength').disabled = !enabled;
    const label = current === 'upstream' ? 'Upstream copy' : experiment.name;
    $('candidateName').textContent = enabled ? label : 'Bypassed';
    document.querySelector('.readings div+div span').lastChild.nodeValue = enabled
      ? label
      : 'Bypassed';
  }
  function updateClock() {
    $('seek').max = count() - 1;
    $('seek').value = position;
    fill($('seek'));
    $('duration').textContent = stamp(duration);
    $('position').textContent = stamp(position / fps());
    $('fieldSize').textContent = pal ? '640 × 288' : '640 × 240';
  }
  function playbackUI() {
    drawIcon($('play').firstElementChild, playing ? 'pause' : 'play');
    $('play').setAttribute('aria-label', playing ? 'Pause' : 'Play');
    $('light').className = playing ? 'live' : '';
    $('runStatus').textContent = playing ? 'Running' : 'Paused';
    if (!playing) $('perf').textContent = `Field ${position + 1}`;
  }
  function runEvent() {
    if (!source || loading) return;
    const length = +$('setup').elements.duration.value || 12;
    if (position + length + 2 >= count()) position = 0;
    if (position + length + 2 >= count()) return notify('Choose a longer clip or shorter dropout.');
    playing = true;
    initTimeline();
    eventStart = position + 1;
    eventEnd = eventStart + length;
  }
  function stopClock() {
    clockStart = null;
    if (source?.duration) source.el.pause();
  }
  function initTimeline() {
    stopClock();
    eventStart = eventEnd = -1;
    clearTimeout(signalTimer);
    history = [];
    renderTimes = [];
    rendered = -1;
    $('export').disabled = $('snap').disabled = $('summary').disabled = true;
    position = clamp(position, 0, count() - 1);
    updateClock();
    playbackUI();
    schedule('reset');
  }
  function schedule(kind) {
    if (kind === 'reset' || kind === 'step') {
      revision++;
      pending = kind;
    } else if (kind === 'filter' && pending !== 'reset' && pending !== 'step') pending = kind;
    clearTimeout(playbackTimer);
    if (!busy && !loading && ready) playbackTimer = setTimeout(pump, 0);
  }
  let pending = 'reset',
    signalTimer;
  function changeSignal() {
    clearTimeout(signalTimer);
    if (playing && eventStart < 0) return;
    signalTimer = setTimeout(initTimeline, 65);
  }
  function refreshFilter() {
    if (!playing) schedule('filter');
  }
  function play(value) {
    stopClock();
    playing = value;
    renderTimes = [];
    clearTimeout(playbackTimer);
    playbackUI();
    if (playing && position >= count() - 1) {
      position = 0;
      initTimeline();
      return;
    }
    if (!playing && rendered >= 0 && !pending) {
      const job = busy ? activeJob : last,
        ui = settings();
      if (job.amount !== ui.amount || job.channel.some((n, i) => n !== ui.channel[i])) return initTimeline();
      if (job.strength !== ui.strength) return initTimeline();
      if (job.enabled !== enabled) return refreshFilter();
    }
    if (pending || playing) schedule();
  }
  function seek(value) {
    position = clamp(value, 0, count() - 1);
    initTimeline();
  }
  function drawBars() {
    const h = canvas.height;
    const bars = ['#bfbfbf', '#bfbf00', '#00bfbf', '#00bf00', '#bf00bf', '#bf0000', '#0000bf', '#111'];
    for (let i = 0; i < 8; i++) {
      ctx.fillStyle = bars[i];
      ctx.fillRect(i * 80, 0, 80, h);
      const v = i * 36;
      ctx.fillStyle = `rgb(${v},${v},${v})`;
      ctx.fillRect(i * 80, Math.floor(h * 0.68), 80, h);
    }
  }
  function bars() {
    canvas.height = pal ? 288 : 240;
    drawBars();
    return ctx.getImageData(0,0,640,canvas.height).data.buffer;
  }
  function mediaEvent(el, type, initiate) {
    return new Promise((resolve, reject) => {
      const timeout = setTimeout(() => finish(false), 8000);
      const success = () => finish(true),
        error = () => finish(false);
      function finish(ok) {
        clearTimeout(timeout);
        el.removeEventListener(type, success);
        el.removeEventListener('error', error);
        if (ok) resolve();
        else reject(new Error('Cannot decode this file. Try an H.264 MP4, PNG or JPEG.'));
      }
      el.addEventListener(type, success);
      el.addEventListener('error', error);
      try {
        initiate();
      } catch {
        finish(false);
      }
    });
  }
  async function setSource(id, file) {
    stopClock();
    const token = ++revisionMedia;
    loading = true;
    revision++;
    const next = {
      id,
      name: { demo: 'Acadia coast', bars: 'Color bars', test: 'Moving test chart' }[id] || file?.name,
    };
    try {
      if (id === 'demo' || id === 'file') {
        const data = file || await (await fetch('/acadia.mp4')).blob();
        next.file = file;
        next.url = URL.createObjectURL(data);
        if (data.type.startsWith('image/')) {
          next.el = new Image();
          await mediaEvent(next.el, 'load', () => {
            next.el.src = next.url;
          });
        } else {
          const v = (next.el = document.createElement('video'));
          v.preload = 'auto';
          v.muted = true;
          v.playsInline = true;
          await mediaEvent(v, 'loadeddata', () => {
            v.src = next.url;
          });
          if (!Number.isFinite(v.duration) || v.duration <= 0)
            throw new Error('The video needs a finite duration.');
          next.duration = v.duration;
        }
      }
      if (token !== revisionMedia) {
        if (next.url) URL.revokeObjectURL(next.url);
        return;
      }
      if (source?.url) URL.revokeObjectURL(source.url);
      source = next;
      $('scope').classList.toggle('wide', id === 'demo');
      $('framing').hidden = id !== 'demo';
      $('framing').setAttribute('aria-pressed', 'false');
      duration = next.duration || 10;
      position = 0;
      $('sourceName').textContent = next.name;
      $('source').title = next.name;
      document
        .querySelectorAll('[data-source]')
        .forEach((b) => b.classList.toggle('current', b.dataset.source === id));
    } catch (error) {
      if (next.url) URL.revokeObjectURL(next.url);
      if (token !== revisionMedia) return;
      notify(error.message);
      if (!source) return setSource('test');
    }
    loading = false;
    bench.sourceChanged();
    initTimeline();
  }
  async function readFrame(index, realtime) {
    const time = index / fps(),
      h = pal ? 288 : 240;
    if (canvas.height !== h) canvas.height = h;
    const el = source.el;
    if (!el) drawBars();
    else {
      if (source.duration) {
        const target =
          source.id === 'demo'
            ? Math.min(duration - 0.001, (Math.floor(time * 24) + 0.5) / 24)
            : Math.min(time, duration - 0.0001);
        // Let the platform decode the video sequentially during Preview.
        // Fall back to seeks when inline autoplay is blocked or falls behind.
        const drift = Math.abs(el.currentTime - target);
        if (drift > (realtime && !el.paused && el.readyState >= 2 ? 0.09 : 0.00001))
          await mediaEvent(el, 'seeked', () => {
            el.currentTime = target;
          });
      }
      const w = el.videoWidth || el.naturalWidth,
        height = el.videoHeight || el.naturalHeight;
      const scale = Math.max(640 / w, 480 / height),
        dw = w * scale,
        dh = (height * scale * h) / 480;
      ctx.fillStyle = '#000';
      ctx.fillRect(0, 0, 640, h);
      ctx.drawImage(el, (640 - dw) / 2, (h - dh) / 2, dw, dh);
    }
    return ctx.getImageData(0, 0, 640, h).data.buffer;
  }

  // A phone often shows only the player. Don't force layout or redraw a
  // chart far below the viewport on every decoder update.
  const graph = $('graph');
  let graphBox, graphVisible = true;
  function plot() {
    if (!graphVisible || !graphBox) return;
    const {width: w, height: h} = graphBox;
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    if (w <= 0 || h <= 0) return;
    if (graph.width !== Math.round(w * dpr) || graph.height !== Math.round(h * dpr)) {
      graph.width = Math.round(w * dpr);
      graph.height = Math.round(h * dpr);
    }
    const g = graph.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    g.lineWidth = 1;
    g.strokeStyle = '#30373c';
    for (let n = 0; n <= 4; n++) {
      const y = Math.floor(3 + ((h - 6) * n) / 4) + 0.5;
      g.beginPath();
      g.moveTo(0, y);
      g.lineTo(w, y);
      g.stroke();
    }
    const data = history.slice(-120);
    if (!data.length) return;
    const max = Math.max(
      1,
      Math.ceil(Math.max(...data.map((r) => Math.max(r.stats[column], r.stats[column + 1]))) * 1.1)
    );
    for (const [idx, color] of ['#71b9ff', '#b2f672'].entries()) {
      g.beginPath();
      let x, y;
      data.forEach((row, i) => {
        x = 3 + ((w - 6) * i) / 119;
        y = h - 3 - ((h - 6) * row.stats[column + idx]) / max;
        g.lineTo(x, y);
      });
      g.strokeStyle = color;
      g.lineWidth = 1.6;
      g.lineJoin = 'round';
      g.stroke();
      const grad = g.createLinearGradient(0, 0, 0, h);
      grad.addColorStop(0, color + '2e');
      grad.addColorStop(1, color + '00');
      g.lineTo(x, h);
      g.lineTo(3, h);
      g.closePath();
      g.fillStyle = grad;
      g.fill();
      g.beginPath();
      g.arc(x, y, 2.6, 0, Math.PI * 2);
      g.fillStyle = color;
      g.fill();
    }
  }
  function readings(stats) {
    const a = stats[column],
      b = stats[column + 1];
    $('aError').textContent = a.toFixed(decimals);
    $('bError').textContent = b.toFixed(decimals);
    const valid = validField(stats, pal ? 288 : 240);
    const drop = last.offset < 0;
    const label = drop
      ? 'Dropout · −18 dB'
      : last.offset > 0 && last.offset <= 12
        ? 'Signal returned · field ' + last.offset
        : !valid
          ? 'Unstable sync · score excluded'
          : '';
    $('syncWarning').hidden = !label;
    $('syncWarning').className = last.offset > 0 ? 'returned' : '';
    $('syncWarning').textContent = label;
    const delta = a ? (b - a) / a : 0;
    $('delta').textContent = valid && a ? (delta > 0 ? '+' : '') + pct(delta) : '—';
    $('delta').className = !valid ? '' : b < a ? 'good' : b > a ? 'bad' : '';
    $('value1').textContent = stats[16] + ' px';
    $('value2').textContent = pct(stats[4]) + ' / ' + pct(stats[5]);
    plot();
  }
  let activeJob;
  async function pump() {
    if (busy || loading || !ready || (!pending && (!playing || document.hidden))) return;
    const owner = worker;
    let op = pending;
    const realtime = !op && playing && eventStart < 0 && !!source.duration;
    pending = null;
    if (!op) {
      if (position >= count() - 1) {
        if (!loop) return play(false);
        return seek(0);
      }
      if (realtime) {
        if (clockStart === null) {
          clockStart = performance.now() - position * 1000 / fps();
          source.el.play().catch(() => {});
        }
        const due = Math.round((performance.now() - clockStart) * fps() / 1000);
        position = Math.min(count() - 1, Math.max(position + 1, due));
      } else position++;
      op = 'step';
    }
    busy = true;
    const rev = revision,
      index = position,
      start = performance.now();
    try {
      const chart = source.id === 'test' && op !== 'filter';
      const frame = chart || (op === 'filter' && rendered >= 0) ? null : await readFrame(index, realtime);
      if (worker !== owner) return;
      if (rev !== revision) {
        busy = false;
        schedule();
        return;
      }
      const offset =
        index < eventStart || eventStart < 0 ? 0 : index < eventEnd ? index - eventEnd : index - eventEnd + 1;
      activeJob = { start, index, time: index / fps(), ...settings(), filtered: !frame && !chart, offset };
      const channel = baseSettings();
      if (offset < 0) channel[0] = -18;
      channel.push(activeJob.amount, activeJob.strength / 100);
      const buffers = recycle;
      recycle = [];
      worker.postMessage(
        {
          frame,
          recycle: buffers,
          showReference: $('stage').className === 'reference',
          chart,
          reset: op === 'reset',
          pal,
          seed,
          channel,
          enabled,
          revision: rev,
          position: index,
        },
        frame ? [frame, ...buffers] : buffers
      );
    } catch (error) {
      if (worker !== owner) return;
      busy = false;
      if (rev !== revision) schedule();
      else fail(error.message);
    }
  }
  function paint(c, pixels, width, height) {
    if (c.canvas.height !== height || c.canvas.width !== width) {
      c.canvas.width = width;
      c.canvas.height = height;
    }
    c.putImageData(new ImageData(new Uint8ClampedArray(pixels), width, height), 0, 0);
  }
  function receive({data, target}) {
    if (target !== worker) return;
    if (data.reference) {
      if (data.revision === revision) paint(contexts[2], data.reference, data.width, data.height);
      return;
    }
    if (data.ready) {
      ready = true;
      schedule();
      return;
    }
    busy = false;
    if (data.error) return fail(data.error);
    if (data.revision !== revision) {
      schedule();
      return;
    }
    const { stats, pixels } = data;
    pixels.forEach((buffer, i) => paint(contexts[i], buffer, data.width, data.height));
    recycle = pixels;
    $('loading').hidden = true;
    $('export').disabled = $('snap').disabled = $('summary').disabled = false;
    rendered = data.position;
    if (
      last &&
      (last.amount !== activeJob.amount ||
        last.strength !== activeJob.strength ||
        activeJob.channel.some((n, i) => n !== last.channel[i]))
    )
      history = [];
    last = { ...activeJob, stats };
    if (last.filtered && history.length) history.pop();
    history.push(last);
    if (history.length > 6000) history.shift();
    updateClock();
    readings(stats);
    if (last.offset === 2 && !last.filtered && !pending) play(false);
    if (playing) {
      const now = performance.now();
      renderTimes.push(now);
      if (renderTimes.length > 30) renderTimes.shift();
      const hz = ((renderTimes.length - 1) * 1000) / (now - renderTimes[0]);
      $('perf').textContent = renderTimes.length < 2 ? '' : hz.toFixed(1) + ' fields/s';
    } else playbackUI();
    if (pending) schedule();
    else if (playing) {
      const remaining = 1000 / fps() - (performance.now() - last.start);
      if (remaining <= 0) pump();
      else playbackTimer = setTimeout(pump, remaining);
    }
  }

  function download(blob, extension, name) {
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = name || `analog-lab-${last.standard}-${last.index + 1}.${extension}`;
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 30000);
  }
  function snapshot() {
    if (!last) return;
    const pic = document.createElement('canvas');
    pic.width = 2880;
    pic.height = 1252;
    const g = pic.getContext('2d');
    g.scale(2, 2);
    g.fillStyle = '#101416';
    g.fillRect(0, 0, 1440, 626);
    g.font = '600 18px sans-serif';
    g.fillStyle = '#71b9ff';
    g.fillText('A   Upstream · Preview', 16, 27);
    g.fillStyle = '#b2f672';
    g.fillText('B   ' + (last.enabled ? experiment.name : 'Bypassed'), 736, 27);
    for (let i = 0; i < 2; i++) g.drawImage(contexts[i].canvas, i * 720, 42, 720, 540);
    g.fillStyle = '#dee6ea';
    g.font = '15px monospace';
    const cnr = last.offset < 0 ? -18 : last.channel[0];
    g.fillText(
      `${last.standard.toUpperCase()}  Field ${last.index + 1}  CNR ${cnr === 60 ? '∞' : cnr} dB  ${last.amount} impulses, ${last.strength}% strength  Seed ${last.seed}  ${$('metric').textContent} ${last.stats[column].toFixed(decimals)} / ${last.stats[column + 1].toFixed(decimals)}`,
      16,
      610
    );
    pic.toBlob((blob) => download(blob, 'png'));
  }
  function exportStats(rows = history) {
    const lines = [
      'field,seconds,standard,seed,cnr_db,echo_pct,interference_pct,fade_pct,burst_pct,enabled,strength_pct,stimulus,return_index,y_mae_a,y_mae_b,over64_a,over64_b,sync_a,sync_b,vertical_a,vertical_b,horizontal_a,horizontal_b,fields_a,fields_b,height_a,height_b,phase_lines_a,phase_lines_b,changed_y,chroma_mae_a,chroma_mae_b,changed_chroma,large_errors_removed,large_errors_added,mode',
    ];
    for (const r of rows) {
      const cnr = r.offset < 0 ? -18 : r.channel[0] === 60 ? 'inf' : r.channel[0];
      lines.push(
        [
          r.index + 1,
          r.time,
          r.standard,
          r.seed,
          cnr,
          ...r.channel.slice(1),
          r.burst,
          +r.enabled,
          r.strength,
          r.amount,
          r.offset,
          ...r.stats,
          r.mode,
        ].join(',')
      );
    }
    const end = rows.at(-1);
    download(
      new Blob([lines.join('\r\n') + '\r\n'], { type: 'text/csv' }),
      'csv',
      `analog-lab-${end.standard}-${end.index + 1}.csv`
    );
  }
  function showSummary() {
    const rows = history.slice();
    play(false);
    const valid = rows.filter((r) => validField(r.stats, r.standard === 'pal' ? 288 : 240));
    const mean = (i) => valid.reduce((total, r) => total + r.stats[i], 0) / valid.length;
    const a = mean(column),
      b = mean(column + 1);
    $('sample').textContent =
      `${source.name} · ${last.standard.toUpperCase()} · Preview · unscaled fields · ${rows.length} ${rows.length === 1 ? 'sample' : 'samples'}`;
    $('lockedCount').textContent = valid.length + ' / ' + rows.length;
    $('avgA').textContent = valid.length ? a.toFixed(2) : '—';
    $('avgB').textContent = valid.length ? b.toFixed(2) : '—';
    $('improvement').textContent = a ? (((b - a) * 100) / a).toFixed(1) + '%' : '—';
    $('changedY').textContent = rows.reduce((total, r) => total + r.stats[16], 0);
    $('downloadResults').onclick = () => exportStats(rows);
    $('results').showModal();
  }
  function setStandard(value) {
    const t = position / fps();
    pal = value === 'pal';
    marking('standard', value);
    position = Math.round(t * fps());
    initTimeline();
  }
  async function importFile(file) {
    if (!file) return;
    if (!/\.json$/i.test(file.name)) return setSource('file', file);
    const valid = (n, min = 0, max = 100) => Number.isInteger(n) && n >= min && n <= max;
    try {
      if (file.size > 65536) throw new Error();
      const s = JSON.parse(await file.text());
      if (
        s.version !== 2 ||
        s.mode !== 'preview' || !Object.hasOwn(presets,s.preset) ||
        s.lab !== experiment.name ||
        !valid(s.amount, 0, 2000) ||
        !['ntsc', 'pal'].includes(s.standard) ||
        !valid(s.seed, 1, 4294967295) ||
        !valid(s.burst) ||
        !valid(s.strength) ||
        typeof s.enabled !== 'boolean' ||
        !Array.isArray(s.channel) ||
        s.channel.length !== 4 ||
        !s.channel.every((n, i) => (i ? valid(n) : valid(n, -30, 60)))
      )
        throw new Error();
      seed = s.seed;
      preset(s.preset);
      enabled = s.enabled;
      setControl('strength', s.strength);
      setControl('amount', s.amount);
      controls.forEach((id, i) => setControl(id, s.channel[i]));
      updateEnabled();
      updatePreset();
      position = 0;
      setStandard(s.standard);
      notify('Settings restored for the current source.');
    } catch {
      notify('Choose an Analog Lab settings JSON file.');
    }
  }
  function closeMenus() {
    for (const key of ['source', 'export', 'experiment']) {
      $(key).setAttribute('aria-expanded', 'false');
      $(key + 's').hidden = true;
    }
  }
  for (const key of ['source', 'export', 'experiment'])
    $(key).onclick = (e) => {
      e.stopPropagation();
      const open = $(key + 's').hidden;
      closeMenus();
      $(key + 's').hidden = !open;
      $(key).setAttribute('aria-expanded', String(open));
    };
  document.addEventListener('click', closeMenus);
  $('framing').onclick = () => {
    const wide = $('scope').classList.toggle('wide');
    $('framing').setAttribute('aria-pressed', String(!wide));
  };
  document.querySelectorAll('[data-source]').forEach((b) => (b.onclick = () => setSource(b.dataset.source)));
  $('import').onclick = $('importMenu').onclick = () => $('file').click();
  $('file').onchange = () => {
    importFile($('file').files[0]);
    $('file').value = '';
  };
  window.ondragover = (e) => {
    e.preventDefault();
    document.body.classList.add('over');
  };
  window.ondragleave = (e) => {
    if (!e.relatedTarget) document.body.classList.remove('over');
  };
  window.ondrop = (e) => {
    e.preventDefault();
    document.body.classList.remove('over');
    importFile(e.dataTransfer.files[0]);
  };
  $('summary').onclick = showSummary;
  $('saveStats').onclick = () => exportStats();
  $('snap').onclick = $('saveImage').onclick = snapshot;
  $('saveConfig').onclick = () =>
    download(new Blob([JSON.stringify(settings(), null, 2)], { type: 'application/json' }), 'json');
  function segments(id, fn) {
    $(id)
      .querySelectorAll('button')
      .forEach(
        (b) =>
          (b.onclick = () => {
            marking(id, b.dataset.value);
            fn(b.dataset.value);
          })
      );
  }
  segments('standard', setStandard);
  segments('view', (value) => {
    $('stage').className = value;
    if (value === 'reference' && ready && (rendered >= 0 || busy)) {
      worker.postMessage({referenceOnly: true, revision});
    }
  });
  segments('presets', preset);
  $('wipe').oninput = () => $('stage').style.setProperty('--split', $('wipe').value + '%');
  $('reset').onclick = () => {
    seed = 1337;
    preset('weak');
    initTimeline();
  };
  $('enabled').onclick = () => {
    enabled = !enabled;
    updateEnabled();
    refreshFilter();
  };
  $('play').onclick = () => play(!playing);
  $('step').onclick = () => {
    play(false);
    if (busy || pending) return;
    if (position >= count() - 1) {
      if (loop) seek(0);
      return;
    }
    position++;
    schedule('step');
  };
  $('restart').onclick = () => seek(0);
  $('loop').onclick = () => {
    loop = !loop;
    $('loop').setAttribute('aria-pressed', String(loop));
  };
  $('seek').oninput = () => {
    play(false);
    seek(+$('seek').value);
  };
  async function fullscreen() {
    try {
      if (document.fullscreenElement) await document.exitFullscreen();
      else await $('scope').requestFullscreen();
    } catch {
      notify('Full screen is unavailable in this browser.');
    }
  }
  $('expand').onclick = fullscreen;
  $('settings').onclick = () => {
    $('seed').value = seed;
    $('options').showModal();
  };
  $('applyOptions').onclick = () => {
    if (!$('seed').reportValidity()) return;
    seed = +$('seed').value;
    $('options').close();
    seek(0);
  };
  $('guide').onclick = $('info').onclick = () => $('instructions').showModal();
  document.querySelectorAll('.close').forEach((b) => (b.onclick = () => b.closest('dialog').close()));
  document.addEventListener('keydown', (e) => {
    if ($('scope').hidden) return;
    if (e.key === 'Escape') closeMenus();
    if (
      e.metaKey ||
      e.ctrlKey ||
      e.altKey ||
      document.querySelector('dialog[open]') ||
      e.target.matches('input,select,textarea')
    )
      return;
    const button = { ' ': 'play', arrowright: 'step', r: 'restart', f: 'expand' }[e.key.toLowerCase()];
    if (button) {
      e.preventDefault();
      $(button).click();
    }
  });
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) stopClock();
    if (!document.hidden && playing) schedule();
  });
  new ResizeObserver(([entry]) => {
    graphBox = entry.contentRect;
    plot();
  }).observe(graph);
  new IntersectionObserver(([entry]) => {
    graphVisible = entry.isIntersecting;
    plot();
  }).observe(graph);
  $('snap').disabled = true;
  const bench = setupBenchmark(config, {
    snapshot: () => ({...settings(), key: current, source, bars}),
    pause: () => play(false),
    shutdown: () => { stopClock(); playing = false; worker?.terminate(); },
    notify,
  });
  preset('weak');
  for (const [key, spec] of Object.entries(experiments)) {
    const button = document.createElement('button');
    button.textContent = spec.name;
    button.dataset.key = key;
    button.onclick = () => {
      window.history.replaceState(null, '', '#' + key);
      selectExperiment(key);
    };
    $('experiments').append(button);
  }
  function route() {
    if ($('scope').hidden) return;
    const key = location.hash.slice(1);
    selectExperiment(Object.hasOwn(experiments, key) ? key : 'upstream');
  }
  window.addEventListener('hashchange', route);
  route();
  await setSource('demo');
}
boot().catch(error => {
  document.getElementById('loading').textContent = 'Cannot start the player. ' + error.message;
});
