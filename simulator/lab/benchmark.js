// SPDX-License-Identifier: AGPL-3.0-or-later
const $ = id => document.getElementById(id);
const form = $('setup'), f = form.elements;
const methods = {field:'Upstream / whole field', rows:'Upstream / streaming', compare:'Whole field / streaming'};
function status(message,error=false){
  $('status').textContent=message;
  $('status').classList.toggle('error',error);
}

function manageSession(player, isRunning){
  const tab=Array.from(crypto.getRandomValues(new Uint8Array(16)),n=>n.toString(16).padStart(2,'0')).join('');
  let timer, stopped=false;
  const send=path=>fetch(path,{method:'POST',headers:{'X-Lab':tab},keepalive:true});
  function finish(){
    if(stopped)return;
    stopped=true;
    clearInterval(timer);
    $('stop').hidden=true;
    player.shutdown();
    // Keep the local scores and saved path, including a run still finishing.
    document.querySelectorAll('dialog[open]').forEach(dialog=>dialog.close());
    document.querySelectorAll('header, #scope, .instruments, footer, #downloads, #reportPanel')
      .forEach(el=>el.hidden=true);
    if(isRunning()) $('endTitle').textContent='Finishing benchmark…';
    $('sessionEnd').hidden=false;
  }
  async function stay(){
    if(stopped)return;
    try{if(!(await send('/stay')).ok)finish();}catch{finish();}
  }
  $('stop').hidden=false;
  $('stop').onclick=async()=>{
    if(!confirm('Stop Analog Lab for all tabs? A running comparison will finish before shutdown.'))return;
    try{if((await send('/stop')).ok)return finish();}catch{}
    status('Could not reach the lab. Use the Stop launcher.',true);
  };
  function start(){
    clearInterval(timer);stay();timer=setInterval(stay,20000);
  }
  addEventListener('pagehide',()=>{
    clearInterval(timer);
    if(!stopped)send('/leave').catch(()=>{});
  });
  addEventListener('pageshow',e=>{if(e.persisted&&!stopped)start();});
  start();
  return finish;
}

function ready(el,event){
  return new Promise((resolve,reject)=>{
    el['on'+event]=resolve;
    el.onerror=()=>reject(Error('Browser could not read this file.'));
  });
}
// Decode local media here. Only packed camera pixels reach the native runner.
async function input(data,file){
  if(data.source==='capture'){
    if(!file.size||file.size>512*1024*1024)throw Error('Select an IQP1 file up to 512 MiB.');
    return file;
  }
  if(!['image','video'].includes(data.source))return null;
  const video=data.source==='video', el=video?document.createElement('video'):new Image();
  const url=URL.createObjectURL(file), pal=data.standard==='PAL', rate=pal?50:60000/1001;
  const canvas=document.createElement('canvas'), frames=[];
  canvas.width=640;canvas.height=pal?288:240;
  const ctx=canvas.getContext('2d',{willReadFrequently:true});
  try{
    const loaded=ready(el,video?'loadeddata':'load');
    if(video){el.muted=true;el.playsInline=true;}
    el.src=url;await loaded;
    if(video&&(data.fields-1)/rate>=el.duration)throw Error('Short video. Reduce the interval count.');
    const w=video?el.videoWidth:el.naturalWidth,h=video?el.videoHeight:el.naturalHeight;
    const cw=Math.min(w,h*4/3),ch=Math.min(h,w*3/4);
    for(let i=0;i<(video?data.fields:1);i++){
      if(i){
        status('Reading frame '+(i+1)+' of '+data.fields+'…');
        const seek=ready(el,'seeked');el.currentTime=i/rate;await seek;
      }
      ctx.drawImage(el,(w-cw)/2,(h-ch)/2,cw,ch,0,0,640,canvas.height);
      frames.push(ctx.getImageData(0,0,640,canvas.height).data);
    }
    return new Blob(frames);
  }finally{URL.revokeObjectURL(url);}
}

function displayScores(r) {
    const s = r.settings;
    const a = s.method === 'compare' ? 'Whole field' : 'Upstream';
    const b = ({field:'Whole field',rows:'Streaming',compare:'Streaming'})[s.method] || s.experiment;
    $('pathA').textContent = a;
    $('pathB').textContent = b;
    $('timingSettings').textContent = [
      s.experiment, s.standard, s.mhz+' MHz', s.source, s.cnr == null ? 'IQP1' : s.cnr+' dB',
      r.matched+'/'+r.intervals+' matched', r.changed_matched+' changed among matches',
      r.changed+' changed overall'
    ].join(' · ');
    const rows = $('timingRows');
    rows.replaceChildren();
    function metric(label, x, y, delta, unit, digits) {
      const tr = rows.insertRow();
      tr.insertCell().textContent = label;
      const format = v => v == null ? '—' : v.toFixed(digits) + unit;
      for (const v of [x,y]) tr.insertCell().textContent = format(v);
      const cell = tr.insertCell();
      cell.textContent = (delta>0 ? '+' : '') + (unit==='%' && delta!=null ? delta.toFixed(2)+' pp' : format(delta));
      cell.className = delta<0 ? 'less' : delta>0 ? 'more' : '';
    }
    for (const [label, key] of [
      ['Mean delay','latency_mean_us'], ['P99 delay','latency_p99_us'],
      ['Worst delay','latency_max_us'], ['Buffering','buffer_mean_us'], ['Late rows','late_pct'],
    ]) {
      const pct = key === 'late_pct';
      const scale = v => v == null ? null : pct ? v : v/1000;
      const value = side => r.timing[side].rows ? scale(r.timing[side][key]) : null;
      metric(label,value('A'),value('B'),scale(r.delta[key]),pct?'%':' ms',pct?2:3);
    }
    for (const [key,label] of [['y_mae','Luma error'],['uv_mae','Chroma error'],['large','Large errors']]) {
      const x=r.A.paired[key], y=r.B.paired[key];
      if (x!=null && y!=null) metric(label,x,y,y-x,'',2);
    }
    const notes = [];
    if (!r.matched) notes.push('No matched intervals. Paired quality scores are unavailable.');
    if (s.cnr==null) notes.push('IQP1 replay has no clean reference.');
    else if (r.matched) notes.push('Errors use matched intervals with a clean reference.');
    if (s.trial==='upstream') notes.push('Both paths use upstream. Host timing can vary.');
    $('quality').textContent = notes.join(' ');
    const g = $('timingGraph').getContext('2d');
    const peak = Math.ceil(10 * Math.max(.05, ...r.latency_ms.flat())) / 10;
    g.clearRect(0, 0, 1120, 266);
    g.font = '24px system-ui';
    g.fillStyle = '#aeb8be';
    g.strokeStyle = '#353c40';
    g.lineWidth = 2;
    for (let tick = 0; tick <= 2; tick++) {
      const y = 210 - tick * 95;
      g.fillText(Number((peak * tick / 2).toFixed(2)) + ' ms', 0, y + 8);
      g.beginPath();
      g.moveTo(104, y);
      g.lineTo(1114, y);
      g.stroke();
    }
    g.fillText('Interval 1', 104, 258);
    g.fillText(String(r.intervals), 1078, 258);
    g.lineWidth = 4;
    for (const [i, color] of ['#71b9ff', '#b2f672'].entries()) {
      g.strokeStyle = color;
      g.beginPath();
      let gap = true;
      r.latency_ms.forEach((pair, j) => {
        if (pair[i] == null) { gap = true; return; }
        const x = 104 + 1010 * j / Math.max(1, r.intervals - 1), y = 210 - 190 * pair[i] / peak;
        if (gap) g.moveTo(x, y);
        else g.lineTo(x, y);
        gap = false;
      });
      g.stroke();
    }
  }

function results({folder,cases,signal,summaries}) {
  const nav = $('downloads'), select = $('cases');
  const root = '/' + folder + '/';
  select.replaceChildren();
  for (const name of cases) select.add(new Option(name,name));
  select.hidden = cases.length===1;
  function display() {
    $('timing').hidden=false;
    displayScores(summaries[select.value]);
    if (!$('sessionEnd').hidden) return;
    const base = root + select.value + '/';
    nav.replaceChildren();
    function link(url,label,open=false) {
      const a = document.createElement('a');
      a.href=url;
      a.textContent=label;
      if (open) {a.target='_blank';a.rel='noopener';}
      else a.download=url.split('/').pop();
      nav.append(a);
    }
    link(base+'report.html','Open report ↗',true);
    link(base+'report.html','Save HTML');
    link(base+'summary.json','JSON');
    link(base+'fields.csv','Fields CSV');
    link(base+'timing.csv','Timing CSV');
    if(signal) link(base+'signal.iqp','PHASE8');
    if(cases.length>1) link(root+'matrix.csv','Matrix CSV');
    const report = $('report'), panel = $('reportPanel');
    report.removeAttribute('src');
    panel.ontoggle = () => {
      if(panel.open && !report.hasAttribute('src')) report.src=base+'report.html';
    };
    if(panel.open) report.src=base+'report.html';
  }
  select.onchange = display;
  display();
}

export function setupBenchmark(config, player) {
  let running = false;
  const finish = config.autoStop && manageSession(player, () => running);
  if (config.warnings.length) player.notify(config.warnings.join(' · '));
  function show(id, visible) {
    $(id).hidden = !visible;
    $(id).querySelectorAll('input,select').forEach(el=>el.disabled=!visible);
  }
  function sync() {
    const s = player.snapshot();
    const iq = f.input.value==='capture';
    const chart = !iq && s.source?.id==='test';
    const matrix = chart && f.matrix.checked;
    show('capture',iq);
    show('synthetic',!iq);
    show('clockDrift',!iq);
    show('matrix',chart);
    show('save',!iq && !matrix);
    show('preview',config.preview && !matrix);
    f.mhz.disabled=matrix;
    $('plan').textContent = [iq ? 'IQP1' : s.source?.name, s.standard.toUpperCase(),
      s.enabled ? s.lab : 'Bypassed · upstream only', iq ? '' : 'Seed '+s.seed].filter(Boolean).join(' · ');
    $('description').textContent = config.catalog[s.key].description;
    $('note').textContent = matrix ? 'Four chart runs with one seed, scores only.'
      : iq ? 'Select the original standard in the player before replay.'
      : 'Runs from the start using the current signal and filter controls. Streaming is measured here only.';
    $('go').textContent = running ? 'Running…' : iq ? 'Replay IQP1' : 'Run benchmark';
    $('benchSummary').textContent = (matrix ? 'Four cases' : f.mhz.value+' MHz') +
      ' · '+f.fields.value+' intervals' + (f.method.value==='auto' ? '' :
      ' · '+({field:'Whole field',rows:'Streaming',compare:'Compare'})[f.method.value]);
    $('go').disabled = running || !s.source;
  }
  function configure() {
    sync();
    $('benchmark').showModal();
  }
  function selectTrial(key) {
    f.method.replaceChildren();
    for(const id of config.methods[key]) {
      const label = methods[id] || 'Upstream / '+(key==='upstream'?'upstream':config.catalog[key].name);
      f.method.add(new Option(label,id));
    }
    sync();
  }
  $('configure').onclick = $('benchSummary').onclick = configure;
  $('benchmark').onclose = sync;
  $('openIQ').onclick = () => { f.input.value='capture'; configure(); };
  $('done').onclick = () => $('benchmark').close();
  f.input.onchange = f.matrix.onchange = sync;
  $('go').onclick = () => {
    sync();
    if(!form.checkValidity()) { configure(); form.reportValidity(); return; }
    form.requestSubmit();
  };
  form.onsubmit = async event => {
    event.preventDefault();
    if (running) return;
    const s=player.snapshot(), src=s.source;
    const data=Object.fromEntries(new FormData(form));
    const capture = data.input==='capture';
    data.source = capture ? 'capture' : src.id==='test' ? 'chart'
      : src.id==='demo' ? 'demo' : src.duration ? 'video' : 'image';
    const file = capture ? $('iqFile').files[0] : src.file;
    data.standard = s.standard.toUpperCase();
    data.trial = s.enabled ? s.key : 'upstream';
    if(!s.enabled) data.method='auto';
    data.strength = s.strength/100;
    if (!capture) {
      const [cnr,echo,interference,fade]=s.channel;
      Object.assign(data,{seed:s.seed,preset:s.preset,cnr,echo:echo/100,interference:interference/100,
                          fade:fade/100,hits:s.amount});
    }
    if (data.matrix) {data.standard='NTSC';data.mhz=10;}
    $('benchmark').close();
    player.pause();
    running=true;
    $('configure').disabled=true;
    form.querySelector('[type=submit]').disabled=true;
    sync();
    $('timing').hidden=true;
    $('report').removeAttribute('src');
    status('Preparing input…');
    $('status').scrollIntoView({block:'center'});
    try {
      const body = !capture && src.id==='bars' ? new Blob([s.bars()]) : await input(data,file);
      status('Running native receivers… The first run compiles the selected paths.');
      const response=await fetch('/run',{method:'POST',headers:{'X-Lab':JSON.stringify(data)},body:body||new Blob()});
      if(!response.ok) throw Error(await response.text());
      const result=await response.json();
      if(result.stopping) finish();
      status(config.persistent ? 'Saved in simulator/results/'+result.folder : 'Complete. Save reports before stopping the lab.');
      results(result);
      $('timing').scrollIntoView({block:'start'});
    } catch(err) {
      status(err.message,true);
      player.notify(err.message);
    } finally {
      running=false;
      if(!$('sessionEnd').hidden) $('endTitle').textContent='You can close this tab';
      $('configure').disabled=false;
      form.querySelector('[type=submit]').disabled=false;
      sync();
    }
  };
  return {selectTrial, sourceChanged() { f.input.value='player'; sync(); }};
}
