const codecs = [
  { id: 'split', name: 'Babe split', babe: true },
  { id: 'block', name: 'Babe block', babe: true },
  { id: 'h264', name: 'H.264' },
  { id: 'vp8', name: 'VP8' },
  { id: 'vp9', name: 'VP9' },
  { id: 'av1', name: 'AV1' },
];
import { scenarios } from './netpath.js';

const $ = (id) => document.getElementById(id);
const video = $('src');
const keep = 3000; // the numbers' window, ms
const graphSpan = 30; // seconds in a row's graph
let gen = 0; // the stream: anew on a new source or setting
const mode = 'psnr'; // every codec held at the same PSNR (the worker can hold a channel too: 'rate')
const aims = { rate: 50.5, psnr: 21.5 }; // 35 dB
let zoom = 'fit';
let at = 50;
let size = null; // {w, h}
let source = null; // the frame just taken: {rgba, w, h, t}
let paused = false;
let tick = null;
let started = 0;

for (const c of codecs) {
  c.worker = new Worker('video-worker.js', { type: 'module', name: c.id });
  c.log = []; // the answers of the window: {t, bytes, psnr, ssim, enc, dec, sent}
  c.secs = []; // bytes a second, the last graphSpan
  c.worker.onmessage = ({ data }) => {
    if (!data.result) c.busy = false; // it answered the frame handed over: the next may go
    if (data.gen !== gen || data.taken) return;
    if (data.error) { c.error = data.error; row(c); return; }
    c.error = null;
    if (data.skipped) { c.missed = (c.missed || 0) + 1; return; }
    const now = performance.now();
    c.log.push({ t: now, bytes: data.bytes, psnr: data.psnr, ssim: data.ssim, enc: data.enc, dec: data.dec, frozen: data.frozen });
    c.status = data.status || '';
    if (data.q) c.q = data.q;
    if (data.rgba) c.pic = data.rgba;
    const s = Math.floor((now - started) / 1000);
    c.secs[s] = (c.secs[s] || 0) + data.bytes;
  };
  c.worker.onerror = (e) => { c.error = e.message || 'the worker did not start'; row(c); };
  const tr = document.createElement('tr');
  if (c.babe) tr.className = 'babe';
  c.row = tr;
  c.graph = Object.assign(document.createElement('canvas'), { width: 150, height: 28, className: 'spark' });
  $('rows').append(tr);
}
for (const [id, dflt] of [['left', 'split'], ['right', 'h264']]) {
  for (const o of [{ id: 'source', name: 'Source' }, ...codecs]) $(id).add(new Option(o.name, o.id, false, o.id === dflt));
  $(id).onchange = sides;
}

// active says whether c is on a side: only those two code (the others
// would take the CPU from them).
function active(c) { return c.id === $('left').value || c.id === $('right').value; }

// fresh starts c's stream anew: from a keyframe, its numbers cleared.
function fresh(c) {
  c.log = []; c.secs = []; c.q = ''; c.pic = null; c.s = null; c.error = null; c.missed = 0; c.busy = false;
  c.worker.postMessage({ reset: true, gen, net: net() });
  c.status = '';
}

// sides: a codec newly put on a side starts afresh, one taken off stops.
function sides() {
  for (const c of codecs) {
    const on = active(c);
    if (on && !c.on) fresh(c);
    c.on = on;
    row(c);
  }
  draw();
}

function rateOf(v) { return 500 * (8192 / 500) ** (v / 100); } // 500 B/s to 8 KiB/s
function psnrOf(v) { return 32 + 0.14 * v; } // 32 to 46 dB
function target() { return mode === 'rate' ? rateOf($('aim').value) : psnrOf($('aim').value); }
function rateText(b) {
  const kbit = (b * 8) / 1000;
  return `${kbit < 10 ? kbit.toFixed(1) : Math.round(kbit)} kbit/s`;
}
function aimLabel() {
  $('aimLabel').textContent = mode === 'rate' ? 'Channel' : 'Quality';
  const t = target();
  $('aimOut').value = mode === 'rate' ? `${rateText(t)}, ${t < 1024 ? `${Math.round(t)} B/s` : `${(t / 1024).toFixed(1)} KiB/s`}` : `PSNR ${t.toFixed(1)} dB`;
}

function stats(c) {
  const now = performance.now();
  while (c.log.length && c.log[0].t < now - keep) c.log.shift();
  const l = c.log, span = Math.min(keep, now - started) / 1000;
  if (!l.length || span <= 0) return null;
  const mean = (k, f = (x) => x[k] !== undefined && !Number.isNaN(x[k])) => {
    const v = l.filter(f).map((x) => x[k]);
    return v.length ? v.reduce((a, b) => a + b, 0) / v.length : undefined;
  };
  return {
    rate: l.reduce((a, x) => a + x.bytes, 0) / span,
    sent: l.filter((x) => x.bytes > 0).length / span,
    psnr: mean('psnr'), ssim: mean('ssim'),
    enc: mean('enc', (x) => x.bytes > 0 && x.enc !== undefined), dec: mean('dec', (x) => x.bytes > 0 && x.dec !== undefined),
    frozen: l.filter((x) => x.frozen).length / l.length,
  };
}

function ms(v) { return v === undefined ? '' : v < 10 ? v.toFixed(1) : String(Math.round(v)); }

function row(c) {
  const cell = (v, small) => {
    const td = document.createElement('td');
    td.textContent = v;
    if (small) td.append(Object.assign(document.createElement('small'), { textContent: small }));
    return td;
  };
  const s = c.error ? null : stats(c);
  const cells = [cell(c.name)];
  c.row.classList.toggle('off', !active(c));
  if (!active(c)) cells.push(Object.assign(cell('Not running: put it on a side above the picture'), { colSpan: 9 }));
  else if (c.error) cells.push(cell(''), cell(''), cell(''), cell(''), cell(''), cell(''), cell(''), Object.assign(cell(c.error), { colSpan: 2 }));
  else if (!s) cells.push(cell(source ? '…' : ''), cell(''), cell(''), cell(''), cell(''), cell(''), cell(''), cell(''), cell(''));
  else {
    cells.push(
      cell(rateText(s.rate), s.rate < 1024 ? `${Math.round(s.rate)} B/s` : `${(s.rate / 1024).toFixed(1)} KiB/s`),
      cell(s.sent.toFixed(1), `a second, of ${$('fps').value}`),
      cell(c.q || ''),
      cell(s.psnr === undefined ? '' : s.psnr.toFixed(2)), cell(s.ssim === undefined ? '' : s.ssim.toFixed(4)),
      cell(net() ? `${Math.round(100 * s.frozen)}%` : ''), cell(ms(s.enc)), cell(ms(s.dec)), cell(''),
    );
    cells[9].append(c.graph);
    spark(c);
    c.s = s;
    c.cells = cells;
  }
  c.row.replaceChildren(...cells);
}

// spark draws the bytes a second of the last graphSpan seconds as bars, all
// rows on one scale: the target channel's or the most any sent.
function spark(c) {
  const g = c.graph.getContext('2d');
  const W = c.graph.width, H = c.graph.height;
  g.clearRect(0, 0, W, H);
  const now = Math.floor((performance.now() - started) / 1000);
  const top = Math.max(mode === 'rate' ? target() * 1.5 : 1, ...codecs.map((x) => Math.max(0, ...x.secs.slice(-graphSpan).filter(Boolean))));
  const bw = W / graphSpan;
  g.fillStyle = getComputedStyle(c.row).getPropertyValue(c.babe ? '--babe' : '--dim');
  for (let i = 0; i < graphSpan; i++) {
    const v = c.secs[now - graphSpan + i] || 0;
    const h = Math.max(v ? 1 : 0, (v / top) * H);
    g.fillRect(i * bw, H - h, bw - 1, h);
  }
  if (mode === 'rate') {
    g.fillStyle = getComputedStyle(c.row).getPropertyValue('--fg');
    g.fillRect(0, Math.round(H - (target() / top) * H), W, 1);
  }
}

function marks() {
  const ok = codecs.filter((c) => active(c) && !c.error && c.s && c.cells);
  if (!ok.length) return;
  const [k, i, f] = mode === 'rate' ? ['psnr', 4, Math.max] : ['rate', 1, Math.min];
  const top = f(...ok.map((c) => c.s[k]).filter((v) => v !== undefined));
  for (const c of ok) c.cells[i].classList.toggle('best', c.s[k] === top);
}

function draw() {
  if (!size) return;
  for (const [cv, sel] of [['cl', 'left'], ['cr', 'right']]) {
    const el = $(cv);
    if (el.width !== size.w || el.height !== size.h) { el.width = size.w; el.height = size.h; }
    const g = el.getContext('2d');
    const id = $(sel).value;
    const px = id === 'source' ? source && source.rgba : codecs.find((c) => c.id === id).pic;
    if (px && px.length === size.w * size.h * 4) g.putImageData(new ImageData(new Uint8ClampedArray(px), size.w, size.h), 0, 0);
    else { g.fillStyle = '#7a7a7a'; g.fillRect(0, 0, size.w, size.h); }
  }
  layout();
}

function layout() {
  if (!size) return;
  const paper = $('paper'), stage = $('stage');
  let s = zoom;
  if (zoom === 'fit') s = Math.min(stage.clientWidth / size.w, (innerHeight * 0.7) / size.h, 3);
  paper.style.width = `${size.w * s}px`;
  paper.style.height = `${size.h * s}px`;
  paper.classList.toggle('sharp', s >= 2);
  $('cr').style.clipPath = `inset(0 0 0 ${at}%)`;
  $('split').style.left = `${at}%`;
  $('split').setAttribute('aria-valuenow', Math.round(at));
}

// restart begins the stream anew: every codec from a keyframe, the numbers
// cleared.
function restart() {
  gen++;
  started = performance.now();
  for (const c of codecs) {
    fresh(c);
    c.on = active(c);
    row(c);
  }
  aimLabel();
}

const grab = new OffscreenCanvas(16, 16);
const gg = grab.getContext('2d', { willReadFrequently: true });

function frameSize() {
  const vw = video.videoWidth, vh = video.videoHeight;
  if (!vw || !vh) return null;
  const side = Number($('side').value);
  const s = side / Math.max(vw, vh);
  const even = (v) => Math.max(16, 2 * Math.round((v * s) / 2));
  return { w: even(vw), h: even(vh) };
}

function take() {
  if (paused || video.readyState < 2) return;
  const fs = frameSize();
  if (!fs) return;
  if (!size || size.w !== fs.w || size.h !== fs.h) {
    size = fs;
    grab.width = fs.w; grab.height = fs.h;
    restart();
  }
  gg.drawImage(video, 0, 0, size.w, size.h);
  const rgba = gg.getImageData(0, 0, size.w, size.h).data;
  source = { rgba, w: size.w, h: size.h, t: performance.now() };
  const p = { gen, frame: source, by: mode, target: target(), fps: Number($('fps').value), net: net() };
  for (const c of codecs) {
    if (c.error || !active(c)) continue;
    // A codec still on the frame before misses this one: no queue grows
    // behind it (the picture would lag ever more).
    if (c.busy) { c.missed = (c.missed || 0) + 1; continue; }
    c.busy = true;
    c.worker.postMessage(p);
  }
}

function start() {
  clearInterval(tick);
  tick = setInterval(take, 1000 / Number($('fps').value));
  $('empty').hidden = true;
  $('paper').hidden = false;
  size = null;
}

// The view and the table, a few times a second.
setInterval(() => {
  if (!source) return;
  for (const c of codecs) row(c);
  marks();
  status();
}, 500);
(function frame() { if (source && !paused) draw(); requestAnimationFrame(frame); })();

function status() {
  const missed = codecs.filter((c) => c.missed).map((c) => `${c.name} ${c.missed}`);
  $('frameOut').value = size ? `${size.w}×${size.h}` : '';
  $('status').textContent = missed.length ? `Frames missed, the codec still busy: ${missed.join(', ')}` : '';
  // The path as each side's codec meets it.
  const on = codecs.filter((c) => active(c) && c.status);
  $('path').replaceChildren(...on.map((c) => Object.assign(document.createElement('span'), { textContent: `${c.name}: ${c.status}`, className: 'line' })));
}

// net is the network scenario picked (0: none).
function net() { return Number($('net').value) || 0; }

async function camera() {
  try {
    const s = await navigator.mediaDevices.getUserMedia({ video: { width: { ideal: 1280 }, height: { ideal: 720 } }, audio: false });
    use(s, null);
  } catch (e) {
    $('status').textContent = `The camera did not open: ${e.message}`;
  }
}

function use(stream, url) {
  if (video.srcObject) for (const t of video.srcObject.getTracks()) t.stop();
  if (video.src && video.src.startsWith('blob:')) URL.revokeObjectURL(video.src);
  video.srcObject = stream;
  if (url) video.src = url; else video.removeAttribute('src');
  video.play().then(start, (e) => { $('status').textContent = `The video did not play: ${e.message}`; });
  for (const x of $('samples').children) x.setAttribute('aria-pressed', false);
}

function own(f) {
  if (!f) return;
  use(null, URL.createObjectURL(f));
}

$('camera').onclick = camera;
$('file').onchange = (e) => { own(e.target.files[0]); e.target.value = ''; };
for (const t of ['dragover', 'dragleave', 'drop']) {
  document.addEventListener(t, (e) => {
    e.preventDefault();
    $('drop').classList.toggle('over', t === 'dragover');
    if (t === 'drop') own([...e.dataTransfer.files].find((f) => f.type.startsWith('video/')));
  });
}
$('aim').oninput = () => { aims[mode] = $('aim').value; aimLabel(); };
$('side').onchange = () => { size = null; };
$('fps').onchange = () => { if (tick) start(); };
scenarios.forEach((s, i) => $('net').add(new Option(i ? `Network: ${s.label}` : 'Network: none', i)));
$('net').onchange = () => { if (source) restart(); };
$('pause').onclick = () => {
  paused = !paused;
  $('pause').setAttribute('aria-pressed', paused);
  $('pause').textContent = paused ? 'Go on' : 'Pause';
  if (paused) video.pause(); else video.play();
};
for (const b of document.querySelectorAll('[data-zoom]')) {
  b.onclick = () => {
    zoom = b.dataset.zoom === 'fit' ? 'fit' : Number(b.dataset.zoom);
    for (const x of document.querySelectorAll('[data-zoom]')) x.setAttribute('aria-pressed', x === b);
    layout();
  };
}
const move = (x) => {
  const r = $('paper').getBoundingClientRect();
  at = Math.min(100, Math.max(0, ((x - r.left) / r.width) * 100));
  layout();
};
$('split').onpointerdown = (e) => { $('split').setPointerCapture(e.pointerId); e.preventDefault(); };
$('split').onpointermove = (e) => { if ($('split').hasPointerCapture(e.pointerId)) move(e.clientX); };
$('split').onkeydown = (e) => {
  const d = { ArrowLeft: -2, ArrowRight: 2 }[e.key];
  if (d) { at = Math.min(100, Math.max(0, at + d)); layout(); e.preventDefault(); }
};
addEventListener('resize', layout);
$('paper').hidden = true;
aimLabel();
for (const c of codecs) row(c);

const list = await (await fetch('site.json')).json(); // {version, samples, videos}
$('ver').textContent = list.version;
for (const v of list.videos || []) {
  const b = document.createElement('button');
  b.title = v.name;
  b.append(Object.assign(new Image(), { src: `videos/${v.poster}`, alt: v.name }));
  b.onclick = () => { use(null, `videos/${v.file}`); b.setAttribute('aria-pressed', true); };
  $('samples').append(b);
}
