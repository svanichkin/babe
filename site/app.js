const codecs = [
  { id: 'split', name: 'Babe split', babe: true, ext: 'babe' },
  { id: 'block', name: 'Babe block', babe: true, ext: 'babe' },
  { id: 'text', name: 'Babe text', babe: true, ext: 'babe' },
  { id: 'jpeg', name: 'JPEG (MozJPEG)', ext: 'jpg' },
  { id: 'webp', name: 'WebP', ext: 'webp' },
  { id: 'avif', name: 'AVIF', ext: 'avif' },
  { id: 'jxl', name: 'JPEG XL', ext: 'jxl' },
];
const $ = (id) => document.getElementById(id);
const maxSide = 1280;
let pic = null; // {rgba, w, h, name}
let job = 0;
let results = {}; // by codec: a worker's answer
let zoom = 'fit';
// What is made equal, each with its slider's place.
const by = { ssim: 30, psnr: 33, size: 45 };
let mode = 'ssim';
let at = 50; // the divider, per cent

for (const c of codecs) {
  c.worker = new Worker('worker.js', { type: 'module', name: c.id });
  c.worker.onmessage = ({ data }) => {
    if (data.job !== job) return;
    if ('enc' in data) {
      results[c.id].enc = data.enc;
      results[c.id].dec = data.dec;
    } else results[c.id] = data;
    row(c);
    marks();
    if (!('enc' in data)) draw();
    next();
  };
  c.worker.onerror = (e) => {
    results[c.id] = { job, error: e.message || 'the worker did not start' };
    row(c);
    next();
  };
  const tr = document.createElement('tr');
  if (c.babe) tr.className = 'babe';
  c.row = tr;
  $('rows').append(tr);
}
for (const [id, dflt] of [['left', 'split'], ['right', 'avif']]) {
  for (const o of [{ id: 'original', name: 'Original' }, ...codecs]) $(id).add(new Option(o.name, o.id, false, o.id === dflt));
  $(id).onchange = draw;
}

function kb(n) { return n < 10000 ? `${n} B` : `${(n / 1024).toFixed(1)} KB`; }
function target() {
  const v = $('aim').value;
  if (mode === 'ssim') return 1 - 0.5 * 0.002 ** (v / 100); // 0.5 to 0.999
  if (mode === 'psnr') return 18 + 0.32 * v; // 18 to 50 dB
  const bpp = 0.04 * 60 ** (v / 100); // 0.04 to 2.4 bits a pixel
  return Math.max(200, Math.round((pic.w * pic.h * bpp) / 8));
}
function sizeLabel() {
  const t = target();
  $('aimLabel').textContent = mode === 'size' ? 'File size' : 'Quality';
  $('sizeOut').value = mode === 'ssim' ? `SSIM ${t.toFixed(3)}` : mode === 'psnr' ? `PSNR ${t.toFixed(1)} dB` : `${kb(t)}, ${((t * 8) / pic.w / pic.h).toFixed(2)} bpp`;
}

function row(c) {
  const r = results[c.id];
  const cell = (v, small) => {
    const td = document.createElement('td');
    td.textContent = v;
    if (small) td.append(Object.assign(document.createElement('small'), { textContent: small }));
    return td;
  };
  const cells = [cell(c.name)];
  if (!r || r.error) {
    cells.push(cell(r ? '' : '…'), cell(''), cell(''), cell(''), cell(''), cell(''), cell(r ? r.error : ''));
  } else {
    cells.push(
      cell(r.bytes.toLocaleString('en'), r.fits ? '' : mode === 'size' ? 'does not go lower' : 'does not reach it'), cell(r.q),
      cell(r.psnr === Infinity ? 'exact' : r.psnr.toFixed(2)), cell(r.ssim.toFixed(4)), cell(ms(r.enc)), cell(ms(r.dec)), cell(''),
    );
    const b = Object.assign(document.createElement('button'), { textContent: `Save .${c.ext}` });
    b.onclick = () => {
      const a = document.createElement('a');
      a.href = URL.createObjectURL(new Blob([r.file]));
      a.download = `${pic.name}-${c.id}.${c.ext}`;
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 1000);
    };
    cells[7].append(b);
    c.bytes = cells[1];
    c.psnr = cells[3];
    c.ssim = cells[4];
  }
  c.row.replaceChildren(...cells);
}

function ms(v) { return v === undefined ? '…' : Number.isNaN(v) ? '' : v < 10 ? v.toFixed(1) : String(Math.round(v)); }

// next times the codecs when all have answered, one at a time, so that they
// do not slow each other.
function next() {
  status();
  if (codecs.some((c) => !results[c.id])) return;
  const c = codecs.find((c) => !results[c.id].error && results[c.id].enc === undefined);
  if (c) c.worker.postMessage({ job, time: true });
}

// marks underlines the best numbers among the codecs that fit: the quality at
// equal size, the bytes at equal quality.
function marks() {
  for (const k of mode === 'size' ? ['psnr', 'ssim'] : ['bytes']) {
    const ok = codecs.filter((c) => results[c.id] && !results[c.id].error);
    const fit = ok.filter((c) => results[c.id].fits);
    const top = (k === 'bytes' ? Math.min : Math.max)(...fit.map((c) => results[c.id][k]));
    for (const c of ok) c[k].classList.toggle('best', results[c.id].fits && results[c.id][k] === top);
  }
}

function status() {
  const left = codecs.filter((c) => !results[c.id]).map((c) => c.name);
  const untimed = codecs.filter((c) => results[c.id] && !results[c.id].error && results[c.id].enc === undefined).map((c) => c.name);
  $('status').textContent = left.length ? `Working: ${left.join(', ')}` : untimed.length ? `Timing: ${untimed.join(', ')}` : '';
}

function image(id) {
  if (id === 'original') return pic.rgba;
  const r = results[id];
  return r && r.rgba;
}

function draw() {
  if (!pic) return;
  for (const [cv, sel] of [['cl', 'left'], ['cr', 'right']]) {
    const c = $(cv);
    if (c.width !== pic.w || c.height !== pic.h) { c.width = pic.w; c.height = pic.h; }
    const g = c.getContext('2d');
    const px = image($(sel).value);
    if (px) g.putImageData(new ImageData(px, pic.w, pic.h), 0, 0);
    else { g.fillStyle = '#7a7a7a'; g.fillRect(0, 0, pic.w, pic.h); }
  }
  layout();
}

function layout() {
  const paper = $('paper'), stage = $('stage');
  let s = zoom;
  if (zoom === 'fit') s = Math.min(stage.clientWidth / pic.w, (innerHeight * 0.76) / pic.h, 2);
  paper.style.width = `${pic.w * s}px`;
  paper.style.height = `${pic.h * s}px`;
  paper.classList.toggle('sharp', s >= 2);
  $('cr').style.clipPath = `inset(0 0 0 ${at}%)`;
  $('split').style.left = `${at}%`;
  $('split').setAttribute('aria-valuenow', Math.round(at));
}

let timer;
function run() {
  clearTimeout(timer);
  job++;
  results = {};
  sizeLabel();
  for (const c of codecs) { row(c); c.worker.postMessage({ job }); }
  status();
  draw();
  timer = setTimeout(() => {
    const p = { job, w: pic.w, h: pic.h, by: mode, target: target(), rgba: pic.rgba };
    for (const c of codecs) c.worker.postMessage(p);
  }, 150);
}

async function open(src, name) {
  try {
    const im = await createImageBitmap(src);
    const s = Math.min(1, maxSide / Math.max(im.width, im.height));
    const w = Math.max(8, Math.round(im.width * s)), h = Math.max(8, Math.round(im.height * s));
    const cv = new OffscreenCanvas(w, h);
    const g = cv.getContext('2d');
    g.fillStyle = '#fff'; // transparency on white
    g.fillRect(0, 0, w, h);
    g.imageSmoothingQuality = 'high';
    g.drawImage(im, 0, 0, w, h);
    pic = { rgba: g.getImageData(0, 0, w, h).data, w, h, name };
    run();
  } catch (e) {
    $('status').textContent = `This picture did not open: ${e.message}`;
  }
}

async function sample(s, b) {
  for (const x of $('samples').children) x.setAttribute('aria-pressed', x === b);
  const r = await fetch(`samples/${s}`);
  if (!r.ok) { $('status').textContent = `samples/${s}: ${r.status}`; return; }
  await open(await r.blob(), s.replace(/\.png$/, ''));
}

function own(f) {
  if (!f) return;
  for (const x of $('samples').children) x.setAttribute('aria-pressed', false);
  open(f, f.name.replace(/\.\w+$/, ''));
}
$('file').onchange = (e) => { own(e.target.files[0]); e.target.value = ''; };
for (const t of ['dragover', 'dragleave', 'drop']) {
  document.addEventListener(t, (e) => {
    e.preventDefault();
    $('drop').classList.toggle('over', t === 'dragover');
    if (t === 'drop') own(e.dataTransfer.files[0]);
  });
}
$('aim').oninput = () => { by[mode] = $('aim').value; if (pic) run(); };
for (const b of document.querySelectorAll('[data-by]')) {
  b.onclick = () => {
    mode = b.dataset.by;
    for (const x of document.querySelectorAll('[data-by]')) x.setAttribute('aria-pressed', x === b);
    $('aim').value = by[mode];
    if (pic) run();
  };
}
for (const b of document.querySelectorAll('[data-zoom]')) {
  b.onclick = () => {
    zoom = b.dataset.zoom === 'fit' ? 'fit' : Number(b.dataset.zoom);
    for (const x of document.querySelectorAll('[data-zoom]')) x.setAttribute('aria-pressed', x === b);
    if (pic) layout();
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
  if (d && pic) { at = Math.min(100, Math.max(0, at + d)); layout(); e.preventDefault(); }
};
addEventListener('paste', (e) => { own([...e.clipboardData.files].find((f) => f.type.startsWith('image/'))); });
addEventListener('resize', () => { if (pic) layout(); });

const list = await (await fetch('site.json')).json(); // {version, samples}
$('ver').textContent = list.version;
list.samples.forEach((s, i) => {
  const b = document.createElement('button');
  const name = s.replace(/\.png$/, '');
  b.title = name;
  b.append(Object.assign(new Image(), { src: `samples/${s}`, alt: name }));
  b.onclick = () => sample(s, b);
  $('samples').append(b);
  if (i === 0) sample(s, b);
});
