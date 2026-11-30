// One codec in a worker: {job, rgba, w, h, by, target} -> by "size", the largest
// quality whose file fits target bytes, by "psnr" or "ssim", the smallest whose
// picture is as good as target; decoded and measured; then {job, time: true} -> the
// best of 5 encodings and of 5 decodings of that file, the codec warm.
const name = self.name;
let codec; // a promise of {encode(q) -> Uint8Array, decode(file) -> {data}}
let job = 0;
let last; // what was answered: {p, q, file}

const jsq = {
  jpeg: { enc: 'mozjpeg_enc', dec: 'mozjpeg_dec', dir: 'jpeg', decode: (m, f) => m.decode(f, false) },
  webp: { enc: 'webp_enc', dec: 'webp_dec', dir: 'webp', decode: (m, f) => m.decode(f) },
  avif: { enc: 'avif_enc', dec: 'avif_dec', dir: 'avif', decode: (m, f) => m.decode(f, 8) },
  jxl: { enc: 'jxl_enc', dec: 'jxl_dec', dir: 'jxl', decode: (m, f) => m.decode(f) },
};
const babeModes = { block: 0, split: 1, text: 2 };

async function load() {
  if (name in babeModes) {
    await import('./vendor/wasm_exec.js');
    const go = new Go();
    const ready = new Promise((r) => { self.babeReady = r; });
    const src = await fetch('babe.wasm');
    if (!src.ok) throw new Error(`babe.wasm: ${src.status}`);
    const { instance } = await WebAssembly.instantiate(await src.arrayBuffer(), go.importObject);
    go.run(instance);
    await ready;
    const check = (r) => { if (r.error) throw new Error(r.error); return r; };
    return {
      encode: (p, q) => check(babeEncode(p.rgba, p.w, p.h, babeModes[name], q)).data,
      decode: (f) => check(babeDecode(f)).data,
    };
  }
  const c = jsq[name];
  const base = `./vendor/${c.dir}/`;
  const [enc, dec, meta] = await Promise.all([
    import(`${base}codec/enc/${c.enc}.js`), import(`${base}codec/dec/${c.dec}.js`), import(`${base}meta.js`),
  ]);
  const [e, d] = await Promise.all([enc.default({ noInitialRun: true }), dec.default({ noInitialRun: true })]);
  return {
    encode: (p, q) => {
      const out = e.encode(p.rgba, p.w, p.h, { ...meta.defaultOptions, quality: q });
      if (!out) throw new Error('not encoded');
      return new Uint8Array(out); // a copy: the module's memory is reused
    },
    decode: (f) => {
      const im = c.decode(d, f);
      if (!im) throw new Error('not decoded');
      return im.data;
    },
  };
}

function psnr(a, b) {
  let sum = 0;
  for (let i = 0; i < a.length; i += 4) {
    for (let c = 0; c < 3; c++) { const d = a[i + c] - b[i + c]; sum += d * d; }
  }
  return sum === 0 ? Infinity : 10 * Math.log10((255 * 255 * 3 * (a.length / 4)) / sum);
}

// ssim is the mean over luma's 8x8 windows, 4 pixels apart.
function ssim(a, b, w, h) {
  const luma = (p) => {
    const y = new Float32Array(w * h);
    for (let i = 0; i < y.length; i++) y[i] = 0.299 * p[4 * i] + 0.587 * p[4 * i + 1] + 0.114 * p[4 * i + 2];
    return y;
  };
  const x = luma(a), y = luma(b);
  let sum = 0, n = 0;
  for (let y0 = 0; y0 + 8 <= h; y0 += 4) {
    for (let x0 = 0; x0 + 8 <= w; x0 += 4) {
      let sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
      for (let j = 0; j < 8; j++) {
        for (let i = (y0 + j) * w + x0, e = i + 8; i < e; i++) {
          sx += x[i]; sy += y[i]; sxx += x[i] * x[i]; syy += y[i] * y[i]; sxy += x[i] * y[i];
        }
      }
      const mx = sx / 64, my = sy / 64;
      const vx = sxx / 64 - mx * mx, vy = syy / 64 - my * my, cov = sxy / 64 - mx * my;
      sum += ((2 * mx * my + 6.5025) * (2 * cov + 58.5225)) / ((mx * mx + my * my + 6.5025) * (vx + vy + 58.5225));
      n++;
    }
  }
  return n ? sum / n : NaN;
}

const pause = () => new Promise((r) => setTimeout(r));

onmessage = async ({ data: p }) => {
  job = p.job;
  if (p.time) { time(p.job); return; }
  if (!p.rgba) return; // a cancel
  const mine = p.job;
  try {
    codec ||= load();
    const c = await codec;
    // try1 codes at q: whether it is enough. By size: the file fits; by psnr or
    // ssim: the decoded picture is as good. The best is the one nearest the
    // target on the right side, else over is the nearest on the wrong one.
    const bySize = p.by === 'size';
    let best = null, over = null;
    const try1 = async (q) => {
      await pause();
      if (job !== mine) return null;
      const file = c.encode(p, q);
      let ok = file.length <= p.target;
      if (!bySize) {
        const out = c.decode(file);
        ok = (p.by === 'psnr' ? psnr(p.rgba, out) : ssim(p.rgba, out, p.w, p.h)) >= p.target;
      }
      if (ok) best = { q, file };
      else if (!over || (bySize ? q < over.q : q > over.q)) over = { q, file };
      return ok;
    };
    let lo = 0, hi = 100;
    while (lo <= hi) {
      const q = (lo + hi) >> 1;
      const ok = await try1(q);
      if (ok === null) return;
      if (ok === bySize) lo = q + 1; else hi = q - 1;
    }
    // WebP and JPEG XL take fractions of a quality: three halvings more.
    for (let step = 0.5; best && (name === 'webp' || name === 'jxl') && step > 0.1; step /= 2) {
      const q = bySize ? best.q + step : best.q - step;
      if (q < 0 || q > 100) break;
      if (await try1(q) === null) return;
    }
    const got = best || over;
    if (job !== mine) return;
    last = { p, q: got.q, file: got.file };
    const px = c.decode(got.file);
    const out = new Uint8ClampedArray(px); // a copy
    if (out.length !== p.rgba.length) throw new Error('another size decoded');
    postMessage({
      job: mine, q: got.q, fits: !!best, bytes: got.file.length,
      psnr: psnr(p.rgba, out), ssim: ssim(p.rgba, out, p.w, p.h), rgba: out, file: got.file,
    }, [out.buffer]);
  } catch (e) {
    if (job === mine) postMessage({ job: mine, error: String((e && e.message) || e) });
  }
};

async function best(mine, f) {
  let ms = Infinity;
  for (let i = 0; i < 5; i++) {
    await pause();
    if (job !== mine) return null;
    const t = performance.now();
    f();
    ms = Math.min(ms, performance.now() - t);
  }
  return ms;
}

async function time(mine) {
  try {
    const c = await codec;
    const enc = await best(mine, () => c.encode(last.p, last.q));
    const dec = enc === null ? null : await best(mine, () => c.decode(last.file));
    if (dec !== null) postMessage({ job: mine, enc, dec });
  } catch (e) {
    if (job === mine) postMessage({ job: mine, enc: NaN, dec: NaN });
  }
}
