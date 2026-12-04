// One video codec in a worker, as a call would run it: frames come in at the
// camera's pace, {frame: {rgba, w, h, t}, by, target}; each is coded at once
// (or left: the codec still busy), decoded as the other side would, and
// answered {shown, bytes, q, psnr, ssim, enc, dec}: the picture on the other
// side then against this frame. by "rate": target bytes a second; by "psnr": a
// quality held near target dB by the codec's own setting.
const name = self.name;
let codec; // a promise of {frame(p) -> {bytes, rgba?, q, enc, dec}, reset()}
let busy = false;
let gen = 0; // a new stream: settings or source changed

const webcodecs = {
  h264: { codec: 'avc1.42e01f', avc: { format: 'annexb' }, qmax: 51, key: 'avc' },
  vp8: { codec: 'vp8', qmax: 0 },
  vp9: { codec: 'vp09.00.10.08', qmax: 63, key: 'vp9' },
  av1: { codec: 'av01.0.04M.08', qmax: 63, key: 'av1' },
};

// held is a quality steered to a target PSNR: up when below, down when above,
// by a step that halves on each turn (from max, the codec's best, to 0).
function held(lo, hi, start) {
  let q = start, step = 8, dir = 0;
  return {
    get q() { return Math.round(q); },
    // pinned: frames in a row at the coarsest setting and still over the
    // target (this control cannot get the picture as low).
    pinned: 0,
    seen(psnr, target) {
      this.pinned = q <= lo && psnr > target + 0.5 ? this.pinned + 1 : 0;
      const d = psnr < target ? 1 : -1;
      if (dir && d !== dir) step = Math.max(1, step / 2);
      else if (dir === d) step = Math.min(8, step * 1.25);
      dir = d;
      q = Math.min(hi, Math.max(lo, q + d * step));
    },
  };
}

async function babe(split) {
  await import('./vendor/wasm_exec.js');
  const go = new Go();
  const ready = new Promise((r) => { self.babeReady = r; });
  const src = await fetch('babe.wasm');
  if (!src.ok) throw new Error(`babe.wasm: ${src.status}`);
  const { instance } = await WebAssembly.instantiate(await src.arrayBuffer(), go.importObject);
  go.run(instance);
  await ready;
  let net = 0, id = babeVideoOpen(split, net), q = held(0, 99, 20);
  return {
    reset(p) { babeVideoClose(id); net = p.net || 0; id = babeVideoOpen(split, net); q = held(0, 99, 20); },
    async frame(p) {
      if ((p.net || 0) !== net) this.reset(p);
      const byRate = p.by === 'rate';
      const r = babeVideoFrame(id, p.frame.rgba, p.frame.w, p.frame.h, byRate ? 0 : q.q, byRate ? p.target : 0);
      if (r.error) throw new Error(r.error);
      return { bytes: r.bytes, rgba: r.rgba, q: `q${r.q}`, enc: r.enc, dec: r.bytes ? r.dec : undefined, steer: q, status: r.status, frozen: r.frozen };
    },
  };
}

// supported says whether this browser codes so (an unknown setting: no, not
// a throw).
async function supported(cfg) {
  try { return (await VideoEncoder.isConfigSupported(cfg)).supported; } catch { return false; }
}

// web is a browser codec (WebCodecs). Without a path each frame is answered
// when it comes back decoded. Through a path (p.net, netpath.js) as WebRTC
// sends it: each frame a datagram; the receiver decodes in order (a missing
// one waited for 80 ms), a loss freezes its picture till a keyframe, which it
// asks for (again every 300 ms while frozen) over the way back; the sender's
// bitrate kept under the link's (85%: the congestion control's job, here told
// the link). Each frame is answered at once with the receiver's picture then.
async function web(c) {
  if (!self.VideoEncoder) throw new Error('no WebCodecs in this browser');
  const { Path } = await import('./netpath.js');
  let enc, dec, cfg, pending = new Map(), out = new Map(), err = null; // by timestamp: the frames on the way
  let q = held(0, c.qmax, Math.round(c.qmax * 0.6)); // here the quantizer: lower is better
  let n = 0;
  // byRate: at the same PSNR without a quantizer (or through a path), the
  // bitrate steered instead: 8 kbit/s times 2^(k/4), k 0-48.
  let byRate = false;
  const kbit = (k) => Math.round(8000 * 2 ** (k / 4));
  let rq = held(0, 48, 16);
  // A browser may take the quantizer mode yet not reach a low picture by it
  // (Chrome 158: AV1 and VP9 at QP 63 still some 2 KB a frame, H.264 at QP 51
  // 0.2 KB) or not follow it: the bitrate steered instead once the quantizer
  // sits at its coarsest over the target, or the sizes do not follow QP.
  // H.264 stays on its quantizer: by bitrate Chrome drops its frames (5 of 60
  // at 20 kbit/s).
  let probe = [], deaf = false;
  const canvas = new OffscreenCanvas(16, 16);
  const g = canvas.getContext('2d', { willReadFrequently: true });
  // The path and its call (net > 0).
  let net = 0, path = null, call = null;
  const newCall = () => ({
    seq: 0, sentBytes: 0, keyReq: false, lastKey: -1e9, // the sender
    rx: [], next: 0, broken: false, askedAt: -1e9, pic: null, picNew: false, shownAt: undefined, // the receiver
    sent: 0, lost: 0, asks: 0, frozen: 0, encMs: undefined, decMs: undefined,
  });
  const open = async (p) => {
    let quant = p.by === 'psnr' && !net && !deaf;
    const base = { codec: c.codec, width: p.frame.w, height: p.frame.h, framerate: p.fps, latencyMode: 'realtime', ...(c.avc ? { avc: c.avc } : {}) };
    byRate = false;
    cfg = { ...base, bitrateMode: 'quantizer' };
    if (!quant || !c.qmax || !(await supported(cfg))) {
      byRate = p.by === 'psnr';
      quant = false;
      cfg = { ...base, bitrateMode: byRate ? 'variable' : 'constant', bitrate: byRate ? kbit(rq.q) : Math.max(8000, p.target * 8) };
      if (!(await supported(cfg))) {
        cfg.bitrateMode = undefined; // the browser's own
        if (!(await supported(cfg))) throw new Error('not in this browser');
      }
    }
    dec = new VideoDecoder({
      output: (vf) => {
        if (canvas.width !== vf.displayWidth || canvas.height !== vf.displayHeight) { canvas.width = vf.displayWidth; canvas.height = vf.displayHeight; }
        g.drawImage(vf, 0, 0);
        const ts = vf.timestamp;
        vf.close();
        const rgba = g.getImageData(0, 0, canvas.width, canvas.height).data;
        if (call) {
          const t = call.decAt.get(ts);
          call.decAt.delete(ts);
          if (t !== undefined) call.decMs = performance.now() - t;
          call.pic = rgba; call.picNew = true;
          call.shownAt = ts / 1000;
          return;
        }
        const w = out.get(ts);
        out.delete(ts);
        if (!w) return;
        w.dec = performance.now() - w.t1;
        w.done(rgba);
      },
      error: (e) => { err = e; },
    });
    enc = new VideoEncoder({
      output: (chunk, meta) => {
        if (call) { sendChunk(chunk, meta); return; }
        const w = pending.get(chunk.timestamp);
        pending.delete(chunk.timestamp);
        if (!w) return;
        if (meta && meta.decoderConfig) dec.configure(meta.decoderConfig);
        else if (dec.state !== 'configured') dec.configure({ codec: c.codec, codedWidth: cfg.width, codedHeight: cfg.height });
        w.bytes = chunk.byteLength;
        w.enc = performance.now() - w.t0;
        w.t1 = performance.now();
        out.set(chunk.timestamp, w);
        dec.decode(chunk);
      },
      error: (e) => { err = e; },
    });
    enc.configure(cfg);
    n = 0;
  };
  // sendChunk puts a coded frame on the path (net).
  const sendChunk = (chunk, meta) => {
    const t0 = call.encAt.get(chunk.timestamp);
    call.encAt.delete(chunk.timestamp);
    if (t0 !== undefined) call.encMs = performance.now() - t0;
    const data = new Uint8Array(chunk.byteLength);
    chunk.copyTo(data);
    const d = { seq: call.seq++, type: chunk.type, ts: chunk.timestamp, data, config: meta && meta.decoderConfig };
    call.sentBytes += data.length;
    call.sent++;
    const now = path.now();
    const at = path.send(now, data.length + 5);
    if (at === null) { call.lost++; return; }
    const mine = call;
    setTimeout(() => { if (call === mine) { d.at = path.now(); call.rx.push(d); receive(); } }, at - now);
  };
  // receive decodes in order what arrived (a missing one waited for 80 ms);
  // a gap freezes the picture till a keyframe.
  const receive = () => {
    const now = path.now();
    call.rx.sort((a, b) => a.seq - b.seq);
    while (call.rx.length) {
      const d = call.rx[0];
      if (d.seq < call.next) { call.rx.shift(); continue; }
      if (d.seq > call.next && now - d.at < 80) { setTimeout(() => call && receive(), 85); break; }
      call.rx.shift();
      const key = d.type === 'key';
      if (d.seq !== call.next && !key) call.broken = true;
      call.next = d.seq + 1;
      if (key) call.broken = false;
      if (call.broken) { call.frozen++; continue; }
      try {
        if (d.config) dec.configure(d.config);
        else if (dec.state !== 'configured') dec.configure({ codec: c.codec, codedWidth: cfg.width, codedHeight: cfg.height });
        call.decAt.set(d.ts, performance.now());
        dec.decode(new EncodedVideoChunk({ type: d.type, timestamp: d.ts, data: d.data }));
      } catch { call.broken = true; }
    }
    if (call.broken && now - call.askedAt >= 300) {
      call.askedAt = now;
      call.asks++;
      const at = path.back(now);
      const mine = call;
      if (at !== null) setTimeout(() => { if (call === mine) call.keyReq = true; }, at - now);
    }
  };
  const close = () => {
    // The frames on the way answered as not sent: else the worker waits on
    // them for ever.
    for (const w of [...pending.values(), ...out.values()]) w.cancel();
    for (const x of [enc, dec]) { try { if (x && x.state !== 'closed') x.close(); } catch { /* closed */ } }
    enc = dec = null; pending = new Map(); out = new Map();
  };
  return {
    reset(p) {
      close();
      q = held(0, c.qmax, Math.round(c.qmax * 0.6)); rq = held(0, 48, 16);
      probe = [];
      net = (p && p.net) || 0;
      path = net ? new Path(net) : null;
      call = net ? { ...newCall(), encAt: new Map(), decAt: new Map() } : null;
    },
    get net() { return call !== null; },
    // full: the encoder holds frames enough: this one is missed.
    full() { return enc && enc.encodeQueueSize + pending.size > 6; },
    // frame hands p's frame to the encoder at once (hardware encoders answer
    // a few frames late): without a path answered by report(p, result) when
    // decoded; through one the receiver's picture now is returned.
    async frame(p, report) {
      if ((p.net || 0) !== net) this.reset(p);
      if (err) { const e = err; err = null; close(); throw e; }
      const psnrMode = p.by === 'psnr';
      if (!enc || cfg.width !== p.frame.w || cfg.height !== p.frame.h || (cfg.bitrateMode === 'quantizer' || byRate) !== psnrMode) { close(); await open(p); }
      if (cfg.bitrateMode === 'quantizer' && q.pinned >= 15) {
        deaf = true;
        close();
        await open(p);
      }
      if (cfg.bitrateMode === 'quantizer' && probe.length >= 40) {
        // Deaf: QP across 16 steps or more, the frames' sizes within 25%.
        const qs = probe.map((x) => x.qp);
        const lo = Math.min(...qs), hi = Math.max(...qs);
        const mean = (f) => { const v = probe.filter(f).map((x) => x.bytes); return v.reduce((a, b) => a + b, 0) / v.length; };
        if (hi - lo >= 16 && mean((x) => x.qp <= lo + 4) < 1.25 * mean((x) => x.qp >= hi - 4)) {
          deaf = true;
          close();
          await open(p);
        }
        if (probe.length > 120) probe = probe.slice(-60);
      }
      const quant = cfg.bitrateMode === 'quantizer';
      let want = byRate ? kbit(rq.q) : quant ? undefined : Math.max(8000, p.target * 8);
      if (call && want !== undefined) {
        const link = path.state(path.now()).rate;
        if (link) want = Math.min(want, Math.round(link * 1000 * 0.85));
      }
      if (want !== undefined && cfg.bitrate !== want) { cfg.bitrate = want; enc.configure(cfg); }
      const vf = new VideoFrame(p.frame.rgba, {
        format: 'RGBA', codedWidth: p.frame.w, codedHeight: p.frame.h, timestamp: Math.round(p.frame.t * 1000),
      });
      let key = n++ % 300 === 0;
      if (call && call.keyReq && path.now() - call.lastKey >= 250) { key = true; call.keyReq = false; call.lastKey = path.now(); }
      const opts = { keyFrame: key };
      if (quant) opts[c.key] = { quantizer: c.qmax - q.q };
      const ts = vf.timestamp;
      const qp = c.qmax - q.q;
      const setting = quant ? `QP ${qp}` : byRate ? `${Math.round(want / 1000)} kbit/s${deaf ? ' (by bitrate: QP does not reach)' : ''}` : '';
      if (call) {
        call.encAt.set(ts, performance.now());
        try { enc.encode(vf, opts); } finally { vf.close(); }
        const bytes = call.sentBytes;
        call.sentBytes = 0;
        const rgba = call.picNew ? call.pic : null;
        call.picNew = false;
        const behind = call.shownAt === undefined ? undefined : p.frame.t - call.shownAt;
        const status = `${path.line(behind)} · packets ${call.sent}, lost ${call.lost}, keyframes asked ${call.asks}, frames frozen ${call.frozen}`;
        return { bytes, rgba, q: setting, enc: call.encMs, dec: call.decMs, steer: byRate ? rq : q, status, frozen: call.broken };
      }
      let answered = false;
      const w = {
        t0: performance.now(),
        done: (rgba) => {
          if (answered) return;
          answered = true;
          if (quant && !key && w.bytes) probe.push({ qp, bytes: w.bytes });
          report(p, { bytes: w.bytes, rgba, q: setting, enc: w.enc, dec: w.dec, steer: byRate ? rq : q });
        },
        cancel: () => { if (!answered) { answered = true; report(p, { bytes: 0, steer: byRate ? rq : q }); } },
      };
      pending.set(ts, w);
      try { enc.encode(vf, opts); } catch (e) { pending.delete(ts); vf.close(); throw e; }
      vf.close();
      // A frame the encoder dropped (its rate control) answers nothing: after
      // two seconds it is told as not sent.
      // It pushes the steering up: a frame not sent is the worst picture (a
      // slideshow at a low bitrate otherwise held the target's PSNR).
      setTimeout(() => {
        if (pending.get(ts) === w || out.get(ts) === w) {
          pending.delete(ts); out.delete(ts);
          if (p.by === 'psnr') (byRate ? rq : q).seen(-Infinity, p.target);
          w.cancel();
        }
      }, 2000);
      return null;
    },
  };
}

function psnr(a, b) {
  let sum = 0;
  for (let i = 0; i < a.length; i += 4) {
    for (let c = 0; c < 3; c++) { const d = a[i + c] - b[i + c]; sum += d * d; }
  }
  return sum === 0 ? 99 : 10 * Math.log10((255 * 255 * 3 * (a.length / 4)) / sum);
}

// ssim is the mean over luma's 8x8 windows, 4 pixels apart (as the pictures'
// page).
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

let shown = null; // the other side's picture now

// answer tells the page what p's frame came to: the picture the other side
// shows then against it.
function answer(p, r) {
  if (p.gen !== gen) return;
  if (r.rgba) shown = new Uint8ClampedArray(r.rgba);
  const m = shown ? { psnr: psnr(p.frame.rgba, shown), ssim: ssim(p.frame.rgba, shown, p.frame.w, p.frame.h) } : {};
  if (p.by === 'psnr' && r.bytes && m.psnr) r.steer.seen(m.psnr, p.target);
  const pic = r.rgba ? new Uint8ClampedArray(shown) : null;
  postMessage({ gen: p.gen, result: !!r.late, t: p.frame.t, bytes: r.bytes, q: r.q, enc: r.enc, dec: r.dec, status: r.status, frozen: r.frozen, ...m, rgba: pic }, pic ? [pic.buffer] : []);
}

onmessage = async ({ data: p }) => {
  if (p.reset) {
    gen = p.gen; shown = null;
    if (codec) { try { (await codec).reset(p); } catch { codec = null; } }
    return;
  }
  if (busy || p.gen !== gen) { postMessage({ gen: p.gen, skipped: true }); return; }
  busy = true;
  try {
    const isBabe = name === 'split' || name === 'block';
    codec ||= isBabe ? babe(name === 'split') : web(webcodecs[name]);
    const c = await codec;
    if (isBabe) answer(p, await c.frame(p));
    else if (c.full()) postMessage({ gen: p.gen, skipped: true });
    else {
      const r = await c.frame(p, (p2, r2) => answer(p2, { ...r2, late: true }));
      if (r) answer(p, r); // through a path: the receiver's picture now
      else postMessage({ gen: p.gen, taken: true }); // its picture when it comes back
    }
  } catch (e) {
    postMessage({ gen: p.gen, error: String((e && e.message) || e) });
  } finally {
    busy = false;
  }
};
