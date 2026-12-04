// The codec charts (charts.html) from CHART_DATA (charts-data.js, made by
// scripts/charts-data.py from the curves' CSV): per set, quality and the
// times by size, a codec shown or hidden by its box in every chart.
"use strict";

// Fixed hues by codec, Babe's in warm ones; readable on light and dark.
const HUES = {
  "Babe split": "#d1491f", "Babe split video": "#d1491f",
  "Babe fixed split": "#e88b1a",
  "Babe block": "#b0326e", "Babe block video": "#b0326e",
  "Babe text": "#8a5cd6", "Babe text video": "#8a5cd6",
  "JPEG": "#6b7a8f", "WebP": "#1f9e89", "AVIF": "#2a78d6", "JPEG XL": "#7cae2b", "HEIC": "#a3802a",
  "x264": "#6b7a8f", "x265": "#a3802a", "VP9": "#1f9e89", "AV1": "#2a78d6",
};
const SPARE = ["#5f6f52", "#9c5a3c", "#3f6b8a"];

const tip = document.getElementById("tip");

function hue(name, i) { return HUES[name] || SPARE[i % SPARE.length]; }

// niceLog are the 1-2-5 ticks of [lo, hi].
function niceLog(lo, hi) {
  const t = [];
  for (let e = Math.floor(Math.log10(lo)); e <= Math.ceil(Math.log10(hi)); e++) {
    for (const m of [1, 2, 5]) {
      const v = m * 10 ** e;
      if (v >= lo * 0.999 && v <= hi * 1.001) t.push(v);
    }
  }
  return t;
}
function niceLin(lo, hi, n) {
  const step0 = (hi - lo) / n, mag = 10 ** Math.floor(Math.log10(step0));
  const step = [1, 2, 5, 10].map(m => m * mag).find(s => s >= step0);
  const t = [];
  for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9; v += step) t.push(+v.toFixed(6));
  return t;
}
function fmt(v) {
  if (v >= 100) return v.toFixed(0);
  if (v >= 10) return v.toFixed(1).replace(/\.0$/, "");
  if (v >= 1) return v.toFixed(2).replace(/0$/, "").replace(/\.0$/, "");
  return String(+v.toPrecision(2));
}

// chart draws one chart: x and y are the points' accessors, logY a log
// axis for times.
function chart(set, spec, shown) {
  const W = 560, H = 340, L = 52, R = 12, T = 10, B = 40;
  const pts = [];
  for (const c of set.codecs) {
    if (!shown.has(c.name)) continue;
    for (const r of c.rows) {
      const x = spec.x(r), y = spec.y(r);
      if (x > 0 && isFinite(y) && (!spec.logY || y > 0)) pts.push([x, y]);
    }
  }
  const el = document.createElement("div");
  el.className = "chart";
  el.innerHTML = `<h3>${spec.title}</h3>`;
  const ns = "http://www.w3.org/2000/svg";
  const svg = document.createElementNS(ns, "svg");
  svg.setAttribute("viewBox", `0 0 ${W} ${H}`);
  svg.setAttribute("role", "img");
  svg.setAttribute("aria-label", spec.title);
  el.append(svg);
  if (!pts.length) return el;
  let [x0, x1] = [Math.min(...pts.map(p => p[0])), Math.max(...pts.map(p => p[0]))];
  let [y0, y1] = [Math.min(...pts.map(p => p[1])), Math.max(...pts.map(p => p[1]))];
  if (spec.logY) { y0 /= 1.15; y1 *= 1.15; } else { const pad = (y1 - y0) * 0.05 || 1; y0 -= pad; y1 += pad; }
  x0 /= 1.1; x1 *= 1.1;
  const sx = v => L + (Math.log(v) - Math.log(x0)) / (Math.log(x1) - Math.log(x0)) * (W - L - R);
  const sy = spec.logY
    ? v => T + (1 - (Math.log(v) - Math.log(y0)) / (Math.log(y1) - Math.log(y0))) * (H - T - B)
    : v => T + (1 - (v - y0) / (y1 - y0)) * (H - T - B);
  const add = (tag, attrs, parent = svg) => {
    const e = document.createElementNS(ns, tag);
    for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
    parent.append(e);
    return e;
  };
  for (const v of niceLog(x0, x1)) {
    add("line", { x1: sx(v), x2: sx(v), y1: T, y2: H - B, class: "grid" });
    add("text", { x: sx(v), y: H - B + 15, "text-anchor": "middle" }).textContent = fmt(v);
  }
  for (const v of spec.logY ? niceLog(y0, y1) : niceLin(y0, y1, 6)) {
    add("line", { x1: L, x2: W - R, y1: sy(v), y2: sy(v), class: "grid" });
    add("text", { x: L - 6, y: sy(v) + 4, "text-anchor": "end" }).textContent = fmt(v);
  }
  add("line", { x1: L, x2: W - R, y1: H - B, y2: H - B, class: "axis" });
  add("text", { x: (L + W - R) / 2, y: H - 6, "text-anchor": "middle" }).textContent = set.xLabel;
  add("text", { x: 12, y: (T + H - B) / 2, "text-anchor": "middle", transform: `rotate(-90 12 ${(T + H - B) / 2})` }).textContent = spec.yLabel;
  set.codecs.forEach((c, i) => {
    if (!shown.has(c.name)) return;
    const rows = c.rows.filter(r => spec.x(r) > 0 && isFinite(spec.y(r)) && (!spec.logY || spec.y(r) > 0))
      .sort((a, b) => spec.x(a) - spec.x(b));
    if (!rows.length) return;
    const col = hue(c.name, i);
    add("path", { d: rows.map((r, k) => `${k ? "L" : "M"}${sx(spec.x(r)).toFixed(1)},${sy(spec.y(r)).toFixed(1)}`).join(""), stroke: col, class: "series" });
    for (const r of rows) {
      const cx = sx(spec.x(r)), cy = sy(spec.y(r));
      if (rows.length <= 30 || r.q % 10 === 0) add("circle", { cx, cy, r: 3, fill: col });
      const hit = add("circle", { cx, cy, r: 9, class: "hit" });
      hit.addEventListener("pointerenter", e => {
        tip.hidden = false;
        tip.textContent = `${c.name} q${r.q}: ${set.xText(r)}, ${spec.text(r)}`;
        tip.style.left = `${e.clientX + 12}px`;
        tip.style.top = `${e.clientY + 12}px`;
      });
      hit.addEventListener("pointerleave", () => { tip.hidden = true; });
    }
  });
  return el;
}

function draw(id, set) {
  const legend = document.getElementById(`${id}-legend`);
  const box = document.getElementById(`${id}-charts`);
  document.getElementById(`${id}-note`).textContent = set.note;
  const key = `babe-charts-${id}`;
  let hidden = [];
  try { hidden = JSON.parse(localStorage.getItem(key) || "[]"); } catch { hidden = []; }
  const shown = new Set(set.codecs.map(c => c.name).filter(n => !hidden.includes(n)));
  const render = () => {
    box.replaceChildren(...set.charts.map(s => chart(set, s, shown)));
    try { localStorage.setItem(key, JSON.stringify(set.codecs.map(c => c.name).filter(n => !shown.has(n)))); } catch {}
  };
  set.codecs.forEach((c, i) => {
    const lab = document.createElement("label");
    const box = document.createElement("input");
    box.type = "checkbox";
    box.checked = shown.has(c.name);
    box.addEventListener("change", () => { box.checked ? shown.add(c.name) : shown.delete(c.name); render(); });
    const sw = document.createElement("span");
    sw.className = "swatch";
    sw.style.background = hue(c.name, i);
    lab.append(box, sw, document.createTextNode(c.name));
    legend.append(lab);
  });
  for (const [text, all] of [["All", true], ["None", false]]) {
    const b = document.createElement("button");
    b.type = "button";
    b.textContent = text;
    b.addEventListener("click", () => {
      set.codecs.forEach(c => all ? shown.add(c.name) : shown.delete(c.name));
      legend.querySelectorAll("input").forEach(i => { i.checked = all; });
      render();
    });
    legend.append(b);
  }
  render();
}

const D = window.CHART_DATA;
const photoPx = 768 * 512;
draw("photo", {
  codecs: D.photo, note: D.photoNote,
  xLabel: "bits a pixel", xText: r => `${(r.bytes * 8 / photoPx).toFixed(3)} bpp (${(r.bytes / 1024).toFixed(1)} KB)`,
  charts: [
    { title: "Quality by size: PSNR (luma)", yLabel: "dB", x: r => r.bytes * 8 / photoPx, y: r => r.psnr, text: r => `${r.psnr.toFixed(2)} dB` },
    { title: "Quality by size: SSIM (luma)", yLabel: "SSIM", x: r => r.bytes * 8 / photoPx, y: r => r.ssim, text: r => `SSIM ${r.ssim.toFixed(4)}` },
    { title: "Coding time by size", yLabel: "ms a picture", logY: true, x: r => r.bytes * 8 / photoPx, y: r => r.enc, text: r => `${r.enc.toFixed(2)} ms to code` },
    { title: "Decoding time by size", yLabel: "ms a picture", logY: true, x: r => r.bytes * 8 / photoPx, y: r => r.dec, text: r => `${r.dec.toFixed(2)} ms to decode` },
  ],
});
draw("video", {
  codecs: D.video, note: D.videoNote,
  xLabel: "kbit/s at 30 frames a second", xText: r => `${(r.bytes * 8 * 30 / 1000).toFixed(1)} kbit/s`,
  charts: [
    { title: "Quality by bitrate: PSNR (luma)", yLabel: "dB", x: r => r.bytes * 8 * 30 / 1000, y: r => r.psnr, text: r => `${r.psnr.toFixed(2)} dB` },
    { title: "Quality by bitrate: SSIM (luma)", yLabel: "SSIM", x: r => r.bytes * 8 * 30 / 1000, y: r => r.ssim, text: r => `SSIM ${r.ssim.toFixed(4)}` },
    { title: "Coding time by bitrate", yLabel: "ms a frame", logY: true, x: r => r.bytes * 8 * 30 / 1000, y: r => r.enc, text: r => `${r.enc.toFixed(3)} ms to code` },
    { title: "Decoding time by bitrate", yLabel: "ms a frame", logY: true, x: r => r.bytes * 8 * 30 / 1000, y: r => r.dec, text: r => `${r.dec.toFixed(3)} ms to decode` },
  ],
});
document.getElementById("foot").textContent = D.foot;
