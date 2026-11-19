#!/usr/bin/env python3
"""Charts of cmd/laddercurves' CSV as SVG files (no dependencies).

    python3 scripts/ladder-charts.py curves.csv docs/charts

Writes rd-psnr.svg, rd-ssim.svg, size-q.svg, encode-q.svg and decode-q.svg.
"""
import csv
import math
import sys

SRC, OUT = sys.argv[1], sys.argv[2]
rows = list(csv.DictReader(open(SRC)))
ORDER = ["Babe classic + Say", "Babe smooth", "JPEG"]
COL = {"Babe classic + Say": "#2a78d6", "Babe smooth": "#1baf7a", "JPEG": "#eda100"}
MARK = {"Babe classic + Say": "circle", "Babe smooth": "triangle", "JPEG": "diamond"}
DATA = {c: [r for r in rows if r["codec"] == c] for c in ORDER}
FONT = 'font-family="-apple-system, Segoe UI, Helvetica, Arial, sans-serif"'
INK, INK2, INK3, GRID, SURF = "#1f2328", "#4b5563", "#6b7280", "#e5e7eb", "#ffffff"
LOSSLESS = 99  # laddercurves' PSNR of an exact picture


def marker(kind, x, y, c, r=4.5):
    if kind == "circle":
        return f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r}" fill="{c}" stroke="{SURF}" stroke-width="1.5"/>'
    if kind == "triangle":
        return (f'<polygon points="{x:.1f},{y-r-1:.1f} {x+r+0.5:.1f},{y+r:.1f} {x-r-0.5:.1f},{y+r:.1f}" '
                f'fill="{c}" stroke="{SURF}" stroke-width="1.5"/>')
    return (f'<polygon points="{x:.1f},{y-r-1:.1f} {x+r+1:.1f},{y:.1f} {x:.1f},{y+r+1:.1f} {x-r-1:.1f},{y:.1f}" '
            f'fill="{c}" stroke="{SURF}" stroke-width="1.5"/>')


def chart(name, title, sub, fx, fy, xlog, ylog, xr, yr, xticks, yticks, xlabel, ylabel):
    W, H, L, R, T, B = 960, 600, 84, 170, 116, 72

    def sx(v):
        a, b = xr
        if xlog:
            v, a, b = math.log10(v), math.log10(a), math.log10(b)
        return L + (v - a) / (b - a) * (W - L - R)

    def sy(v):
        a, b = yr
        if ylog:
            v, a, b = math.log10(v), math.log10(a), math.log10(b)
        return T + (b - v) / (b - a) * (H - T - B)

    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
         f'<rect width="{W}" height="{H}" fill="{SURF}"/>',
         f'<text x="{L}" y="36" {FONT} font-size="20" font-weight="600" fill="{INK}">{title}</text>',
         f'<text x="{L}" y="60" {FONT} font-size="13" fill="{INK2}">{sub}</text>']
    lx = L
    for c in ORDER:
        o.append(f'<line x1="{lx}" y1="88" x2="{lx+24}" y2="88" stroke="{COL[c]}" stroke-width="2"/>')
        o.append(marker(MARK[c], lx + 12, 88, COL[c]))
        o.append(f'<text x="{lx+32}" y="92" {FONT} font-size="13" fill="{INK2}">{c}</text>')
        lx += 32 + 7 * len(c) + 28
    yticks = [t for t in yticks if yr[0] <= t[0] <= yr[1]]
    xticks = [t for t in xticks if xr[0] <= t[0] <= xr[1]]
    for v, lab in yticks:
        y = sy(v)
        o.append(f'<line x1="{L}" y1="{y:.1f}" x2="{W-R}" y2="{y:.1f}" stroke="{GRID}" stroke-width="1"/>')
        o.append(f'<text x="{L-10}" y="{y+4:.1f}" {FONT} font-size="12" fill="{INK3}" text-anchor="end">{lab}</text>')
    for v, lab in xticks:
        x = sx(v)
        o.append(f'<line x1="{x:.1f}" y1="{T}" x2="{x:.1f}" y2="{H-B}" stroke="{GRID}" stroke-width="1"/>')
        o.append(f'<text x="{x:.1f}" y="{H-B+20}" {FONT} font-size="12" fill="{INK3}" text-anchor="middle">{lab}</text>')
    o.append(f'<text x="{(L+W-R)/2:.1f}" y="{H-22}" {FONT} font-size="13" fill="{INK2}" text-anchor="middle">{xlabel}</text>')
    o.append(f'<text x="20" y="{(T+H-B)/2:.1f}" {FONT} font-size="13" fill="{INK2}" text-anchor="middle" '
             f'transform="rotate(-90 20 {(T+H-B)/2:.1f})">{ylabel}</text>')
    ends = []
    for c in ORDER:
        rs = [r for r in DATA[c] if xr[0] <= fx(r) <= xr[1] and yr[0] <= fy(r) <= yr[1]]
        if not rs:
            continue
        pts = [(sx(fx(r)), sy(fy(r))) for r in rs]
        o.append(f'<polyline points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in pts)}" fill="none" '
                 f'stroke="{COL[c]}" stroke-width="2" stroke-linejoin="round"/>')
        for r, (x, y) in zip(rs, pts):
            if int(r["q"]) % 10 == 0:
                o.append(marker(MARK[c], x, y, COL[c]))
        ends.append([pts[-1][1], c])
    ends.sort()
    for i in range(1, len(ends)):
        ends[i][0] = max(ends[i][0], ends[i-1][0] + 16)
    for y, c in ends:
        o.append(f'<text x="{W-R+12}" y="{y+4:.1f}" {FONT} font-size="13" fill="{INK2}">{c}</text>')
    o.append('</svg>')
    open(f"{OUT}/{name}.svg", "w").write("\n".join(o) + "\n")


def size_label(v):
    return f"{v/1000:g} KB" if v >= 1000 else f"{v:g} B"


Q = lambda r: int(r["q"])
BYTES = lambda r: float(r["bytes"])
SIZE_T = [(v, size_label(v)) for v in (200, 500, 1000, 2000, 5000, 10000, 20000, 50000, 100000)]
Q_T = [(v, f"q{v}") for v in range(0, 101, 10)]
TIME_T = [(v, f"{v:g}") for v in (0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10)]
SUB = "352×288 camera frames (4:2:0), mean of the frames, luma against the frame in RGB."
lo = min(BYTES(r) for r in rows) * 0.8
hi = max(BYTES(r) for r in rows) * 1.25
chart("rd-psnr", "Quality by size: PSNR (higher and further left is better)",
      SUB + " Lossless at the top (∞).",
      BYTES, lambda r: min(80.0, float(r["psnr"])) if float(r["psnr"]) < LOSSLESS else 80.0,
      True, False, (lo, hi), (20, 80), SIZE_T, [(v, str(v)) for v in range(20, 71, 10)] + [(80, "∞")],
      "frame size (log scale, 1 KB = 1000 bytes)", "PSNR, dB")
chart("rd-ssim", "Quality by size: SSIM (higher and further left is better)", SUB,
      BYTES, lambda r: float(r["ssim"]), True, False, (lo, hi), (0.7, 1.0), SIZE_T,
      [(v / 100, f"{v/100:.2f}") for v in range(70, 101, 5)],
      "frame size (log scale, 1 KB = 1000 bytes)", "SSIM")
chart("size-q", "Frame size by quality", SUB,
      Q, BYTES, False, True, (0, 100), (lo, hi), Q_T, SIZE_T,
      "quality q", "frame size (log scale)")
tmin = min(min(float(r["enc_ms"]), float(r["dec_ms"])) for r in rows) * 0.8
tmax = max(max(float(r["enc_ms"]), float(r["dec_ms"])) for r in rows) * 1.25
TT = [t for t in TIME_T if tmin <= t[0] <= tmax]
TSUB = "Milliseconds a 352×288 frame, the best of the runs, log scale. Lower is faster."
chart("encode-q", "Encoding time by quality", TSUB,
      Q, lambda r: float(r["enc_ms"]), False, True, (0, 100), (tmin, tmax), Q_T, TT, "quality q", "ms per frame")
chart("decode-q", "Decoding time by quality", TSUB,
      Q, lambda r: float(r["dec_ms"]), False, True, (0, 100), (tmin, tmax), Q_T, TT, "quality q", "ms per frame")
