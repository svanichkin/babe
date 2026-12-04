#!/usr/bin/env python3
"""Charts of cmd/laddercurves' or cmd/videocurves' CSV as SVG files (no
dependencies).

    python3 scripts/ladder-charts.py curves.csv docs/charts [-what TEXT] [-size WxH]
    python3 scripts/ladder-charts.py video.csv docs/charts/video -video [-what TEXT]

Pictures: rd-psnr.svg, rd-ssim.svg, size-q.svg, encode-q.svg,
decode-q.svg, encode-size.svg and decode-size.svg; -what names the pictures (default "camera frames"), -size
their size (default 352×288). Video (-video): rd-psnr.svg and rd-ssim.svg
by kbit/s at 30 frames a second, encode.svg and decode.svg (ms a frame by
kbit/s).
"""
import csv
import math
import sys

args = sys.argv[1:]
SRC, OUT = args[0], args[1]
VIDEO = "-video" in args


def opt(name, default):
    return args[args.index(name) + 1] if name in args else default


SIZE = opt("-size", "352×288")
WHAT = opt("-what", "a recorded call, 300 frames" if VIDEO else "camera frames")
rows = list(csv.DictReader(open(SRC)))
ORDER = list(dict.fromkeys(r["codec"] for r in rows))
# Fixed hues by codec (the reference palette's slots), the rest in slot order.
FIXED = {"Babe block": "#2a78d6", "Babe text": "#6250d6", "Babe block video": "#2a78d6", "Babe split": "#1baf7a",
         "Babe split video": "#1baf7a", "JPEG": "#eda100", "x264": "#eda100", "x265": "#eb6834",
         "VP9": "#e87ba4", "Babe text video": "#6250d6", "AV1": "#e34948"}
SPARE = ["#e87ba4", "#008300", "#52514e"]
COL, MARK = {}, {}
SHAPES = ["circle", "triangle", "diamond", "square", "triangle-down", "cross", "ring"]
for i, c in enumerate(ORDER):
    COL[c] = FIXED.get(c) or SPARE[i % len(SPARE)]
    MARK[c] = SHAPES[i % len(SHAPES)]
DATA = {c: [r for r in rows if r["codec"] == c] for c in ORDER}
FONT = 'font-family="-apple-system, Segoe UI, Helvetica, Arial, sans-serif"'
INK, INK2, INK3, GRID, SURF = "#1f2328", "#4b5563", "#6b7280", "#e5e7eb", "#ffffff"
LOSSLESS = 99  # the tools' PSNR of an exact picture


def marker(kind, x, y, c, r=4.5):
    if kind == "circle":
        return f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r}" fill="{c}" stroke="{SURF}" stroke-width="1.5"/>'
    if kind == "triangle":
        return (f'<polygon points="{x:.1f},{y-r-1:.1f} {x+r+0.5:.1f},{y+r:.1f} {x-r-0.5:.1f},{y+r:.1f}" '
                f'fill="{c}" stroke="{SURF}" stroke-width="1.5"/>')
    if kind == "square":
        return (f'<rect x="{x-r+0.5:.1f}" y="{y-r+0.5:.1f}" width="{2*r-1:.1f}" height="{2*r-1:.1f}" '
                f'fill="{c}" stroke="{SURF}" stroke-width="1.5"/>')
    if kind == "triangle-down":
        return (f'<polygon points="{x:.1f},{y+r+1:.1f} {x+r+0.5:.1f},{y-r:.1f} {x-r-0.5:.1f},{y-r:.1f}" '
                f'fill="{c}" stroke="{SURF}" stroke-width="1.5"/>')
    if kind == "ring":
        return f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r-0.5}" fill="{SURF}" stroke="{c}" stroke-width="2.5"/>'
    if kind == "cross":
        return (f'<path d="M{x-r:.1f},{y-r:.1f}L{x+r:.1f},{y+r:.1f}M{x+r:.1f},{y-r:.1f}L{x-r:.1f},{y+r:.1f}" '
                f'stroke="{c}" stroke-width="3" stroke-linecap="round"/>')
    return (f'<polygon points="{x:.1f},{y-r-1:.1f} {x+r+1:.1f},{y:.1f} {x:.1f},{y+r+1:.1f} {x-r-1:.1f},{y:.1f}" '
            f'fill="{c}" stroke="{SURF}" stroke-width="1.5"/>')


def chart(name, title, sub, fx, fy, xlog, ylog, xr, yr, xticks, yticks, xlabel, ylabel):
    W, H, L, R, T, B = 960, 600, 84, 170, 116, 72
    # The legend's rows: a new one where an entry would pass the plot's
    # right edge; the plot starts below the last.
    legend, lx, ly = [], L, 88
    for c in ORDER:
        wd = 32 + 7 * len(c) + 22
        if lx > L and lx + wd - 22 > W - 20:
            lx, ly = L, ly + 24
        legend.append((c, lx, ly))
        lx += wd
    T += ly - 88
    H += ly - 88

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
    for c, lx, ly in legend:
        o.append(f'<line x1="{lx}" y1="{ly}" x2="{lx+24}" y2="{ly}" stroke="{COL[c]}" stroke-width="2"/>')
        o.append(marker(MARK[c], lx + 12, ly, COL[c]))
        o.append(f'<text x="{lx+32}" y="{ly+4}" {FONT} font-size="13" fill="{INK2}">{c}</text>')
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
PSNR = lambda r: min(80.0, float(r["psnr"])) if float(r["psnr"]) < LOSSLESS else 80.0
SSIM = lambda r: float(r["ssim"])
Q_T = [(v, f"q{v}") for v in range(0, 101, 10)]
TIME_T = [(v, f"{v:g}") for v in (0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50)]


def span(vals, lo_k=0.8, hi_k=1.25):
    return min(vals) * lo_k, max(vals) * hi_k


def ticks_in(ts, r):
    return [t for t in ts if r[0] <= t[0] <= r[1]]


if VIDEO:
    KBPS = lambda r: float(r["bytes"]) * 8 * 30 / 1000
    rate = span([KBPS(r) for r in rows if KBPS(r) > 0])
    RATE_T = [(v, f"{v:g}") for v in (2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000)]
    SUB = f"{WHAT[0].upper() + WHAT[1:]} of {SIZE} (4:2:0); luma of the frames shown against the camera's, mean of the frames."
    pmin = max(10, math.floor(min(PSNR(r) for r in rows) / 5) * 5)
    pmax = min(80, math.ceil(max(PSNR(r) for r in rows) / 5) * 5)
    smin = max(0.5, math.floor(min(SSIM(r) for r in rows) * 20) / 20)
    chart("rd-psnr", "Quality by bitrate: PSNR (higher and further left is better)", SUB,
          KBPS, PSNR, True, False, rate, (pmin, pmax), RATE_T, [(v, str(v)) for v in range(pmin, pmax + 1, 5)],
          "kbit/s at 30 frames a second (log scale)", "PSNR, dB")
    chart("rd-ssim", "Quality by bitrate: SSIM (higher and further left is better)", SUB,
          KBPS, SSIM, True, False, rate, (smin, 1.0), RATE_T,
          [(v / 100, f"{v/100:.2f}") for v in range(int(smin * 100), 101, 5)],
          "kbit/s at 30 frames a second (log scale)", "SSIM")
    t = span([float(r[k]) for r in rows for k in ("enc_ms", "dec_ms") if float(r[k]) > 0])
    TSUB = f"CPU milliseconds a {SIZE} frame in one thread, log scale; lower is faster (ffmpeg less its raw I/O)."
    chart("encode", "Encoding time by bitrate", TSUB, KBPS, lambda r: max(float(r["enc_ms"]), t[0]),
          True, True, rate, t, RATE_T, ticks_in(TIME_T, t), "kbit/s at 30 frames a second (log scale)", "ms per frame")
    chart("decode", "Decoding time by bitrate", TSUB, KBPS, lambda r: max(float(r["dec_ms"]), t[0]),
          True, True, rate, t, RATE_T, ticks_in(TIME_T, t), "kbit/s at 30 frames a second (log scale)", "ms per frame")
else:
    SIZE_T = [(v, size_label(v)) for v in (200, 500, 1000, 2000, 5000, 10000, 20000, 50000, 100000, 200000, 500000)]
    SUB = f"{SIZE} {WHAT} (4:2:0), mean of the pictures, luma against the picture in RGB."
    lo, hi = span([BYTES(r) for r in rows])
    chart("rd-psnr", "Quality by size: PSNR (higher and further left is better)",
          SUB + " Lossless at the top (∞).",
          BYTES, PSNR, True, False, (lo, hi), (20, 80), SIZE_T, [(v, str(v)) for v in range(20, 71, 10)] + [(80, "∞")],
          "picture size (log scale, 1 KB = 1000 bytes)", "PSNR, dB")
    chart("rd-ssim", "Quality by size: SSIM (higher and further left is better)", SUB,
          BYTES, SSIM, True, False, (lo, hi), (0.7, 1.0), SIZE_T,
          [(v / 100, f"{v/100:.2f}") for v in range(70, 101, 5)],
          "picture size (log scale, 1 KB = 1000 bytes)", "SSIM")
    chart("size-q", "Picture size by quality", SUB,
          Q, BYTES, False, True, (0, 100), (lo, hi), Q_T, SIZE_T,
          "quality q", "picture size (log scale)")
    t = span([float(r[k]) for r in rows for k in ("enc_ms", "dec_ms")])
    TSUB = f"Milliseconds a {SIZE} picture, the best of the runs, log scale. Lower is faster."
    chart("encode-q", "Encoding time by quality", TSUB,
          Q, lambda r: float(r["enc_ms"]), False, True, (0, 100), t, Q_T, ticks_in(TIME_T, t), "quality q", "ms per picture")
    chart("decode-q", "Decoding time by quality", TSUB,
          Q, lambda r: float(r["dec_ms"]), False, True, (0, 100), t, Q_T, ticks_in(TIME_T, t), "quality q", "ms per picture")
    # By size: the codecs' quality scales differ (q of WebP, AVIF, JPEG XL,
    # HEIC are not Babe's), their sizes do not.
    t = span([float(r[k]) for r in rows for k in ("enc_ms", "dec_ms") if float(r[k]) > 0])
    chart("encode-size", "Encoding time by size", TSUB,
          BYTES, lambda r: max(float(r["enc_ms"]), t[0]), True, True, (lo, hi), t, SIZE_T, ticks_in(TIME_T, t),
          "picture size (log scale, 1 KB = 1000 bytes)", "ms per picture")
    chart("decode-size", "Decoding time by size", TSUB,
          BYTES, lambda r: max(float(r["dec_ms"]), t[0]), True, True, (lo, hi), t, SIZE_T, ticks_in(TIME_T, t),
          "picture size (log scale, 1 KB = 1000 bytes)", "ms per picture")
