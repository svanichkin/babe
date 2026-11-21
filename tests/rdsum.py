#!/usr/bin/env python3
"""rdsum.py CSV W H [BPP...]: from cmd/laddercurves' CSV (codec, q, bytes,
psnr, ssim, ...: means a frame of W x H), each codec's luma PSNR and SSIM at
the same bits a pixel (linear in log size between its two nearest qualities;
'-' outside its range), and the difference of the others from the first.
"""
import csv
import math
import sys


def at(points, x):
    """points: [(log size, value)] sorted by size; value at log size x."""
    for (x0, v0), (x1, v1) in zip(points, points[1:]):
        if x0 <= x <= x1:
            return v0 if x1 == x0 else v0 + (v1 - v0) * (x - x0) / (x1 - x0)
    return None


def main():
    path, w, h = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
    bpps = [float(b) for b in sys.argv[4:]] or [0.25, 0.32, 0.5, 0.75, 0.95, 1.25, 1.5, 2.0, 3.0]
    rows = {}
    for r in csv.DictReader(open(path)):
        rows.setdefault(r["codec"], []).append(r)
    chroma = all("cb_psnr" in r for rs in rows.values() for r in rs)
    curves = {}
    for c, rs in rows.items():
        pts = sorted((float(r["bytes"]), float(r["psnr"]), float(r["ssim"]),
                      (float(r["cb_psnr"]) + float(r["cr_psnr"])) / 2 if chroma else 0) for r in rs)
        ps, ss, cs = [], [], []
        for b, p, s, cc in pts:
            ps.append((math.log(b), p))
            ss.append((math.log(b), s))
            cs.append((math.log(b), cc))
        curves[c] = (ps, ss, cs)
    names = list(curves)
    hdr = f"{'bpp':>5} {'bytes':>7}  " + "  ".join(f"{n[:18]:>18}" for n in names)
    print(hdr + "   (PSNR dB / SSIM)")
    for bpp in bpps:
        size = bpp * w * h / 8
        x = math.log(size)
        cells, base = [], None
        for i, n in enumerate(names):
            p, s = at(curves[n][0], x), at(curves[n][1], x)
            if p is None:
                cells.append(f"{'-':>18}")
                continue
            txt = f"{p:6.2f} / {s:.4f}"
            if i == 0:
                base = (p, s)
            elif base:
                txt = f"{p - base[0]:+6.2f} / {s - base[1]:+.4f}"
            cells.append(f"{txt:>18}")
        print(f"{bpp:5.2f} {size:7.0f}  " + "  ".join(cells))
    if not chroma:
        return
    print()
    print(f"{'bpp':>5} {'bytes':>7}  " + "  ".join(f"{n[:12]:>12}" for n in names) + "   (chroma PSNR dB, mean of Cb and Cr)")
    for bpp in bpps:
        size = bpp * w * h / 8
        x = math.log(size)
        cells, base = [], None
        for i, n in enumerate(names):
            v = at(curves[n][2], x)
            if v is None:
                cells.append(f"{'-':>12}")
                continue
            if i == 0:
                base = v
                cells.append(f"{v:12.2f}")
            else:
                cells.append(f"{v - base:+12.2f}" if base is not None else f"{v:12.2f}")
        print(f"{bpp:5.2f} {size:7.0f}  " + "  ".join(cells))


main()
