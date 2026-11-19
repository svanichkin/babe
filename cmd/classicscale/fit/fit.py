#!/usr/bin/env python3
"""The classic scale's fit (cmd/classicscale's measurements).

    python3 fit.py path grid.csv refine.csv ... > path.txt
        the sets no other beats (luma and chroma steps of powers of two),
        each parameter fitted as a monotone function of the size (the
        blocks one axis: an 8x8 macroblock always split is about a 4x4 one
        never split), walked one level at a time: sets for classicscale
        -list.
    python3 fit.py path --legacy=legacy.csv grid.csv ...
        the same, each set no slower to encode than the first curve at its
        size (legacy.csv: classicscale -reps 3 -list of the first curve).
    python3 fit.py table path.csv > ../../../classic/scale_table.go
        the measured path's points growing in both size and quality,
        q0-q99 evenly by size along them.
"""
import csv
import math
import os
import sys

KEYS = ("macro", "ystep", "cstep", "spread", "lumasmooth", "chromasolid")


def load(paths):
    rows = []
    for p in paths:
        for r in csv.DictReader(open(p)):
            d = {k: int(r[k]) for k in KEYS}
            d["lb"], d["ps"], d["ms"] = float(r["logbpp"]), float(r["psnr"]), float(r["enc_ms"])
            rows.append(d)
    return rows


def blk(k):
    """block fineness: the macroblock side, within it the spread falling (levels of sqrt 2)"""
    return {8: 0, 4: 1, 2: 2}[k[0]] * 17 + int(round(32 - 2 * math.log2(k[3])))


def unblk(v):
    m = min(2, v // 17)
    return (8, 4, 2)[m], int(round(2 ** ((32 - (v - m * 17)) / 2)))


def pava(y, increasing):
    if not increasing:
        return [-v for v in pava([-v for v in y], True)]
    out = []
    for v in y:
        out.append([v, 1])
        while len(out) > 1 and out[-2][0] > out[-1][0]:
            v2, n2 = out.pop()
            v1, n1 = out.pop()
            out.append([(v1 * n1 + v2 * n2) / (n1 + n2), n1 + n2])
    res = []
    for v, n in out:
        res += [v] * n
    return res


POW2 = (1, 2, 4, 8, 16, 32)


def speed_limit(path):
    """the first curve's encode time at a size (its measurements, -list legacy)"""
    pts = sorted((r["lb"], r["ms"]) for r in load([path]))

    def at(lb):
        if lb <= pts[0][0]:
            return pts[0][1]
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            if x0 <= lb <= x1:
                return y0 + (y1 - y0) * (lb - x0) / max(1e-9, x1 - x0)
        return pts[-1][1]
    return at


def path(paths):
    # Luma and chroma steps of powers of two only: each finer step's levels
    # include the coarser one's, so no pixel's error grows with q (a step of
    # 4 after 5 can double a flat area's error).
    limit = None
    if paths[0].startswith("--legacy="):
        # no slower than the first curve at the same size
        limit, paths = speed_limit(paths[0][len("--legacy="):]), paths[1:]
    rows = [r for r in load(paths) if r["ystep"] in POW2 and r["cstep"] in POW2]
    if limit:
        tol = float(os.environ.get("SPEED_TOL", "1"))
        rows = [r for r in rows if r["ms"] <= tol * limit(r["lb"])]
    rows.sort(key=lambda r: (r["lb"], -r["ps"]))
    front = []
    for r in rows:
        if not front or r["ps"] > front[-1]["ps"]:
            front.append(r)
    print(f"{len(rows)} sets allowed, {len(front)} on the front", file=sys.stderr)
    key = lambda r: tuple(r[k] for k in KEYS)
    fits = {
        "b": pava([blk(key(r)) for r in front], True),
        "y": pava([math.log2(r["ystep"]) for r in front], False),
        "c": pava([math.log2(r["cstep"]) for r in front], False),
        "ls": pava([r["lumasmooth"] for r in front], False),
        "cs": pava([r["chromasolid"] for r in front], False),
    }
    lo, hi = front[0]["lb"], front[-1]["lb"]

    def at(name, t):
        arr = fits[name]
        for i in range(len(front) - 1):
            a, b = front[i]["lb"], front[i + 1]["lb"]
            if a <= t <= b:
                return arr[i] + (arr[i + 1] - arr[i]) * (t - a) / max(1e-9, b - a)
        return arr[0] if t < lo else arr[-1]

    coarse = []
    for i in range(600):
        t = lo + (hi - lo) * i / 599
        m, s = unblk(int(round(at("b", t))))
        k = [m, 2 ** max(0, min(5, round(at("y", t)))), 2 ** max(0, min(5, round(at("c", t)))), s,
             int(round(at("ls", t))), int(round(at("cs", t)))]
        if coarse:  # finer only, after rounding
            p = coarse[-1]
            for j in (1, 2, 4, 5):
                k[j] = min(k[j], p[j])
            if blk(k) < blk(p):
                k[0], k[3] = p[0], p[3]
        if not coarse or k != coarse[-1]:
            coarse.append(k)
    # one level at a time between the fitted points
    out = [tuple(coarse[0])]
    for a, b in zip(coarse, coarse[1:]):
        cur = list(a)
        while blk(cur) < blk(b):
            cur[0], cur[3] = unblk(blk(cur) + 1)
            out.append(tuple(cur))
        for j in (1, 2):
            while cur[j] > b[j]:
                cur[j] //= 2
                out.append(tuple(cur))
        for j in (4, 5):
            if cur[j] != b[j]:
                cur[j] = b[j]
                out.append(tuple(cur))
    seen = []
    for k in out:
        if not seen or seen[-1] != k:
            seen.append(k)
    for k in seen:
        print(",".join(map(str, k)))


def table(p, legacy_path=None):
    rows = load([p])
    if legacy_path:
        limit = speed_limit(legacy_path)
        rows = [r for r in rows if r["ms"] <= limit(r["lb"])]
    n = len(rows)
    ln, prv = [1] * n, [-1] * n
    for i in range(n):
        for j in range(i):
            if rows[j]["lb"] < rows[i]["lb"] and rows[j]["ps"] < rows[i]["ps"] and ln[j] + 1 > ln[i]:
                ln[i], prv[i] = ln[j] + 1, j
    i = max(range(n), key=lambda i: (ln[i], rows[i]["ps"]))
    chain = []
    while i >= 0:
        chain.append(rows[i])
        i = prv[i]
    chain.reverse()
    # q0-q99 on distinct points in order, as near the even sizes as can be
    # (least squares, by dynamic programming), or every point when fewer.
    lo, hi = chain[0]["lb"], chain[-1]["lb"]
    want = [lo + (hi - lo) * q / 99 for q in range(100)]
    m = len(chain)
    if m < 100:
        sel = [chain[min(m - 1, round(q * (m - 1) / 99))] for q in range(100)]
    else:
        inf = float("inf")
        cost = [[inf] * m for _ in range(100)]
        back = [[0] * m for _ in range(100)]
        for i in range(m):
            cost[0][i] = (chain[i]["lb"] - want[0]) ** 2
        for q in range(1, 100):
            best, bi = inf, -1
            for i in range(q, m):
                if cost[q - 1][i - 1] < best:
                    best, bi = cost[q - 1][i - 1], i - 1
                cost[q][i] = best + (chain[i]["lb"] - want[q]) ** 2
                back[q][i] = bi
        i = min(range(m), key=lambda i: cost[99][i])
        idx = []
        for q in range(99, -1, -1):
            idx.append(i)
            i = back[q][i]
        sel = [chain[i] for i in reversed(idx)]
    print(f"chain {len(chain)} of {n}, {len({id(r) for r in sel})} distinct", file=sys.stderr)
    print("""package classic

// classicScaleTable is the classic mode's parameters at q0-q99 (q100 is
// lossless). Fitted to the sets of parameters no other beats in size and
// quality at once (mean log bits per pixel against the PSNR of Y, Cb and
// Cr weighted 6:1:1, on camera frames and photos), the luma and chroma
// steps powers of two (each finer step's levels include the coarser one's:
// no pixel's error grows with q; a step of 4 after 5 can double a flat
// area's): each
// parameter a monotone function of the size (the macroblock side and
// spread one axis of block fineness), walked one level at a time, the
// points growing in both kept, q0-q99 evenly by size along them. Every
// parameter only gets finer as q grows. Made by cmd/classicscale (fit/);
// each line: macroblock, luma and chroma steps, macroblock spread, luma
// smoothing, chroma solid threshold.
var classicScaleTable = [100]ClassicKnobs{""")
    for q, r in enumerate(sel):
        vals = ", ".join(str(r[k]) for k in KEYS)
        print(f"\t{{{vals}}}, // q{q}: {2 ** r['lb']:.3f} bpp, {r['ps']:.2f} dB")
    print("}")


if __name__ == "__main__":
    {"path": lambda: path(sys.argv[2:]), "table": lambda: table(sys.argv[-1], sys.argv[2][len("--legacy="):] if sys.argv[2].startswith("--legacy=") else None)}[sys.argv[1]]()
