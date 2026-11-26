#!/usr/bin/env python3
"""Fit twelve binary neurons to local luminance crops, with exposure and sensor-noise augmentation."""
import argparse
import math
import random
import re
from functools import lru_cache
import struct
from pathlib import Path

BITS = 12


def sample(tile, side):
    return tuple(
        (sum(tile[((4*j+oy)*side//16)*side+(4*i+ox)*side//16]
             for oy in (1, 3) for ox in (1, 3)) + 2)//4
        for j in range(4) for i in range(4)
    )


def hash_input(tile, side):
    pooled = sample(tile, side)
    return pooled if max(pooled)-min(pooled) >= 12 else (0,)*16


def crops(paths, rng, count):
    per_frame = 72
    out = []
    for path in paths:
        with path.open("rb") as stream:
            frame = 0
            while header := stream.read(4):
                w, h = struct.unpack("<HH", header)
                if frame % 11:
                    stream.seek(3*w*h, 1)
                else:
                    plane = memoryview(stream.read(3*w*h))[::3]
                    for i in range(per_frame):
                        side = (4, 8, 16)[i % 3]
                        x, y = rng.randrange(w-side+1), rng.randrange(h-side+1)
                        tile = tuple(plane[(y+j)*w+i] for j in range(side) for i in range(x, x+side))
                        pooled = sample(tile, side)
                        if max(pooled)-min(pooled) >= 12:
                            out.append((tile, side))
                frame += 1
    rng.shuffle(out)
    return out[:count]


def augment(crop, rng, sigma, exposure):
    tile, side = crop
    offset = rng.randint(-40, 40) if exposure else 0
    gain = rng.uniform(.85, 1.15) if exposure else 1
    row_offsets = [rng.gauss(0, sigma*.2) for _ in range(side)]
    # Apply independent shot/read noise plus a small row component before
    # pooling. A second capture has independent noise even at the same exposure.
    return tuple(
        max(0, min(255, round(128+(v-128)*gain+offset+row_offsets[i//side]
                             +rng.gauss(0, sigma*(.65+.7*v/255)))))
        for i, v in enumerate(tile)
    ), side


def code(weight, tiles):
    return sum((sum(w*v for w,v in zip(weight, tile)) >= 0) << i
               for i, tile in enumerate(tiles))


def train(crops, rng):
    tiles = [hash_input(*crop) for crop in crops]
    first, second = [], []
    for crop in crops:
        sigma = rng.uniform(2, 10)
        first.append(hash_input(*augment(crop, rng, sigma, False)))
        second.append(hash_input(*augment(crop, rng, sigma, rng.random() < .65)))
    n = len(tiles)
    chosen, hashes = [], []
    # Search balanced initial filters, then refine each selected neuron by
    # moving weight between inputs. The exact zero-sum constraint preserves
    # every output sign under an additive change without clipping.
    pool = []
    for fy in range(4):
        for fx in range(4):
            if fx or fy:
                w = [round(16*math.cos((x+.5)*fx*math.pi/4)*math.cos((y+.5)*fy*math.pi/4))
                     for y in range(4) for x in range(4)]
                w[-1] -= sum(w)
                pool.append(w)
    for _ in range(140):
        w = [rng.randrange(-16, 17) for _ in range(15)]
        w.append(-sum(w))
        if abs(w[-1]) < 32:
            pool.append(w)

    @lru_cache(maxsize=None)
    def responses(w):
        return code(w, tiles), code(w, first), code(w, second)

    noisy_once = 0
    noisy_twice = 0

    def evaluate(w):
        original, probe, noisy = responses(tuple(w))
        error = ((probe ^ noisy).bit_count() + (original ^ noisy).bit_count())/(2*n)
        balance = abs(original.bit_count()/n-.5)
        correlation = max((abs((original ^ other).bit_count()/n-.5) for other in hashes), default=0)
        # Penalize crossing the same Hamming radius used by the cache.
        outside = (noisy_once & ~noisy_twice & (probe ^ noisy)).bit_count()/n
        return error + .65*balance + 1.1*correlation + .5*outside, original

    for _ in range(BITS):
        w = min(pool, key=lambda candidate: evaluate(candidate)[0])
        pool.remove(w)
        best, value = evaluate(w)
        for _ in range(45):
            a,b = rng.sample(range(16), 2)
            step = rng.choice((-3,-1,1,3))
            trial = w.copy()
            trial[a] += step
            trial[b] -= step
            if max(map(abs, trial)) > 63:
                continue
            loss, h = evaluate(trial)
            if loss < best:
                w, best, value = trial, loss, h
        chosen.append(w)
        hashes.append(value)
        _, probe, noisy = responses(tuple(w))
        disagreement = probe ^ noisy
        noisy_twice |= noisy_once & disagreement
        noisy_once |= disagreement
    return chosen


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("internal/pyr/region_hash_weights.go"))
    parser.add_argument("--validate", type=Path, required=True)
    parser.add_argument("--baseline", type=Path, help="previous generated Go weights for comparison")
    parser.add_argument("train", type=Path, nargs="+")
    args = parser.parse_args()
    rng = random.Random(314159)
    tiles = crops(args.train, rng, 1600)
    baseline = []
    if args.baseline:
        rows = re.findall(r"\{([0-9, ]+)\}", args.baseline.read_text())
        baseline = [tuple(int(v)-128 for v in row.split(",")) for row in rows]
        if len(baseline) != BITS or any(len(row) != 16 for row in baseline):
            parser.error("baseline must contain 12 rows of 16 weights")
    weights = train(tiles, rng)
    valid = crops([args.validate], random.Random(15197), 1000)
    scenarios = {}
    for name, sigma, exposure in (
        ("noise sigma=4", 4, False),
        ("noise sigma=8", 8, False),
        ("noise sigma=12", 12, False),
        ("exposure + noise sigma=8", 8, True),
    ):
        aug_rng = random.Random(883)
        scenarios[name] = (
            [hash_input(*augment(crop, aug_rng, sigma, False)) for crop in valid],
            [hash_input(*augment(crop, aug_rng, sigma, exposure)) for crop in valid],
        )

    clean = [hash_input(*crop) for crop in valid]
    for label, model in [("old", baseline), ("new", weights)]:
        if not model:
            continue

        def hashes(inputs):
            return [sum((sum(w*v for w, v in zip(neuron, tile)) >= 0) << i
                        for i, neuron in enumerate(model)) for tile in inputs]

        original = hashes(clean)
        shifted = hashes([tuple(v+min(24, 255-max(tile)) for v in tile) for tile in clean])
        near = lambda a, b: sum((x^y).bit_count() <= 1 for x, y in zip(a, b))/len(a)
        print(f"{label}: training={len(tiles)}, held-out={len(valid)}, "
              f"brightness={sum(x==y for x,y in zip(original, shifted))/len(valid):.1%}, "
              f"shuffled={near(original, original[1:]+original[:1]):.1%}")
        for name, (first, second) in scenarios.items():
            print(f"  {name}: {near(hashes(first), hashes(second)):.1%} within 1 bit")

    lines = ["// Code generated by scripts/pyr/train_hash.py. DO NOT EDIT.", "package pyr", "",
             "var regionHashWeights = [12][16]uint8{"]
    lines += ["\t{"+", ".join(str(v+128) for v in w)+"}," for w in weights]
    args.output.write_text("\n".join(lines+["}", ""]))


if __name__ == "__main__":
    main()
