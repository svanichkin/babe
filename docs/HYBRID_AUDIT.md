# Hybrid codec audit, 2026-11-15

`-smooth -hybrid`, baseline commit `29c3ec8`. The spelling is `-hybrid`.
The CLI silently ignores the misspelling `-hybryd`.

On `benchmark.jpg` (5152 × 7728), q50, the file is **19,922,891 →
19,178,388 bytes (−3.74%)**, with identical decoded RGBA bytes:
`a4911195ff84c582f4c8a78b458a4b8da547dabe00d80edb466af648ca76ead4`.
RGB PSNR remains 34.108600 dB. These are storage/computation changes;
cell selection, quantization, masks and reconstruction are unchanged.

## Measurements

Go 1.27.3, darwin/arm64, GOMAXPROCS=8, normal SIMD-enabled build.
Three paired trials, alternating baseline/candidate process order. Each
process warms the full cycle, then performs three complete cycles, giving
nine measurements per variant. The table contains the median of each
metric independently; the median cycle need not equal the sum of the two
separate medians. MB means 1,000,000 bytes.

| Metric | Before | After | Change |
|---|---:|---:|---:|
| Encode, ms | 452.22 | 337.70 | -25.3% |
| Decode, ms | 350.44 | 292.77 | -16.5% |
| Complete cycle, ms | 862.30 | 634.97 | -26.4% |
| CPU per cycle, ms | 3728.64 | 3242.55 | -13.0% |
| Allocated per cycle, MB | 381.82 | 219.68 | -42.5% |

The encoder receives the original `*image.YCbCr` returned by JPEG decoding,
exactly as the CLI. The RGBA copy is only the reference for pixel metrics;
feeding that copy to the encoder would change the codec input. The CLI
smoke test and this runner both produce 11,198 bytes for 4.jpg at q50.
Input loading, JPEG decoding, metric conversion, warmup, hashes and PSNR are
outside timing; PNG is never encoded. CPU is process user+system time summed
across threads. Allocated bytes measure allocation traffic over the cycle,
**not peak resident memory**. Profiling was done in separate runs.
This is an incremental improvement, not a tenfold speedup. Timings apply
to this image and machine; background load still affects individual runs.
Wall-clock spread was substantial: baseline cycles 707–1036 ms, candidate
566–800 ms. Process CPU time fell by 13%, corroborating reduced computation,
while wall-clock speedups also reflect scheduling and memory pressure.

[Raw measurements and hashes](benchmarks/hybrid-audit-2026-11-15.json).
Reproduce the candidate:

```sh
go build -o /tmp/babe-hybridbench ./cmd/hybridbench
/tmp/babe-hybridbench -input benchmark.jpg -q 50 -rounds 3 > hybrid.json
# Separate run for profiling:
/tmp/babe-hybridbench -input benchmark.jpg -q 50 -rounds 3 -profile /tmp/hybrid.pprof
```

## Changes and findings

- Flat chroma already has one solid macroblock value. Its size bits, type
  bits, masks and second values are implied: don't scan pixel spreads,
  allocate those streams or parse their bits. Keep only the first values.
- Store each two-tone block's second value as its contrast `foreground −
  background`, instead of a delta from the previous block's background.
  The decoder reverses this exactly; the range coder itself is unchanged.
- Reserve the classic-layer and final-container buffers from known stream
  sizes. This removes repeated allocations and copies of large outputs.
- Decode first-value deltas while drawing blocks instead of first walking
  and modifying a separate values buffer. Raw mask/type/value streams can
  reference the input without copying; legacy background deltas still copy.
- Use an existing exact reciprocal/branchless classifier for 2×2 luma
  blocks, and direct stores for 1×1/2×2 rendering.
- Test cell overlap with a 64-bit tile mask and select feasible split
  directions without temporary slices.
- Compact encoding no longer constructs and range-codes the unused legacy
  cell-map stream before writing the context-coded map.

The separate combined CPU profile put about 21% in `hybridEncodePlane`,
11% in tree coding, and substantial
work in clearing/copying/reclaiming memory. Tree planning itself was only
a few percent: eliminating its search cannot deliver 10× on this case. The
remaining large targets are glyph processing, entropy decoding and guided
chroma reconstruction; changing the latter needs separate quality checks.
These are cumulative profile samples, not wall-clock stage measurements.

A median spatial predictor for flat chroma was also tried offline on an
RGBA-input preflight (not the CLI input used in the table): it cut
that stream by about 109 KB on this image, only ~0.55% of the whole file.
It was not added: extra per-value prediction and format complexity for
that small gain would need a separate speed justification.

The existing planner-equivalence test failed before changes at 320×320,
q85 because automatic band selection produced five bands while the direct
path used one. Predictors and models reset at band boundaries. Its large
case now fits one tile row so both paths use identical band geometry;
the encoder's band policy is unchanged.

## Format and checks

The hybrid layer's third header byte uses flags 1=half masks, 2=compact
framing, **4=implied flat-chroma streams, 8=within-block contrast**.
Flags 4/8 require compact framing. Updated decoders still read the old
layouts; old decoders reject the new flags. Rebuild both encoder and
decoder when exchanging new files. The outer BSM4 header is unchanged.

Tests cover the legacy/compact layer pixel equivalence, all three block
geometries, flat/non-flat chroma, half/full masks, clipped tiles, multiple
groups, serial/parallel decoding, input immutability, truncated streams
and the bit-mask overlap test against a cell-by-cell reference. The
existing quantizer/quad, range-coder and BSM4 round-trip/reuse tests are
also run.

All 15 additional photograph/quality pairs below have identical decoded
pixel hashes and no size regression. Each was checked in three complete
cycles per variant; this table reports file size only.

| Image | q | Before, bytes | After, bytes | Change |
|---|---:|---:|---:|---:|
| 1.jpg | 0 | 697 | 693 | -0.57% |
| 1.jpg | 10 | 5,344 | 5,201 | -2.68% |
| 1.jpg | 50 | 72,170 | 69,554 | -3.62% |
| 1.jpg | 80 | 222,431 | 220,570 | -0.84% |
| 1.jpg | 99 | 304,013 | 303,997 | -0.01% |
| 3.jpg | 0 | 3,421 | 3,387 | -0.99% |
| 3.jpg | 10 | 33,330 | 32,789 | -1.62% |
| 3.jpg | 50 | 406,133 | 396,315 | -2.42% |
| 3.jpg | 80 | 1,340,486 | 1,321,405 | -1.42% |
| 3.jpg | 99 | 1,582,069 | 1,582,009 | -0.00% |
| 4.jpg | 0 | 146 | 146 | 0.00% |
| 4.jpg | 10 | 712 | 704 | -1.12% |
| 4.jpg | 50 | 11,716 | 11,198 | -4.42% |
| 4.jpg | 80 | 48,665 | 47,789 | -1.80% |
| 4.jpg | 99 | 64,066 | 64,050 | -0.02% |

A subsequent [assembly audit](ASM_AUDIT.md) measures the NEON kernels
separately from this storage optimization.
