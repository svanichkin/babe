> Removed 2026-11-15: this half-resolution planning gave no gain. The later
> `-coarse` (the image reduced by the quality) was removed too; see
> BSP1_EXPERIMENTS.md.

# Half-resolution planning experiment

Opt-in encoder flag: `-coarse` (equivalent to `-coarse=16`). Other transition
sizes: `-coarse=8`, `-coarse=32`. These are **original-image pixels**. The
shorter side reaching the threshold switches the block to full resolution:
for example, 64×16 also switches with `-coarse=16`.

```sh
go run . 1.jpg 10 -smooth 1-normal.png
go run . 1.jpg 10 -smooth -coarse 1-coarse.png
go run . benchmark.jpg 50 -smooth -hybrid -coarse=8 benchmark-coarse8.png
```

The output keeps the original dimensions and the existing BSP1 format. No
new decoder option is needed. q100 remains lossless and bypasses this
experiment. `-coarse` requires BSP1 `-smooth`; the CLI rejects combinations
with `-bsm2`/`-bsm3`, invalid thresholds and use during decoding. API:
`Encoder.CoarseMinSide = 8`, `16` or `32`; zero disables it.

## What the experiment does

- Build a half-width/half-height representation per complete 64×64 tile.
  Each 2×2 cell keeps exact source/smoothed sums plus the maximum local
  spread. Keeping sums avoids rounding away the original block mean.
- Evaluate large nodes with the reduced samples. Estimate the better split
  axis using the two children's quantized means; retain both directions
  when their scores differ by no more than one estimated coding bit.
- Return to the original early when a cell's spread exceeds the current
  quality-dependent deviation tolerance, or when the within-cell variance
  bound makes the split threshold ambiguous. Strong single-pixel detail
  cannot be silently classified as flat just because its 2×2 mean is flat.
- At/below the transition size, and in uncertain blocks, use the original
  planner. Full-resolution SAT/bounds tables are built lazily once per tile
  when needed. Clipped edge tiles keep the existing full-resolution path.
- Large nodes accepted by the reduced path do not search full-resolution
  textured leaves. Small nodes keep the normal texture search. The hybrid
  cell detector and classic-cell encoder still use the original image.

This is an approximate tree-search experiment. Its safety checks are not a
proof of identical rate/distortion decisions: files and pixels can change.
Reducing image dimensions does not reduce the work of entropy coding or
original-sized reconstruction. Full-sized smoothing is also still done;
this experiment targets planning, not all encoder passes.

## Measurements, 2026-11-15

Apple M3, Go 1.27.3, 8 Go workers. JPEG is passed as decoded YCbCr, as in
the CLI. `benchmark.jpg` is 5152×7728, q50, `-smooth -hybrid`. Three shuffled
trials with three warmed cycles each; medians of nine samples per setting.
No profiling during timing. CPU is process user+system time over a complete
cycle. The secondary photo cases each use three warmed cycles per setting.

| Threshold | Encode ms | Decode ms | CPU/cycle ms | Bytes | RGB PSNR dB | Pixels identical to off |
|---|---:|---:|---:|---:|---:|---|
| off | 236.72 | 259.25 | 2923.93 | 19,178,388 | 34.108599633 | yes |
| 8 | 249.84 | 247.02 | 2906.77 | 19,178,388 | 34.108599928 | no |
| 16 | 252.46 | 242.64 | 2865.76 | 19,178,388 | 34.108599633 | yes |
| 32 | 230.56 | 246.69 | 2866.69 | 19,178,388 | 34.108599633 | yes |

**This first implementation does not establish a speed or compression win
on the large hybrid target.** Thresholds 16 and 32 produce the exact same
stream and pixels as the baseline here; threshold 8 changes decoded pixels with an almost identical PSNR
but keeps the file length. Most fine/noisy regions require
the original, while building the reduced statistics adds work. Keep the
flag experimental and off by default. Small timing differences should not
be interpreted as reliable acceleration under changing machine load.

Secondary photographs, ordinary `-smooth` unless hybrid is marked. Quality
comparison is at the same q. PSNR alone does not establish visual quality
or equal-size coding efficiency.

| Source | q | Hybrid | Threshold | Encode ms | Bytes | PSNR dB |
|---|---:|---|---:|---:|---:|---:|
| 1.jpg | 10 | False | 0 | 4.299 | 3,267 | 24.621183 |
| 1.jpg | 10 | False | 8 | 5.204 | 3,260 | 24.617303 |
| 1.jpg | 10 | False | 16 | 4.883 | 3,265 | 24.619788 |
| 1.jpg | 10 | False | 32 | 5.117 | 3,266 | 24.625170 |
| 1.jpg | 50 | False | 0 | 14.234 | 31,706 | 31.915670 |
| 1.jpg | 50 | False | 8 | 20.178 | 31,691 | 31.911850 |
| 1.jpg | 50 | False | 16 | 15.517 | 31,703 | 31.917962 |
| 1.jpg | 50 | False | 32 | 14.300 | 31,706 | 31.915670 |
| 4.jpg | 10 | False | 0 | 1.076 | 563 | 26.232472 |
| 4.jpg | 10 | False | 8 | 1.255 | 561 | 26.228657 |
| 4.jpg | 10 | False | 16 | 1.129 | 563 | 26.232472 |
| 4.jpg | 10 | False | 32 | 1.223 | 563 | 26.232472 |
| 4.jpg | 50 | False | 0 | 3.524 | 4,834 | 33.096927 |
| 4.jpg | 50 | False | 8 | 3.617 | 4,834 | 33.095835 |
| 4.jpg | 50 | False | 16 | 3.232 | 4,834 | 33.094246 |
| 4.jpg | 50 | False | 32 | 3.553 | 4,834 | 33.096927 |
| 4.jpg | 50 | True | 0 | 2.740 | 11,198 | 34.148405 |
| 4.jpg | 50 | True | 8 | 2.971 | 11,198 | 34.152583 |
| 4.jpg | 50 | True | 16 | 3.047 | 11,198 | 34.147839 |
| 4.jpg | 50 | True | 32 | 3.159 | 11,198 | 34.148405 |
| 3.jpg | 50 | False | 0 | 74.001 | 175,080 | 31.618259 |
| 3.jpg | 50 | False | 8 | 70.228 | 175,082 | 31.617900 |
| 3.jpg | 50 | False | 16 | 82.670 | 175,080 | 31.618073 |
| 3.jpg | 50 | False | 32 | 68.847 | 175,080 | 31.618259 |

[Raw measurements and hashes](benchmarks/coarse-experiment-2026-11-15.json).
Reproduce a setting with the codec-only runner:

```sh
go run ./cmd/hybridbench -input benchmark.jpg -q 50 -coarse=16 -rounds 3
go run ./cmd/hybridbench -input 1.jpg -q 10 -hybrid=false -coarse=8 -rounds 3
```

Tests check flat-block lazy preparation, a fine pattern hidden by averaging,
exact source means, split-axis selection and ambiguity, transition sizes,
clipped tiles, parallel/serial encoding, decoder reuse, lossless bypass and
invalid CLI/API settings. Race detection is included.
