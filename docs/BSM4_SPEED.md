# BSM4 speed and leaf residual experiments

## Measurement scope

`cmd/codecbench` compares the current BABE `-smooth` joint-tree encoder with
Go's `image/jpeg`. Both receive the same opaque RGBA pixels. JPEG decoding
includes conversion to RGBA, matching BABE's output representation.

Source loading, JPEG quality selection, warm-up, PSNR and hashes are outside
the timed intervals. Each of three shuffled rounds measures five complete
encode/decode cycles per case, with reused BABE encoder/decoder instances.
Reported timings are medians of the three round averages, in milliseconds.
CPU is process user+system time across all threads, per complete cycle.
This measures warmed API throughput/latency, not process startup or PNG I/O.

For each BABE quality, every JPEG quality from 1 through 100 is tried outside
the timed intervals and the closest file size is selected. Equal quality
numbers are not equated. Size matching is approximate, and PSNR is also
reported: matching bytes does not mean matching reconstruction quality.
For the q10 controls, even JPEG q1 is substantially larger; those pairs
must not be described as matched-size results. q100 is excluded because
BABE q100 is lossless while JPEG q100 is lossy.

These numbers are for Go JPEG, not libjpeg-turbo or HEIC. `TestZZVs` mixes
BABE API timing with external programs and image-file I/O, so it cannot
establish the codec-only speed gap to those implementations. The HEIC
medium/high-quality comparison remains a hypothesis to quantify with a
common measurement boundary and a quality sweep.

Reproduce a three-round run from the repository root:

```sh
go build -o /tmp/babe-codecbench ./cmd/codecbench
/tmp/babe-codecbench -input 4.jpg -qualities 10,50,80 -rounds 3 -n 5 > /tmp/4-speed.json
```

JSON includes every round, RGB input hash, encoded and decoded hashes,
dimensions, Go version, architecture and GOMAXPROCS. Cases are shuffled
within each round. Before/after builds were measured sequentially, so
timing differences include machine-load variation; they are not guarantees
for other images or hardware.

## Changes under measurement

1. Rectangle statistics use precomputed indices of their one, two or four
   aligned parts. This replaces recursive coordinate division and merging
   separately for every channel. The read-only geometry table costs about
   331 KiB once per process; it does not add a table per worker.
2. Split direction candidates use shared read-only slices, eliminating
   per-node allocations while preserving candidate order and aspect rules.
3. Kept tile plans are contiguous preorder slices rather than maps keyed by
   rectangle ID. Coding consumes the same decisions in the same order,
   without hash lookups or copying a node out of a map on each access.

These changes preserve the encoded decisions and decoded reconstruction.
The tests compare rectangle statistics against direct pixel sums, exercise
all direction settings, and compare kept plans with direct coding on
clipped and full tiles. Benchmark hashes also compare before/after files
and pixels at every tested quality.

## Measured results (2026-11-14)

Environment: darwin/arm64, go1.27.3, GOMAXPROCS=8. The complete per-round measurements, including the q10 controls and CPU time, are in [the JSON report](benchmarks/bsm4-speed-2026-11-14.json).

Encoding time decreased by 22–35% over the nine image/quality cases. These are changes in latency, not equivalent reductions in all-thread CPU. All nine encoded and decoded hashes are unchanged. Decoder timing also varies with allocation/GC and host load; the decoder algorithm itself was not redesigned.

| Image | BABE q | BABE encode before → after, ms | JPEG q | JPEG encode, ms | BABE decode, ms | JPEG decode, ms | Full-cycle BABE / JPEG |
|---|---:|---:|---:|---:|---:|---:|---:|
| 4.jpg | 50 | 14.89 → 10.32 | 26 | 1.09 | 3.04 | 0.69 | 7.51× |
| 4.jpg | 80 | 29.09 → 19.28 | 91 | 1.47 | 7.42 | 1.00 | 10.86× |
| 1.jpg | 50 | 70.28 → 51.68 | 37 | 5.53 | 15.22 | 3.39 | 7.62× |
| 1.jpg | 80 | 129.52 → 92.37 | 92 | 7.29 | 36.30 | 4.92 | 10.51× |
| 3.jpg | 50 | 335.34 → 232.18 | 38 | 25.17 | 49.80 | 15.92 | 6.86× |
| 3.jpg | 80 | 581.47 → 411.34 | 95 | 31.59 | 147.58 | 23.59 | 10.02× |

| Image | BABE q / bytes | JPEG q / bytes | JPEG size difference | BABE RGB PSNR | JPEG RGB PSNR |
|---|---:|---:|---:|---:|---:|
| 4.jpg | 50 / 5,314 | 26 / 5,346 | +0.60% | 33.22 dB | 31.89 dB |
| 4.jpg | 80 / 23,716 | 91 / 22,801 | -3.86% | 38.04 dB | 39.37 dB |
| 1.jpg | 50 / 35,181 | 37 / 35,137 | -0.13% | 32.24 dB | 31.24 dB |
| 1.jpg | 80 / 127,959 | 92 / 124,225 | -2.92% | 37.28 dB | 39.85 dB |
| 3.jpg | 50 / 197,541 | 38 / 197,160 | -0.19% | 31.79 dB | 30.96 dB |
| 3.jpg | 80 / 689,954 | 95 / 714,819 | +3.60% | 38.68 dB | 47.80 dB |

The q50 cases are within 0.7% in bytes; the q80 cases are within 4%. BABE has higher RGB PSNR at these q50 points, while JPEG leads at q80, especially on 3.jpg. These are individual operating points, not an equal-quality BD-rate result. JPEG still has a substantial speed advantage. The inputs are already JPEG images; repeat the comparison on non-JPEG originals before generalizing.

## Residual coding: proposed experiment, not an implemented feature

The old coarse-quality Haar experiment is recorded in
[BSM4_EXPERIMENTS.md](BSM4_EXPERIMENTS.md). Its bit prices and small oracle
gain do not rule out a different result at medium/high quality. A transform
residual might replace many small leaves and thereby improve both size and
speed, but adding a transform to the existing full search can also slow
encoding down. No speed or rate/distortion gain is claimed yet.

Compare three alternatives for a candidate block: the current smooth leaf,
further binary/ternary splitting, and a smooth leaf plus a quantized
residual. Adding residuals only to the already-selected final leaves would
miss the possible saving from stopping the tree earlier.

Start with q50, q70, q85 and q95, using q10 as a coarse-quality control.
Use the same quality-specific bit price and include all costs: residual
presence, transform choice if any, nonzero locations, coefficient magnitudes
and signs. An oracle ignoring these costs is only a potential-gain estimate.

- Test a small integer Haar transform first, then a fixed 4x4 DCT-like
  candidate if energy compaction is the limitation. Do not run a broad
  transform search at every visited node.
- Start with luma and blocks with both sides at least four. Thin rectangles
  keep their existing mode in the first experiment.
- Form the residual against the actual reconstructed base, including its
  shared edges and mean-restoring bump. Keep zero-mean detail separate from
  the base values used to construct neighbouring vertices.
- Check signalling cost separately. A sparse group-level residual map may
  be preferable to adding a new flag to every leaf, particularly at low q.
- Use a cheap energy screen to avoid transforms for blocks that cannot
  recover enough error to pay for even their signalling.

Measure total bytes, RGB PSNR, luma SSIM, leaf/node counts, transform counts,
encode and decode wall time, CPU and memory over three complete rounds.
Compare size at equal quality and quality at nearby sizes against current
BSM4, JPEG and HEIC; inspect detailed crops and smooth gradients as well.
Use held-out images in addition to 1.jpg–4.jpg. Reject an apparent speed
gain that simply comes from lower reconstruction quality.

The near-term speed target is to reduce the number and cost of explored
partitions. Residuals are useful for this target only if they let the
encoder stop splitting earlier, with less total work than the current
search. They should be evaluated as a replacement mode, not a mandatory
extra stage on every leaf.
