# Assembly audit, 2026-11-15

Target: Apple M3, arm64 NEON, `benchmark.jpg` q50 `-smooth -hybrid`.
Baseline is the working tree after the [hybrid audit](HYBRID_AUDIT.md),
not the older committed hybrid encoder. JPEG-decoded YCbCr is passed
straight to the encoder, as in the CLI. The assembly optimization does
not change compression, the stream, or pixels.

## Kept change

`classic/guided_kernels_arm64.s`, `boxSum7I32NEON`: reuse overlapping
vectors and adjacent pairs. Each next four outputs load one vector
instead of seven; pair reuse reduces six additions to four. Integer
addition can be regrouped exactly. The final four outputs use the original
bounded loads, so no padding beyond the `n+6` input elements is required.

Three alternating before/after microbenchmark trials, medians:

| Row width | Before | After | Kernel speedup |
|---|---:|---:|---:|
| 64 pixels | 16.67 ns | 10.03 ns | 1.66× |
| 5152 pixels | 949.20 ns | 629.80 ns | 1.51× |

The float32 version cannot regroup additions without changing rounding.
An experiment that reused its loads while preserving addition order was
~6% slower at width 5152, despite helping short rows. Reverted. Starting
the guided fit's division before the independent chroma loads showed only
~2.5% median improvement in a small kernel benchmark and no clear full-cycle
benefit; also reverted. Only the integer kernel change remains.

## Full cycle and practical limits

Three paired process trials, three warmed cycles per process, with no
profiler during timing. Each metric below is its own median over nine
cycles. The size remains **19,178,388 bytes**, and both stream and decoded
pixel SHA-256 are identical in every run. PNG and input loading are excluded.

| Metric | Before | After |
|---|---:|---:|
| Encode, ms | 328.68 | 316.73 |
| Decode, ms | 278.68 | 281.49 |
| Cycle, ms | 611.41 | 609.92 |
| Process CPU per cycle, ms | 3096.52 | 3088.39 |

**There is no demonstrated full-codec speedup in these noisy wall-clock
measurements.** The kernel win is repeatable; it covers only about 3% of
the combined CPU profile, so even a 1.5× kernel gain predicts roughly 1%
less total CPU work, before memory and scheduling effects. No encoding
speed gain is expected from this decoder-only change.

## Where further work is likely to matter

A separate profile of the post-hybrid baseline gave the following shares
of combined encode/decode CPU samples. These are cumulative function
samples, not independent wall-clock stage percentages; they must not be
added blindly. Verification hashes and runtime work also appear in the
profile. The proposals below are inferred from the local code and profile,
not measured improvements.

| Area | Profile share | Next experiment |
|---|---:|---|
| `hybridEncodePlane` | 14.7% | Classify batches of 2×2 glyphs in one SIMD call; keep variable-length bitstream emission outside the kernel. A call per glyph is too small a unit to assume a gain. |
| `guidedFitRowNEON` | 7.6% | Reduce intermediate moment/model traffic by fusing stages or using a rolling buffer. Approximate reciprocal or fused multiply-add would change rounding and need a separate quality policy. |
| `decodeByteRangeBlock` | 7.5% | Its `code / unit`, table lookup and next range form a serial dependency. Audit generated scalar assembly and interleave independent streams before expecting SIMD gains. |
| `drawHybBlock`, `pasteCell` | 4.3%, 3.2% | Batch pixel stores, cell sums and size-map fills over several cells. Avoid introducing an assembly transition for each tiny block without a benchmark. |
| `boxSum7I32NEON` | 3.0% | Implemented above. |
| `boxSum7F32NEON` | 1.3% | Keep the old kernel: the attempted load reduction did not help long rows. |

Memory reclamation (`runtime.madvise`) was 18.6% of this profile; its share
varies with memory pressure and cannot be removed by SIMD arithmetic.
`rgba2yccNEON` is not a priority for this JPEG-input path, which starts as
YCbCr already. Bounds/SAT kernels matter more when the tree searches more
of the image than it does in this noisy hybrid case.

amd64 currently has SSE2 kernels. AVX2 dispatch and wider batches are a
separate candidate requiring an x86 machine for measurements. No x86
speedup is claimed, and the SSE2 code is unchanged.

## Validation and reproduction

New exact tests compare integer sums and float32 bit patterns with the Go
reference, covering short/long rows, tails, unaligned slices and destination
guards. Guided fit tests also compare updated integer accumulators and
float32 coefficients exactly. Guided-filter reference, hybrid and BSM4
round-trip/reuse tests pass. Pure Go fallback checks pass.

```sh
go test ./classic -run '^TestGuided'
go test ./classic -run '^$' -bench 'BenchmarkGuidedBoxKernels/i32/' -benchtime=300ms -count=3
go run ./cmd/hybridbench -input benchmark.jpg -q 50 -rounds 3
```

[Raw results, including rejected experiments](benchmarks/asm-audit-2026-11-15.json).
