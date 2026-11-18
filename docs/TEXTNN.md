# Experimental text/graphics routing (`-textnn`)

`-textnn` adds a trained early-exit classifier to the current BSM4 `-smooth`
encoder. It does not read characters. Each 8×8 cell gets a score from 0 to
255 for text/line-graphics-like structure. A score of at least 160 sends a
complete cell to the existing RGB cell-colour coder, which codes it within
the tolerance of the quality as it does screen tiles (exact at q99, or with
`-noblend`; `-screen=T` sets the tolerance); the remaining area uses the
photo tree. The network only marks the cells. The RGB cell coder also preserves partial border
cells. The decoder needs no neural model or new format.

```sh
go build -o Babe .
./Babe 4.jpg 20 -smooth -textnn 4-textnn.png

# Inspect before deciding whether to use this routing.
go run ./cmd/textmap -input 4.jpg -out /tmp/4-textnn
```

The inspector produces `4-textnn-scores.png` (one pixel per cell),
`4-textnn-mask.png` (white = selected), and `4-textnn-overlay.png` (red =
selected). `-threshold` changes the inspector's threshold; the encoder's
experimental default remains 160. Use `-textnn=192` to try another encoder
threshold (1–255); for the matching map use `-threshold 192`. A higher
threshold may miss weak or small text. It prints three rounds of single-core
RGBX and luma-only timing as JSON. Source loading, resizing, and PNG output
are outside the timed region. For a 640×480 timing:

```sh
go run ./cmd/textmap -input path/to/image.png -size 640x480 -n 60 -out /tmp/textnn
```

The detector accepts RGBX with row padding or an existing luma plane. The
inspector uses native JPEG luma for the final map, as the encoder does;
RGBX timings include RGB-to-luma conversion. Resizing is nearest-neighbour
and outside timing; it changes the input and may erase small characters.
Returned API scores borrow scratch until the next call. Repeated detection
at a fixed size allocates no heap buffers after warmup.

## Implementation

1. Read every pixel of each cell. Skip contrast ≤5 and approximately planar
   patches (within one luma level of the plane through three corners).
   This is a full-cell check, not a diagonal sample that can miss a thin stroke.
2. Extract 24 integer contrast/shape descriptors in remaining cells and add
   eight neighbouring-cell descriptors, reusing the descriptors already computed.
3. Evaluate an actually trained 32→16→1 MLP: INT8 weights, INT32 accumulation,
   clipped ReLU, Q5 hidden weights and Q3 output weights.
4. Map the logit through a small sigmoid LUT. This LUT is only the output
   activation; this is not a LUT-Net. Scores are not calibrated real-world
   probabilities.

The model has 528 learned weights; weights, biases and the activation LUT
occupy approximately 1.1 KB. ARM64 has a baseline NEON hidden-layer kernel,
with no optional dot-product instructions. Other targets and `-tags purego`
use the integer Go implementation. Randomized tests check exact kernel
agreement, including negative sums, rounding and saturation.

No extra runtime libraries, Python packages, GPU, CGO or model downloads are
needed. `-textnn` is opt-in and takes precedence over automatic screen/hybrid
selection for this layer. It requires current `-smooth` (not BSM2/BSM3).
q100 continues to use the existing lossless path. Selected RGB cells are
restored after smoothing, grain and curves. False positives move photo
cells to the cell-colour coder and can enlarge files; a faster detector
alone does not guarantee faster total encoding.

## Training and validation

The generator renders antialiased system-font text, including Latin and
Cyrillic, at varied sizes and slight rotations. The Go trainer composites
it and line graphics over flat, gradient and photographic backgrounds,
with contrast/polarity changes and occasional JPEG degradation. Labels
mark cells containing stroke transitions; homogeneous interiors of large
letters are deliberately left to the inexpensive photo/flat path.

The current model also uses local imagery selected from Downloads and the
provided Screenshots directory: 100 training, 20 validation and 20 held-out
source images from each directory (280 unique images in total). Images are
split by SHA-256, with exact duplicates removed before splitting. Related
but non-identical screenshots may still appear in different splits. The
images are read locally and are not bundled with the model or reports.

The local images are **not manually labelled**. Synthetic strokes are placed
over those backgrounds to produce positive labels; untouched local-image
cells are excluded from negative examples because they may contain actual
text. Training also mixes in Kodak backgrounds and flat/gradient negatives.
The resulting held-out test measures synthetic overlay detection, not real
screenshot text accuracy or real photo false-positive rate. Font families
in the test overlap validation, though source images are held out.

At score 160 on that held-out synthetic test the previous 32-unit model has
93.90% recall and the new 16-unit model 95.64%. This test's negative cases
are mostly flat/gradient backgrounds, so its apparent precision and false
positive rate cannot be generalized to photographs. On `4.jpg` the new
model selects 67 cells versus 30 before, showing a practical regression.
See [the training report](benchmarks/textnn-local-2026-11-17.json).

Known limitations: hair and other sharp photo detail can trigger the model;
faint, blurred, very small or unfamiliar text can be missed. The detector
uses luma, so equal-luminance colour-only lettering is a blind spot. Test
`-textnn` visually and compare file size before using it as a default.
A paired test at 640×480 on Apple M3 (three rounds per run, 60 calls per
round, alternating models) measured luma-only times of 2.07–2.17 ms for
the 16-unit model versus 2.10–2.35 ms for the 32-unit model on a resized
text page; the resized portrait took 1.48–1.49 ms versus 1.61–1.64 ms.
This is not a 4× end-to-end gain: the 32 inputs are unchanged and feature
extraction dominates. The full [timing data](benchmarks/textnn-local-2026-11-17.json)
contains every round. Exact RGB routing may increase file sizes.

Neither an 85–90% skip rate, 5–8× acceleration nor 0.25 ms at 640×480 has
been demonstrated. Earlier timings of the original 32-unit model are in
[the previous performance report](benchmarks/textnn-speed-2026-11-17.json).

Reproduction on macOS, with the local Kodak images and listed system fonts:

```sh
mkdir -p /tmp/babe-textnn-data
swiftc -module-cache-path /tmp/babe-swift-cache scripts/textmap/glyphs.swift -o /tmp/textglyphs
/tmp/textglyphs /tmp/babe-textnn-data
go run ./cmd/traintextmap -photos dataset/kodak -masks /tmp/babe-textnn-data \
  -local "$HOME/Downloads,$HOME/Vault/Media/Screenshots" \
  -out internal/textmap/weights.go -report /tmp/textnn-training.json -epochs 35
```

Rendering depends on installed font/CoreText versions; the fixed random
seeds alone do not make masks bit-identical between macOS versions.
The trainer and feature extraction are standard-library Go. Swift/CoreText
is used only to produce the local training masks.

Validation: randomized NEON/Go agreement, feature-reference agreement,
flat/gradient/thin-stroke tests, partial-cell handling, encoder reuse and
exact selected-cell RGB reconstruction all pass, including targeted race
checks. The repository suite passes with the pre-existing
`TestBSM4LegacySplitFixture` excluded: its
`classic/testdata/bsm4-split-legacy.babe` file is absent from this checkout
and from HEAD. The normal full-suite invocation fails at that missing file.
Linux/amd64 cross-build and `purego` classifier tests also pass.

## Feature acceleration and augmented training

The ARM64 path uses NEON for exact per-cell min, max and sum. The rest of the
feature extraction is unchanged. The reference and optimized implementations
produce identical descriptors (including edges and flat patches); the Go
fallback still handles other CPUs. On Apple M3, three one-core rounds over a
synthetic 640×480 luma plane measured the full detector at 2.53 ms before
and 2.17 ms after for random texture; on a flat frame, 0.321 ms to 0.052 ms.
Separate non-flat stage medians after the change: features 1.75 ms, context
0.225 ms, MLP 0.156 ms. These are microbenchmarks, not complete codec times.
Raw rounds are in [the audit](benchmarks/textnn-features-2026-11-17.json).

The trainer accepts `-augment` for a 3×3 binomial blur of the glyph alpha,
opacity variation and image noise, alongside the existing JPEG simulation.
`-hard 400` adds high-detail crops from the Kodak photo training set as
negative examples. Unlabelled Downloads/Screenshots images are never treated
as clean negatives: they may already contain text. To repeat the candidate:

```sh
go run ./cmd/traintextmap -local "$HOME/Downloads,$HOME/Vault/Media/Screenshots" \
  -augment -hard 400 -epochs 35 -out /tmp/candidate.go -report /tmp/candidate.json
```

Both candidate models improved the synthetic augmented test, but with the
same threshold 160 selected 147 or 177 cells on `4.jpg`, against 67 for the
existing model. They were therefore **not installed**. Their synthetic test
false-positive rates do not measure false positives on actual photos: the
local images have no text labels. No morphologic removal is applied, since an
isolated text cell may contain a valid small character. Batch-MLP SIMD and a
new feature set requiring retraining remain untested.

At the existing-model thresholds 160/192/224, `4.jpg` selects 67/33/11 cells;
its q20 output measures 8052/4651/2373 bytes. On the supplied text page the
map selects 5443/5430/5402 of 8544 cells, but counts alone cannot establish
whether particular letters are preserved. Inspect the overlay before choosing
an aggressive threshold.

## Fine-tuning on real screens and photos (2026-11-17)

The installed weights continue from the model above, every layer changed,
the architecture and features the same; its two dead hidden units (all
weights zero) were given small random weights first. Besides the synthetic
scenes, the training set has real cells labelled automatically: every
non-flat cell of Kodak 1-16 and of 20 GB82 photos negative (600 a picture);
from eight GB82-SC screens (as PNG and as JPEG at quality 55, 75 and 90),
the cells of 64x64 tiles with under 25% photo-like cells positive and of
tiles with 60% or more negative. Real samples count five times; Adam at
0.003, 40 epochs, the model kept by the balanced error on held-out real
cells (Kodak 17-24, five GB82 photos, GB82-SC graph and terminal).

At 160 on those held-out real cells: false positives 6.8% -> 1.6% of the
photo cells, recall on screens 94.6% -> 97.9%. The synthetic overlay
recall falls (53% -> 41%): small text drawn over photographs is found less
often. In the codec (-textnn, cells coded with the quality's tolerance):
Kodak q8/q20/q42 0.132/0.210/0.663 -> 0.072/0.154/0.551 bits a pixel
(without -textnn 0.055/0.138/0.528); GB82-SC BD-rate -1.8%, the mixed
screens with photos -11%. The tool is `cmd/finetunetextmap`; `cmd/labeltextmap` labels cells by the
codec (which of our coder and the tree is cheaper).

The screens also go in inverted (255 - luma, as PNG and as JPEG at 75)
and turned by -5 to 6 degrees (bilinear; each cell labelled by the source
cell under its centre). Held-out screens inverted: recall 98.4% (the
original model), 96.6% (fine-tuned without them), 99.4% (with them);
turned by 4 and -2 degrees 97.3%, 96.3%, 96.5% (slight turns were never a
problem: the cell features hardly change). False positives on photo cells
1.7%, recall on screens 97.1%. In the codec, GB82-SC inverted: BD-rate
against our detector -0.3% (original), -1.4%, -3.2% (installed); GB82-SC
and the mixed screens as before; Kodak q8 0.074 bits a pixel (0.072
without the turned and inverted screens).

The detector splits the rows of cells over the CPUs (features, then
scores; maps under 2048 cells in one): the same map, 4-6 times faster on
8 CPUs (a 5.6 MP screen 11.5 -> 2.5 ms, a Kodak picture 4.2 -> 0.7 ms).
`cmd/textmap` times it on one CPU (GOMAXPROCS 1) as before.

Since 2026-11-18 `-smooth` uses the network by default below q93 (the
blend's top; from there the cell rules and the classic cells, up to
lossless screens at q99); `-notextnn` turns it off. On 39 held-out local
pictures it made files a third smaller at q8, a quarter at q20 and a sixth
at q42 at the same quality; on GB82-SC it stays within a few percent of
the rules below q36 and loses above (its cells stop at the letters).
