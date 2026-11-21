# Babe — Bi-Level Adaptive Block Encoding

**Babe** is an experimental dual‑tone block-based image codec designed for extremely lightweight compression with visually smooth output.
The encoder uses byte-symbol range coding with local frequency tables, parallel processing and reusable buffers. Qualities 0–99 are lossy; quality 100 preserves opaque 8-bit RGB pixels exactly.

**Implementation comparison:** BABE is implemented in pure Go. The benchmarks
also use C/C++ and Rust reference tools, some with SIMD acceleration; QOI and
the initial PNG encoder in these measurements are Go implementations. See the
settings and methodology below when comparing their results.

## Features

- Two‑tone block encoding with adaptive subdivision
- Quality-dependent quantization of YCbCr block levels
- Delta-coded block levels
- Byte-symbol range coding with parallel stream compression and decompression
- Lossy qualities 0–99 and lossless 8-bit RGB at quality 100
- Minimal API: `Encode(image, quality, bw)` and `Decode(data, postfilter)`

## How It Works

At a high level, Babe is a block-based codec with a dual-tone model per block and three independent color streams.

1. **Color space and input**
   - At qualities 0–99 the source image is converted to a YUV-like space. At quality 100, the channels are instead `G`, `B-G`, and `R-G`, using reversible byte arithmetic.
   - Luma and chroma are processed with different sensitivity so that most detail is preserved in brightness while color is simplified more aggressively.

2. **Block partitioning**
   - The image is split into rectangular blocks (macroblocks).
   - Blocks can be further subdivided adaptively depending on local contrast and quality settings.
   - Very flat or low-contrast regions tend to keep larger blocks; detailed regions get smaller blocks.

3. **Dual-tone model**
   - For each block Babe tries to represent its channel values using only **two levels** (a “dual-tone”). At quality 100 a 2×2 block is used only if the levels reproduce every sample exactly; otherwise it splits into 1×1 blocks.
   - A simple pattern (bit mask) inside the block tells, for each pixel, which of the two tones is used.
   - This creates a kind of ordered dither / posterization that looks smooth at a distance but is cheap to store.

4. **Block-level quantization**
   - Each block's foreground and background levels are rounded according to quality.
   - Chroma uses coarser steps than luma. If both levels become equal, the block is stored as solid, without a pattern or background value.
   - Quantization steps and block decisions follow an empirical quality curve; they change gradually through qualities 0–99. Quality 100 uses no quantization or block approximation.
   - At quality 0, 2×2 luma samples are averaged, 8×8 macroblocks are used wherever they fit, and chroma blocks are stored as solid colors. At higher qualities, less smoothing is applied and more blocks retain color detail.
   - At quality 100 opaque 8-bit RGB pixels are restored exactly. Transparency and 16-bit inputs are rejected in this mode. For JPEG input this means the decoded 8-bit RGB pixels, not the original JPEG bitstream or metadata. BW mode at quality 100 requires an already grayscale image.

5. **Delta coding**
   - Foreground and background values are stored as byte differences from the preceding value in their respective streams.

6. **Pattern and metadata encoding**
   - Each channel has block size flags, solid/pattern flags, pattern bits, foreground values and background values.
   - Solid blocks have no pattern or background entry.

7. **Bitstream layout**
   - Channels are independent. The header contains dimensions, block sizes and a channel mask; BW mode stores only luma.

8. **Range compression**
   - Each stream is split into blocks of up to 32 KiB, with one frequency table per block. The range coder processes a whole byte per step. Constant blocks store a single repeated byte; incompressible blocks or streams are stored raw when that is smaller.
   - For larger glyphs, background levels can be stored as differences from their foreground levels. The encoder chooses the predictor by estimated range-coded size, then falls back to raw storage if needed; reconstructed pixels stay identical.
   - New files always use the `BRC1` container with a checksum. There is no search across codecs or context models, and Zstd is not used for encoding.
   - Up to four entropy workers process independent streams. Small payloads run serially; `Encoder.Parallel` and `Decoder.Parallel` also control these workers.
   - The decoder still accepts older binary-range and Zstd-based `.babe` files, including mixed range/Zstd `BRC1` files. Older programs may not support byte-range methods 16/17 or the lossless color flag.

9. **Decoding**
   - Decode reverses the process:
     - Decompress range-coded or Zstd streams and restore the block parameters.
     - Reconstruct each block’s two tones and pattern.
     - Stitch the blocks into a full-resolution image and restore RGB using the color transform indicated in the header.
   - PNG export uses standard lossless compression for faster writing. Compared with maximum PNG compression, files can be slightly larger; decoded pixels are identical.

The format remains experimental. See [the BRC1 layout](docs/BRC1.md) for the container specification.

## CLI Utility

Build and run from the repository directory:

```sh
go build -o Babe .
./Babe -s 1.jpg 10 1.png    # Babe smooth
./Babe -t 1.jpg 10 1.png    # Say's cells
./Babe -c 1.jpg 10 1.png    # Babe classic
./Babe 1.babe 1.png         # decode
```

Each writes `1.babe` next to the image and, with a `.png` after it, decodes
it there at once. Without a mode (`-s`, `-t` or `-c`) the program lists
these. Quality is 0–100 (default 70; 100 is lossless for `-s` and `-c`).
Decoding needs no mode: the file says what it is. Add `bw` after the quality
for grayscale.

Learned text/graphics routing is on by default in `-s` below q93
(`-notextnn` turns it off; `-textnn=N` sets its threshold).
It marks 8×8 cells for the cell colour coder (coded within the quality's
tolerance, as screens are) and leaves the rest with the photo tree. Inspect the map with
`go run ./cmd/textmap -input 4.jpg -out /tmp/4-textnn`.
See [training, limitations and timings](docs/TEXTNN.md).

To view a live camera through Babe on macOS, build and open the native
viewer (Go with cgo and Xcode command-line tools required):

```sh
./scripts/build-babecam.sh
open dist/BabeCam.app
```

The window shows the camera through the codec picked in its menu: Babe
(smooth, smooth without the text network, classic), JPEG, WebP, AVIF, HEIC,
JPEG XL (their command-line tools, from Homebrew), Say's terminal cells (as
pictures, or as video sent the way Say sends it), QOI, and video codecs
through ffmpeg (x264, x265, VP8, VP9, SVT-AV1, VideoToolbox H.264 and HEVC,
set up as for a call: no B-frames, a keyframe every 300 frames). Below the
picture: the frames shown a second, the average coded frame, the bytes the
codec sends a second, and SSIM and PSNR of the picture shown against the
camera's frame (luma). The slider selects q0–q100 (q100 is lossless for
Babe). "Глифы Say" draws the decoded picture again as Say's glyphs, its
slider setting the cells' size. The network menu sends every codec through
a simulated path and shows what arrives: 3% loss in bursts; a link of
1000 kbit/s narrowing to 150 for 10 s of every 30; a path switch every 40 s
(1 s of outage, the round trip up to 6 s and back to about 200 ms over some
15 s); or all of these in a 60 s round. Packets wait in the link's queue
(dropped past 1 s), up to 50 ms more one way, and are lost by 1400-byte
fragment. Pictures go a datagram each, a lost one not shown. Say's video
goes in two layers of small packets, so that a loss never stops the
picture: a lower layer of the whole picture at a quarter of the slider's
rows, 15 frames a second, each packet carrying the frame before as well;
and an upper layer at the grid the rate allows, cut into bands of 8 rows,
each band a stream of its own (references, recovery from the newest frame
decoded, acknowledgements after a loss), so a lost packet breaks its band
only, and only until it recovers, the lower layer showing there meanwhile.
The sender keeps a rate, as WebRTC does, from the receiver's reports every
100 ms (a standing queue with less arriving than went cuts it to below what
arrived, heavy loss gently, a clean path raises it); the bands go while its
budget holds, the longest waiting first, and the upper grid fills what the
lower layer leaves of it. The bytes a second shown are the codec's own sent.
The ffmpeg videos go a frame a datagram through the same
receiver, without a way back: a loss shows until the next keyframe. A third
line tells the path and the frames sent, lost, recovered; the quality is of
the picture shown against the camera frame it came from.
`github.com/svanichkin/gocam` selects the
default camera and captures up to 352×288; macOS will ask for camera
permission. The first build downloads the Go module dependencies.

Lossy `-smooth` images are written as BSM4; quality q100 stays lossless.
The image is cut into 64×64 tiles, and each tile into one binary tree shared
by luma and colour: a block is filled with one value per channel (Y, Cb, Cr)
unless that would leave too large an error, in which case it is halved and
each half is treated the same way, down to single pixels. Every block chooses
whether to split into left and right or top and bottom halves, so long thin
blocks can follow edges and strands of hair. Sides of 8 and more can also be
split 1:2:1 (quarter, half, quarter); `-thin` also tries this across sides
of 4 on thin blocks, which helps one-pixel lines in charts and screenshots
but encodes more slowly. Without `-thin`, `-smooth` skips the 1:2:1 splits
and lets textured leaves (16 to 1024 pixels) carry a two-tone mask of one-
or two-pixel cells, enlarged smoothly: about 7% fewer bytes for the same
SSIM and a quarter faster encoding than the full search without textures.
The tree is coded in horizontal bands that decode in parallel; the encoder
chooses about one band per 8 KB of expected stream (from a sample of the
planned tiles), at least one per half megapixel and at most 16, so large
files at high qualities decode up to about 40% faster for about 0.6% more
bytes. Hot loops run as NEON (arm64) or SSE2 (amd64) assembly with the
same results as the Go code; other architectures and `-tags purego` use Go. Film grain is off by default (it lowers PSNR and SSIM): with `-smooth`,
`-grain` codes a model of the source's grain, full up to q50 and fading out
by q66 (without `-smooth` at every quality); `-grain=X` also sets its
strength. `-minside=N` (2 to 32, experimental) keeps luma blocks from
splitting below N pixels: faster, but the quality stops growing above
about q60.

Textured leaves code their masks bit by bit in contexts of the neighbouring
cells, at the leaf's border from the pixels already decoded outside it,
with starting probabilities learnt over a training set: 0.1-4.7% smaller
files at the same pixels, most at q0-14. The decoder smooths small steps
(up to 64 levels) across the borders of textured leaves and classic cells,
and blurs coarse chroma by three quarters of its level step (up to 6
pixels; none from about q30), which hides the coloured rectangles of large
chroma leaves; `-cblur=N` sets that radius (`-1` none) and `-seam=N` the
seam threshold (`-1` none), both when decoding.

The classic mode (without `-smooth`) runs its qualities as a ladder whose
steps are about even in size: q0–q42 are Say's terminal cells (a glyph and
two colours of a frame palette each), from about 200 cells at q0 to one
cell per 4×8 pixels of the picture at q42 (never finer), q43–q99 the
classic blocks' own q15–q99, q100 lossless. The classic blocks' scale
(`-cplain`) is fitted on camera frames and photos: every parameter only
finer as q grows (block size and split threshold, luma and chroma steps of
powers of two, smoothing, chroma solid threshold), q0–q99 evenly by size,
so size and quality grow together on any picture. On camera frames the
ladder spans 240 bytes to lossless; below about 2 KB the classic blocks
blotch the colour, and Say's cells look better there.
Aligned groups of 2×2, 4×4 or 8×8 flat macroblocks of one value (walls,
the sky, a call's background) are coded once (the same pixels): camera
frames 4.4–11.8% smaller at the same quality, screens 1.7–5.3%, photos
about the same, and both coding and decoding faster. The encoder plans the
macroblocks first and does not code the merged ones; older decoders do not
read such files.
The decoder blurs the classic blocks' chroma by a 5×5 box at macroblocks
of 8 and 4 (`Decoder.ClassicChromaBlur`; classic video keeps it as decoded):
the solid chroma blocks' coloured patches go, the chroma's PSNR +2.0–2.6 dB
on camera frames at 3–9.5 KB and +0.9–1.5 dB on Kodak, the luma untouched,
for about 0.13 ms a camera frame.

Measured on 352×288 camera frames (4:2:0, `cmd/laddercurves`, every q,
the best time of 25 runs; data in `docs/charts/camera-curves.csv`, charts by
`scripts/ladder-charts.py`): the ladder encodes in 0.07–0.49 ms and
decodes in 0.03–0.55 ms below lossless, Go's JPEG in 0.69–1.03 and
0.58–0.89 ms. The ladder reaches down to 240 bytes where JPEG stops at
2.3 KB and leads it up to about 3 KB (+3.7 dB luma PSNR at 2.5 KB); from 4
to 12 KB JPEG keeps 2–3 dB more. The smooth mode is ahead of both by size
and quality, at 2–5 ms to encode.

<img src="docs/charts/encode-q.svg" alt="Encoding time by quality" width="49%"> <img src="docs/charts/decode-q.svg" alt="Decoding time by quality" width="49%">
<img src="docs/charts/rd-psnr.svg" alt="Quality by size: PSNR" width="49%"> <img src="docs/charts/rd-ssim.svg" alt="Quality by size: SSIM" width="49%">
<img src="docs/charts/size-q.svg" alt="Frame size by quality" width="49%">

`-hybrid` (experimental) codes noisy 8×8 cells with the classic mode
itself, in a layer of its own ahead of the tree (more cells count as noisy
at higher qualities); the search plans and codes only the rest. The cells'
masks are kept at half resolution, their chroma is one value per
macroblock and the cell map is context coded (each also as its own key:
`-hmask`, `-hcchroma`, `-hcompact`). The masks are context coded with
learnt starting probabilities and the neighbouring cells' masks; 8×8 masks
within 3 bits of one of 256 frequent masks take that mask; first values are
predicted from the decoded pixels around (2-16% smaller files).
`-hblock=M[:S]` sets the layer's block sides (8, 4 or 2, S dividing M),
`-nohmask` keeps full-resolution masks. On the 40 MP benchmark photo q61 it
gives the classic mode's size and quality at about its speed; on ordinary
photos the files are larger than `-smooth` at the same PSNR, but the edges
of hair and beards stay crisper at low sizes. Classic-mode experiments
(each off by default): `-csolid=c` keeps a two-tone luma block only when it
pays (c = 1 is best), `-cchroma` one chroma value per macroblock, `-cctx`
context-coded streams, `-cmask` context-coded masks, `-cpred` block values
predicted from the decoded pixels around them (the JPEG-LS median at the
block's corner; a two-tone block's second value from its first): the same
pixels, files 1-14% smaller on photos and 3-25% on screens (most from q70
up), encoding and decoding 30-65% slower; `-cglyph` draws two-tone 8x8
blocks with two 4x8 tiles from Say's 64 glyph shapes (and their inverses),
storing only the tiles' numbers (files 16-25% smaller at q0, better than
the plain mode at the same size from q0 to q10 by PSNR); `-cdown=f` codes
the picture at 1/f of its size and enlarges it back, cells f times larger,
for sizes below the mode's lowest quality; `-csay=s` codes the picture as
one frame of Say's cells of about 4s x 8s pixels, never finer than 4x8
(the ladder's q0–q11); `-cchromaq=N` holds the chroma at quality N below the quality (from
q15 to q40 the mode's bytes otherwise go to the chroma while the luma
stays: at q30 on camera frames 39% smaller for the same luma).

Edge curves are off by default: at the same bytes they lost to the tree at
every quality measured (PSNR, SSIM and GMSD on Kodak and a portrait), and
in video they only disturb. With `-smooth`, `-curves` adds them below q15
(100 bytes of curves up to q10, falling to none at q15), where they keep
the outline of an ear or a nose in the smallest pictures.

Edge curves (experimental, `-smooth`): `-curves=N` (1 main to 4 detailed)
finds the luma edges, codes them as curves with the colours on both sides
(levels 1-3 as fixed steps and turns, level 4 as points; colours against
the decoded tree) and draws them over the decoded image, which keeps the
outlines of ears, noses and hair at the lowest sizes. Level 4 keeps curves
with a luma step of at least 20 across them; `-curveout` keeps only the
outer curves, those seen from the image's border. `-curvecells=N` codes the
cells the curves pass through as classic glyphs instead, and `-curvew=W[:L]`
weighs the tree's errors there W times; neither stores the curves.

`-stats` prints what the file holds: its sections exactly and, inside the
context-coded streams, each kind of symbol's share.

The [hybrid audit](docs/HYBRID_AUDIT.md) measures a further pixel-preserving storage
optimization: on `benchmark.jpg` q50, 3.7% fewer bytes, 25% less encoding
time and 16% less decoding time, with identical pixels (three paired
trials). It also documents the updated hybrid-layer flags and reproducible
codec-only measurements.
The encoder does not try a split direction that a
table of the full search's choices (by block shape, how much each cut
reduces the error, and quality) finds needed in under 20% of such blocks of
32 pixels and more; this makes encoding about a fifth faster for files
about 1-2% larger at the same quality. A block is a split candidate
when its mean squared error is too large, or when any pixel of a slightly
smoothed copy deviates too far; larger blocks are checked more strictly. The
encoder then keeps a split only when the error it removes pays for its bits,
and drops splits whose halves would get the same values. Leaf values are
predicted from the decoded pixels above and to the left; a leaf keeps the
prediction when its exact value would not pay for its bits, and a leaf never
repeats the luma of its leaf sibling, which the coder exploits. The stream
holds only the split bits, the directions and the value corrections; for
coarse steps a small palette after the header moves the levels to where the
image's values are. The
decoder then builds a vertex map,
one value per point where block corners meet (the mean of the four pixels
around it), and draws every block as a gradient through the vertices on its
sides, so blocks join without steps or seams (where two neighbouring
blocks differ by at most 16 levels, their shared side passes through their
mean instead, so they do not join through a band of their surroundings); single pixels stay as they
are. Colour edges are finally aligned with luma. `-glyphs-only` shows only
luma and `-vertices` the vertex map. Add `-bsm3` for BSM3 or `-bsm2` for the
earlier BSM2 container (the `-optimize` options below apply to BSM2).
See [docs/BSM4_EXPERIMENTS.md](docs/BSM4_EXPERIMENTS.md) for what was measured.
Decoding recognises every format.

`-smooth` stores selective source corners and combines corner gradients,
low-contrast glyph smoothing and a gradual correction near block boundaries.
It leaves luma glyphs of 4×4 and smaller unchanged during smoothing, and uses
each color channel's block sizes when reconstructing larger glyphs. A selected
large gradient replaces the luma representation for its entire area. It can soften real
low-contrast details. The option must also be specified when decoding; an
existing lossy file must contain stored corners (BSM2, BSM1, BGC1, BGC2 or BGC3). Lossless q100
is unchanged. In Go, set `Encoder.SparseCorners = true`,
`Encoder.CornerMinSize = 5` and `Decoder.Smooth = true`.

For 4×4 and 8×8 macroblocks, `-smooth` images use the
`BSM2` container. It reconstructs the same glyphs, corners and gradients as the
earlier wrappers, but codes them with adaptive binary range coding and
context models: pattern bits use their neighbours and the reconstructed
pixels across the glyph border, levels are predicted from neighbouring
pixels, and corner flags depend on whether the decoded neighbourhood already
predicts the corner. BSM2 omits luma glyphs beneath selected gradients: the
encoder skips their analysis and the decoder derives their baseline from the
gradient. Corner eligibility uses the block partition directly, avoiding full
size maps and an intermediate BRC1 payload. Decoded pixels remain identical.
Channels are coded in independent horizontal
bands, so encoding and decoding run in parallel. Higher qualities (2×2
macroblocks) keep the BRC1-based wrappers, which decode faster there. Set
`Encoder.LegacySmooth` to write the earlier wrappers at every quality; all of
them and BSM1 remain readable. See [the BSM2 layout](docs/BRC1.md#bsm2-smooth-container)
and [measurements against BSM1](docs/performance.md#implicit-gradient-glyphs-and-direct-corner-layout).

By default, `-smooth` also stores the pattern of each macroblock-sized
two-tone glyph at a smaller size when that costs little accuracy: an 8×8
pattern as 8×8, 4×4 or 2×2, and a 4×4 pattern as 4×4 or 2×2. The decoder
enlarges it with bilinear blending, which softens the boundary. The encoder
chooses per glyph by squared error plus a bit cost that grows with the
quality's quantization step. On the sample images this saves about 8–9% of
bytes at equal PSNR and 4–5% at equal SSIM; at the same quality setting files
are typically 2–13% smaller. Encoding takes about 8–14% longer. Choose the
sizes by hand with `-optimize`:

```sh
./Babe -s 1.jpg 10 -bsm2 -optimize none 1.png     # full patterns, as before
./Babe -s 1.jpg 10 -bsm2 -optimize 8_4 1.png      # every 8x8 pattern as 4x4
./Babe -s 1.jpg 10 -bsm2 -optimize 8_4@10 4_2@5   # only boundaries of at most 10 / 5 pixel edges
```

Supported pairs are `8_4`, `8_2` and `4_2` (there are no 16×16 glyphs; larger
areas use gradients). By default `-smooth` also lets two-tone glyphs store their
boundary as a straight line between two points on the glyph's border,
rendered with anti-aliased edges. On the sample images this saves about
1.5–2% at equal PSNR below quality 21 and little above, and makes encoding
about 50% slower. `-optimize nolines` turns lines off, `-optimize none` turns
off both lines and smaller masks, and `-optimize lines` adds lines to
explicit sizes such as `8_4`. In Go, set `Encoder.GlyphDownscaleAuto`, or
`Encoder.GlyphDownscale` and `Encoder.GlyphDownscaleEdge`. Older decoders
cannot read files with downscaled patterns.

With 8×8 macroblocks (quality below 21), `-smooth` decoding also aligns
colour edges with luma edges. A chroma block there is usually a single colour,
so where a luma edge crosses it, one side would take the other side's hue,
leaving coloured bands and protruding rectangles along the edge. The decoder
applies a guided filter (radius 3) that models chroma as a linear function of
luma in each small window. This changes no stored data; on the sample images
it saves about 2.6% at equal RGB PSNR and 3.7% at equal chroma PSNR, and adds
roughly 8–18 ms to decoding a 1920×1080 image.

Corner and glyph smoothing need 8×8 macroblocks. For 4×4 macroblocks
(qualities 21–50), `-smooth` decoding instead removes the block grid in flat
areas: each 4×4 cell whose values span at most 30 levels is shifted towards a
bilinear interpolation of its neighbours' mean levels, when those differ by at
most 10. Patterns inside the cells are kept; strong steps and high-contrast
cells are left alone. This changes no stored data. It is a visual choice:
block means are accurate, so it costs about 0.18 dB PSNR and 0.002 SSIM on
the sample images, and a few milliseconds of decoding per megapixel.

The earlier selective corners use BGC2 or the compact BGC3 representation,
whichever is smaller. BGC3 separates flags and per-channel residuals for range
coding; both reconstruct the same pixels. Luma corners entirely covered by
selected large gradients are omitted when they cannot affect neighbouring glyphs.

When encoding lossy images, `-smooth` also tries large luminance gradients
from 16×16 up to 256×256. The encoder fits each candidate to the source and splits
areas with excessive error into smaller candidates, leaving details to normal
glyphs. Neighbouring gradient blocks share boundary vertices on a 16-pixel grid,
including intermediate vertices where blocks of different sizes meet. The
decoder interpolates each block using its boundary vertices; small mismatches
against ordinary glyphs are faded into the gradient. This experimental representation uses `BSM2` (or a `BGG3` wrapper) and is decoded
automatically; older BABE decoders cannot read BSM2. The BGG3 fallback still
stores constant base glyphs under gradients; BSM2 makes those glyphs implicit.
Stored vertices can still increase file size relative to encoding without `-smooth`. Gradient selection currently uses
fixed error limits, not an exact rate–distortion search. The experiment is
disabled for lossless q100. In Go, enable it with `Encoder.LargeGradients`.

Gradient reconstruction reuses boundary samples, and 8×8 smoothing works
within each glyph instead of copying the full luma plane. See the
[speed and size measurements](docs/performance.md#gradient-and-glyph-reuse-with-contrast-coding)
for comparisons against the previous implementation with identical decoded pixels.

To inspect the stored glyphs without color, render the first channel as
grayscale:

```sh
./Babe -s 1.jpg 10 -bsm2 -glyphs-only 1-glyphs-only.png
./Babe 1.babe -glyphs-only
```

This displays the raw reconstructed luma channel before the experimental
corner gradient and glyph blending. It retains the glyphs' brightness levels;
it is not a binary mask. For lossless q100, the first channel is green rather
than luma, so this diagnostic view intentionally does not reproduce RGB.
In Go use `Decoder.GlyphsOnly`.

### Encode an image → `.babe`

```
./Babe -s input.jpg
```

Produces `input.babe` (`-t` for Say's cells, `-c` for the classic mode).

Default quality is **70**. Lower quality prioritizes smaller files; **100**
uses lossless mode for opaque 8-bit RGB images. The scale is calibrated for a
more even size progression on several photos, but it is not a target file size:
content, block boundaries and entropy coding can make individual steps uneven.
Perceptual quality cannot be guaranteed to progress linearly, and q100 uses a
different lossless color transform. Numeric qualities 1–99 produce different
results than earlier versions.

Specify a custom quality (0–100):

```
./Babe -s input.jpg 5
```

### Decode `.babe` → PNG

```
./Babe input.babe
```

Produces:

```
input.png
```

## API Usage

### Encode

```go
comp, err := Encode(img, quality, false)
if err != nil {
    // handle error
}
```

### Decode

```go
img, err := Decode(compData, false)
if err != nil {
    // handle error
}
```

`Decode` returns a standard `image.Image`.


## Status

This codec is currently experimental.
Format details, quality tuning, and performance optimizations are still evolving.

In-memory BABE encoder/decoder timings and size tradeoffs are recorded in [the speed measurements](docs/performance.md).

## Quality scale

BABE's quality scale was tuned for a more even size progression across several
photos, but neither file size nor perceived quality is guaranteed to change
linearly. Depending on the image, a higher quality can even yield a smaller
file. The lossless q100 uses a different color transform and preserves opaque
8-bit RGB exactly. See [quality measurements](docs/performance.md#quality-scale)
for the method and limitations.

```sh
go run ./cmd/qualitycurve -input samples/source.jpg > /tmp/babe-quality.csv
```

With `-smooth`, q0-q10 reach below the rest of the scale for very small
files: the split thresholds keep growing at the coarsest level steps, so a
320×320 portrait takes about 170 bytes at q0, 250 at q4 and 500 at q10;
q10-q100 cover the earlier q0-q100.

## Benchmark comparison

### Lossless: complete encode/decode cycle

All codecs and JPEG XL settings received the same decoded 5152×7728 opaque 8-bit RGB image.
Each measurement is a complete encode followed by a decode, with separate
processes and disk I/O included. After warm-up, three rounds were run in
shuffled order and every decoded image was checked pixel-for-pixel. The table
shows medians; the full-cycle time is measured directly, not added from the
separate encode and decode medians. CPU time sums all process threads, and
peak RSS is the largest individual process peak in the cycle.

| Lossless format | Encode | Decode | Full cycle | CPU / cycle | Peak RSS | Size |
|---|---:|---:|---:|---:|---:|---:|
| BABE q100 | 0.581 s | 0.586 s | 1.177 s | 1.978 s | 675.1 MiB | 44.09 MB |
| QOI | 1.249 s | 0.537 s | 1.787 s | 1.711 s | 316.6 MiB | 78.98 MB |
| JPEG XL, effort 1 | 0.136 s | 0.210 s | 0.345 s | 1.320 s | 470.2 MiB | 48.87 MB |
| JPEG XL, effort 5 | 3.619 s | 1.004 s | 5.051 s | 27.192 s | 780.8 MiB | 42.06 MB |
| PNG + OxiPNG | 12.426 s | 1.101 s | 13.526 s | 17.315 s | 819.2 MiB | 64.77 MB |
| WebP | 15.336 s | 0.644 s | 15.967 s | 15.473 s | 1149.2 MiB | 47.93 MB |

JPEG XL used distance 0 at efforts 1 and 5; WebP used lossless mode, quality 75,
method 4; PNG used Go's PNG encoder followed by OxiPNG `-o2`. These settings
affect both size and speed. Times include process startup and PPM input/output;
the image and settings differ from the JPEG comparison below. See
[methodology and per-round results](docs/performance.md#lossless-cli-comparison).

### JPEG and BABE at comparable sizes

The same 800×572 [source image](samples/source.jpg) was decoded to opaque RGB
and encoded by Go's JPEG encoder and BABE. Quality settings were selected for
similar encoded sizes **on this image**; equal quality numbers do not imply
equal size or visual quality. PSNR compares decoded RGB against the decoded
source (which is itself a JPEG); higher PSNR does not always mean a better
perceptual result.

Each time is a median of three complete encode/decode cycles after warm-up,
with process startup and disk I/O included. CPU is user plus system time across
threads; peak RSS is the highest individual process peak in the cycle. The
image is small, so process and file overhead account for a substantial portion
of these timings. The machine was heavily loaded during the latest run and
individual cycle times varied; see [per-round data and methodology](docs/performance.md#jpeg-at-comparable-sizes).

| Size target | Format and setting | Encoded size | RGB PSNR | Encode | Decode | Full cycle | CPU / cycle | Peak RSS |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Small | JPEG q1 | 9,256 B | 21.73 dB | 0.0134 s | 0.0127 s | 0.0258 s | 0.0227 s | 7.3 MiB |
| Small | BABE q0 | 8,843 B | 23.91 dB | 0.0106 s | 0.0106 s | 0.0213 s | 0.0244 s | 9.5 MiB |
| Medium | JPEG q80 | 71,042 B | 35.40 dB | 0.0163 s | 0.0138 s | 0.0297 s | 0.0257 s | 7.3 MiB |
| Medium | BABE q17 | 71,960 B | 30.47 dB | 0.0112 s | 0.0110 s | 0.0225 s | 0.0265 s | 9.8 MiB |

### Visual comparison

Click an image to inspect it at full resolution. JPEG previews are the encoded
JPEG files. BABE previews are decoded pixels saved losslessly as PNG; the
sizes above refer to the `.babe` bitstreams, not these PNG previews.

**Small:** JPEG q1 (9,256 B) on the left; BABE q0 (8,843 B) on the right.
BABE is 4.5% smaller.

<a href="samples/jpeg-q1.jpg"><img src="samples/jpeg-q1.jpg" alt="JPEG q1" width="49%"></a>
<a href="samples/babe-q0.png"><img src="samples/babe-q0.png" alt="BABE q0" width="49%"></a>

**Medium:** JPEG q80 (71,042 B) on the left; BABE q17 (71,960 B) on the right.
BABE is 1.3% larger. JPEG has higher PSNR on this image at these sizes.

<a href="samples/jpeg-q80.jpg"><img src="samples/jpeg-q80.jpg" alt="JPEG q80" width="49%"></a>
<a href="samples/babe-q17.png"><img src="samples/babe-q17.png" alt="BABE q17" width="49%"></a>

Recreate the images and size/PSNR figures with:

```sh
go run ./cmd/compareimages -input samples/source.jpg -out samples -jpeg-quality 1 -babe-quality 0
go run ./cmd/compareimages -input samples/source.jpg -out samples -jpeg-quality 80 -babe-quality 17
```

## License

MIT
