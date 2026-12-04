# Babe

**Babe** is an experimental image and video codec in Go with three modes:

| Mode | Key | Format | What it is |
|---|---|---|---|
| **split** | `-s` | BSP1 | an error-split binary tree of filled blocks drawn smoothly between their corners: the most compact (photos, screens, calls) |
| **block** | `-b` | BBL1 | blocks on a grid, solid or two-tone: the fastest, about twice as fast as Go's JPEG to decode a camera frame |
| **text** | `-t` | BTX1 | Text cells, a glyph and two colours each: the smallest pictures, from about 200 bytes |

Compare it with JPEG, WebP, AVIF and JPEG XL at equal quality or size in your
browser: https://svanichkin.github.io/Babe/, and its video with the browser's
H.264, VP8, VP9 and AV1, live and through a simulated network:
https://svanichkin.github.io/Babe/video.html (`scripts/site.command` runs both
locally).

Quality runs 0–100; q100 is lossless in split and block (opaque 8-bit RGB).
Hot loops run as NEON (arm64) or SSE2 (amd64) assembly with the same results
as the Go code; other architectures and `-tags purego` use Go. The formats are
still changing: files of one build need not decode in another.

## Command line

```sh
go build -o Babe .
./Babe -s 1.jpg 10 1.png    # split
./Babe -b 1.jpg 10 1.png    # block
./Babe -t 1.jpg 10 1.png    # text
./Babe 1.babe 1.png         # decode
```

Each writes `1.babe` next to the image and, with a `.png` after it, decodes
it there at once. Without a mode the program lists these. Quality is 0–100
(default 70). Decoding needs no mode: the file says what it is. Add `bw`
after the quality for grayscale.

## Go

```go
e := babe.NewEncoder()
e.Mode = babe.ModeSplit // ModeBlock (the zero value), ModeSplit, ModeText
data, err := e.Encode(img, quality, false)

d := babe.NewDecoder()
pic, err := d.Decode(data, false)     // *image.RGBA
native, err := d.DecodeNative(data)   // *image.YCbCr where the decoder holds planes, else *image.RGBA
```

`DecodeNative` hands over the decoder's Y, Cb and Cr planes (4:4:4, full
range) when they convert exactly into what `Decode` gives (block, text,
split without exact cell colours), so that whoever shows the picture lets
the GPU convert it. Video: `NewSplitVideoEncoder` / `NewSplitVideoDecoder`
(split frames copying blocks of the reference, as a call sends them) and
`NewBlockVideoEncoder` / `NewBlockVideoDecoder`. The encoder's buffers are
reused: a file is valid until the encoder's next `Encode`, a picture until
the decoder's next `Decode`.

## C

`libbabe` is Babe as a shared library (`.so`, `.dylib`, `.dll`) for pictures in
any mode; the archives with `babe.h` and the licences are in the releases.
`sh scripts/build-lib.sh` builds it for your machine in `dist/lib` (Go and a C
compiler needed) and runs its test.

```c
#include "babe.h"

uint8_t *file, *pic;
size_t size;
int w2, h2;
char *err = NULL;
if (babe_encode(rgba, w, h, 0, BABE_SPLIT, 50, 0, &file, &size, &err)) {
    fprintf(stderr, "%s\n", err);
    babe_free(err);
    return 1;
}
if (!babe_decode(file, size, &pic, &w2, &h2, &err)) {
    /* pic: RGBA, 4*w2 bytes a row */
    babe_free(pic);
}
babe_free(file);
```

Link with `-lbabe`. Every call is safe from several threads; the rest is in
`babe.h`.

## Split

Lossy split images are written as BSP1; quality q100 stays lossless.
The image is cut into 64×64 tiles, and each tile into one binary tree shared
by luma and colour: a block is filled with one value per channel (Y, Cb, Cr)
unless that would leave too large an error, in which case it is halved and
each half is treated the same way, down to single pixels. Every block chooses
whether to split into left and right or top and bottom halves, so long thin
blocks can follow edges and strands of hair. Sides of 8 and more can also be
split 1:2:1 (quarter, half, quarter); `-thin` also tries this across sides
of 4 on thin blocks, which helps one-pixel lines in charts and screenshots
but encodes more slowly. Without `-thin`, split skips the 1:2:1 splits
and lets textured leaves (16 to 1024 pixels) carry a two-tone mask of one-
or two-pixel cells, enlarged smoothly: about 7% fewer bytes for the same
SSIM and a quarter faster encoding than the full search without textures.
The tree is coded in horizontal bands that decode in parallel; the encoder
chooses about one band per 8 KB of expected stream (from a sample of the
planned tiles), at least one per half megapixel and at most 16, so large
files at high qualities decode up to about 40% faster for about 0.6% more
bytes. Hot loops run as NEON (arm64) or SSE2 (amd64) assembly with the
same results as the Go code; other architectures and `-tags purego` use Go. Film grain is off by default (it lowers PSNR and SSIM): with split,
`-grain` codes a model of the source's grain, full up to q50 and fading out
by q66 (without split at every quality); `-grain=X` also sets its
strength. `-minside=N` (2 to 32, experimental) keeps luma blocks from
splitting below N pixels: faster, but the quality stops growing above
about q60.

Textured leaves code their masks bit by bit in contexts of the neighbouring
cells, at the leaf's border from the pixels already decoded outside it,
with starting probabilities learnt over a training set: 0.1-4.7% smaller
files at the same pixels, most at q0-14. The decoder smooths small steps
(up to 64 levels) across the borders of textured leaves and block cells,
and blurs coarse chroma by three quarters of its level step (up to 6
pixels; none from about q30), which hides the coloured rectangles of large
chroma leaves; `-cblur=N` sets that radius (`-1` none) and `-seam=N` the
seam threshold (`-1` none), both when decoding.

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
luma and `-vertices` the vertex map.
See [docs/BSP1_EXPERIMENTS.md](docs/BSP1_EXPERIMENTS.md) for what was measured.

Learned text/graphics routing is on by default in `-s` below q93
(`-notextnn` turns it off; `-textnn=N` sets its threshold).
It marks 8×8 cells for the cell colour coder (coded within the quality's
tolerance, as screens are) and leaves the rest with the photo tree. Inspect the map with
`go run ./cmd/textmap -input 4.jpg -out /tmp/4-textnn`.
See [training, limitations and timings](docs/TEXTNN.md).

With split, q0-q10 reach below the rest of the scale for very small
files: the split thresholds keep growing at the coarsest level steps, so a
320×320 portrait takes about 170 bytes at q0, 250 at q4 and 500 at q10;
q10-q100 cover the earlier q0-q100.

`-hybrid` (experimental) codes noisy 8×8 cells with the block mode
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
gives the block mode's size and quality at about its speed; on ordinary
photos the files are larger than split at the same PSNR, but the edges
of hair and beards stay crisper at low sizes.

Edge curves are off by default: at the same bytes they lost to the tree at
every quality measured (PSNR, SSIM and GMSD on Kodak and a portrait), and
in video they only disturb. With split, `-curves` adds them below q15
(100 bytes of curves up to q10, falling to none at q15), where they keep
the outline of an ear or a nose in the smallest pictures.

Edge curves (experimental, split): `-curves=N` (1 main to 4 detailed)
finds the luma edges, codes them as curves with the colours on both sides
(levels 1-3 as fixed steps and turns, level 4 as points; colours against
the decoded tree) and draws them over the decoded image, which keeps the
outlines of ears, noses and hair at the lowest sizes. Level 4 keeps curves
with a luma step of at least 20 across them; `-curveout` keeps only the
outer curves, those seen from the image's border. `-curvecells=N` codes the
cells the curves pass through as block glyphs instead, and `-curvew=W[:L]`
weighs the tree's errors there W times; neither stores the curves.

`-stats` prints what the file holds: its sections exactly and, inside the
context-coded streams, each kind of symbol's share.

## Block

The picture is converted to Y, Cb and Cr and each channel is cut into
macroblocks (8, 4 or 2 pixels by quality), each coded whole or as four small
blocks; a block is solid (one value) or two-tone (two values and a mask).
Values are delta coded, every stream is range coded by bytes with a model per
32 KB (or by the delta before), and the streams of the channels are packed in
the BBL1 container ([layout](docs/BLOCK_FORMAT.md)). At q100 the channels are `G`,
`B-G` and `R-G` (reversible) on 2×2 macroblocks of single pixels: opaque
8-bit RGB is kept exactly (transparency and 16-bit input are refused).

The scale (q0–q99) is fitted on camera frames and photos: every parameter
only finer as q grows (block size and split threshold, luma and chroma steps
of powers of two, low-quality luma smoothing, chroma solid threshold), q0–q99
evenly by size. Below about 2 KB block's blocks blotch the colour and the
text cells (`-t`, a codec of their own) look better.

Aligned groups of 2×2, 4×4 or 8×8 flat macroblocks of one value (walls,
the sky, a call's background) are coded once, with the same pixels: camera
frames 4.4–11.8% smaller at the same quality, screens 1.7–5.3%, photos about
the same. The encoder plans the macroblocks first and does not code the
merged ones; the decoder fills a group at once. The decoder writes each
channel into a plane of its own (masks four pixels a word by a table), blurs
the chroma by a 5×5 box at macroblocks of 8 and 4 (`Decoder.BlockChromaBlur`;
the solid chroma blocks' coloured patches go: chroma PSNR +2.0–2.6 dB on
camera frames at 3–9.5 KB, +0.9–1.5 dB on Kodak, the luma untouched), and
converts to RGBA in one pass. Where four blocks meet, the luma is drawn
toward their mean in a rhombus fading out (radius 3 among 8×8 blocks, 1
beside 4×4; an edge left; drawn as the luma is decoded): the staircase of
flat blocks rounds off, +0.56 dB luma at q0 on camera frames, +0.2–0.5 dB
at q5–q30, Kodak +0.45 at q0, the files the same. A 352×198 frame of a
video call decodes in about 0.20–0.49 ms and codes in 0.24–0.53 ms at
q0–q70 (1.9–23 KB), against 0.42–0.59 and 0.73–0.92 ms for Go's JPEG. At
2.8 KB block is about level with JPEG (0.4 dB under); from 4 to 13 KB JPEG
keeps 1.6–3.5 dB more luma PSNR. Text goes below block's q0: 0.6–3.9 KB on
the same frames (19.5–24.3 dB), coded in 0.13–0.50 ms and decoded in
0.06–0.30 ms.
Below, block, text, split and JPEG each on its own scale on four frames of
Xiph's video calls (public domain; `tests/xiphstills.sh`, then
`tests/ladder.sh`, best of 5 runs; the load 3–4 on 8 cores, 2026-12-01).
Kodak and video are under [Benchmark comparison](#benchmark-comparison).

<img src="docs/charts/encode-q.svg" alt="Encoding time by quality" width="49%"> <img src="docs/charts/decode-q.svg" alt="Decoding time by quality" width="49%">
<img src="docs/charts/rd-psnr.svg" alt="Quality by size: PSNR" width="49%"> <img src="docs/charts/rd-ssim.svg" alt="Quality by size: SSIM" width="49%">

Block experiments (each off by default): `-csolid=c` keeps a two-tone luma
block only when it pays, `-cchroma` one chroma value per macroblock, `-cctx`
context-coded streams, `-cmask` context-coded masks, `-cpred` block values
predicted from the decoded pixels around them (files 1–14% smaller on photos,
3–25% on screens, coding and decoding 30–65% slower), `-cglyph` two-tone 8×8
blocks as two 4×8 tiles of the text's glyph shapes, `-ctext=s` the picture as one
frame of text cells of about 4s×8s pixels, `-cchromaq=N` the chroma held at
quality N below the quality.

## Text

The picture as one frame of text cells:
each cell of 4×8 pixels or more a glyph of 64 shapes and two colours of a
frame palette. `-t` stretches the quality over the cells' sizes, from about
200 cells at q0 to the picture's 4×8 cells at q100. Decoding draws the cells
row by row (and `DecodeNative` hands them over as planes).

## Tests

`tests/` holds the tools and scripts that check and measure the codec: files
and pixels against a commit, timing in an order that load cannot favour,
memory, video, the curves against JPEG. See [tests/README.md](tests/README.md).
The experiments and their numbers are in
[docs/BSP1_EXPERIMENTS.md](docs/BSP1_EXPERIMENTS.md), what is left to do in
[docs/BSP1_BACKLOG.md](docs/BSP1_BACKLOG.md).

## Benchmark comparison

Measured 2026-12-04 on an Apple M3 (8 cores) with a load of 3–13, much of
it the measurement's own threads: sizes and PSNR do not depend on it, the
times may be some tens of per cent high. All the curves, with each codec
shown or hidden, are on the [charts page](https://svanichkin.github.io/Babe/charts.html).

### Curves: photos and a call

The same curves as the video calls' frames above on the 24 Kodak photos
(768×512, each as a 4:2:0 frame; `cmd/laddercurves`, best of 5 runs, the
codecs' own threads), with WebP (cwebp), AVIF (avifenc, aom), JPEG XL (cjxl)
and HEIC (heif-enc, x265) through their command-line tools (the processes'
start taken off, their decoders writing raw pictures). At 0.25 / 0.5 / 1 / 2
bits a pixel split gives 28.8 / 31.4 / 34.9 / 39.0 dB of luma PSNR, block
26.3 / 29.0 / 31.0 / 36.0, JPEG 26.5 / 30.3 / 34.0 / 39.0, WebP 29.4 / 32.4 /
36.7 / 42.2, JPEG XL 27.7 / 32.1 / 36.4 / 42.2, AVIF 30.2 / 33.4 / 37.5 /
43.4 and HEIC 30.9 / 34.3 / 38.7 / 44.4: split is ahead of JPEG up to 1 bit
a pixel and 1–5 dB under the newer codecs. Split codes in 11–37 ms (q10–q90)
and decodes in 2.8–17 ms; block codes its 14–230 KB in 1–3 ms and decodes
them in 0.7–5.2 ms, JPEG in 4.5–6.5 and 2.5–4.3 ms; WebP codes in 22–35 ms,
AVIF 31–87, JPEG XL 59–86, HEIC 53–353, and they decode in 3–47 ms. Text
spans 0.9–13 KB (21.1–25.0 dB) in 0.25–0.9 ms to code and 0.13–0.5 ms to
decode.

<img src="docs/charts/kodak/rd-psnr.svg" alt="Kodak: quality by size, PSNR" width="49%"> <img src="docs/charts/kodak/rd-ssim.svg" alt="Kodak: quality by size, SSIM" width="49%">
<img src="docs/charts/kodak/encode-q.svg" alt="Kodak: encoding time by quality" width="49%"> <img src="docs/charts/kodak/decode-q.svg" alt="Kodak: decoding time by quality" width="49%">

Video: 300 frames of Xiph's Johnny (a video call, public domain; 352×198,
4:2:0, 30 frames a second; `tests/xiphframes.sh`) through Babe split video,
Babe block video and Babe text video (all three as BabeCam runs them), and
x264, x265, VP9 and SVT-AV1 through ffmpeg (no B-frames, no lookahead, a
keyframe every 300 frames, crf from the quality), all in one thread
(`cmd/videocurves`; ffmpeg's CPU time less that of copying the raw frames
through it). Split video is ahead of x264 at the lowest rates (5 kbit/s:
25.5 dB against x264's 24.0 at its lowest, 5.3; 10 kbit/s: 28.6 against 27.7)
and level with it near 15–20 kbit/s; above that x264 keeps 1–1.6 dB more.
VP9 and AV1 go no lower than some 14 kbit/s; from there they and x265 lead,
0.6–2.6 dB over split. Block video is 3–8 dB under x264. Text video spans
6.5–36 kbit/s at 20.7–23.4 dB (its cells hold through the camera's noise,
unchanged frames are not sent), coded in 0.12–0.35 ms a frame and decoded
in under 0.03 ms. Split video codes in 0.45–18 ms a frame (x264 0.12–1.1,
VP9 and AV1 0.3–0.9, x265 0.8–7.9) and decodes in 0.12–5.4 ms (x264
0.02–0.7); block video codes in 0.25–2.3 ms and decodes in 0.02–0.7 ms. The
same against the browser's own codecs, live and through a simulated
network, is on the
[video page](https://svanichkin.github.io/Babe/video.html).

<img src="docs/charts/video/rd-psnr.svg" alt="Video: quality by bitrate, PSNR" width="49%"> <img src="docs/charts/video/rd-ssim.svg" alt="Video: quality by bitrate, SSIM" width="49%">
<img src="docs/charts/video/encode.svg" alt="Video: encoding time by bitrate" width="49%"> <img src="docs/charts/video/decode.svg" alt="Video: decoding time by bitrate" width="49%">

### Pictures at the same size

GB82's girl (576×576, CC0) through Babe's three modes, Go's JPEG, WebP
(cwebp 1.6, method 4) and AVIF (avifenc 1.4, libaom, speed 6, 4:2:0), each
at its highest quality whose file fits the size (`cmd/compareimages`; RGB
PSNR against the picture). On photos WebP and AVIF are ahead of Babe at the
same size; split is ahead of Go's JPEG and of block. The
[pictures page](https://svanichkin.github.io/Babe/) does the same with any
picture in the browser.

| 6 KB |  Setting | Bytes | RGB PSNR |
|---|---:|---:|---:|
| Babe split | q21 | 5574 | 27.42 dB |
| Babe block | q0 | 5862 | 25.15 dB |
| Babe text | q77 | 5871 | 23.14 dB |
| JPEG (Go) | q1 | 7137 (its smallest) | 22.71 dB |
| WebP (cwebp, method 4) | q2 | 5858 | 28.52 dB |
| AVIF (avifenc, speed 6) | q21 | 5775 | 29.99 dB |

| 20 KB |  Setting | Bytes | RGB PSNR |
|---|---:|---:|---:|
| Babe split | q47 | 19041 | 31.62 dB |
| Babe block | q21 | 19437 | 29.32 dB |
| Babe text | q100 | 13984 | 26.07 dB |
| JPEG (Go) | q28 | 19999 | 30.71 dB |
| WebP (cwebp, method 4) | q58 | 19728 | 34.04 dB |
| AVIF (avifenc, speed 6) | q55 | 19959 | 35.28 dB |

Click a picture for it at full size; Babe's, WebP's and AVIF's are what
they decode to, saved as PNG (the sizes are those of their files beside
them in `samples/`).

**6 KB:** Babe split, block and text; JPEG, WebP and AVIF.

<a href="samples/girl-6k/split.png"><img src="samples/girl-6k/split.png" alt="Babe split, 6 KB" width="32%"></a> <a href="samples/girl-6k/block.png"><img src="samples/girl-6k/block.png" alt="Babe block, 6 KB" width="32%"></a> <a href="samples/girl-6k/text.png"><img src="samples/girl-6k/text.png" alt="Babe text, 6 KB" width="32%"></a>
<a href="samples/girl-6k/jpeg.jpg"><img src="samples/girl-6k/jpeg.jpg" alt="JPEG, 7 KB" width="32%"></a> <a href="samples/girl-6k/webp.png"><img src="samples/girl-6k/webp.png" alt="WebP, 6 KB" width="32%"></a> <a href="samples/girl-6k/avif.png"><img src="samples/girl-6k/avif.png" alt="AVIF, 6 KB" width="32%"></a>

**20 KB:** the same.

<a href="samples/girl-20k/split.png"><img src="samples/girl-20k/split.png" alt="Babe split, 20 KB" width="32%"></a> <a href="samples/girl-20k/block.png"><img src="samples/girl-20k/block.png" alt="Babe block, 20 KB" width="32%"></a> <a href="samples/girl-20k/text.png"><img src="samples/girl-20k/text.png" alt="Babe text, 14 KB" width="32%"></a>
<a href="samples/girl-20k/jpeg.jpg"><img src="samples/girl-20k/jpeg.jpg" alt="JPEG, 20 KB" width="32%"></a> <a href="samples/girl-20k/webp.png"><img src="samples/girl-20k/webp.png" alt="WebP, 20 KB" width="32%"></a> <a href="samples/girl-20k/avif.png"><img src="samples/girl-20k/avif.png" alt="AVIF, 20 KB" width="32%"></a>

Again with:

```sh
go run ./cmd/compareimages -input dataset/gb82/girl-lossless.png -out samples/girl-6k -bytes 6000
go run ./cmd/compareimages -input dataset/gb82/girl-lossless.png -out samples/girl-20k -bytes 20000
```

### Lossless: complete encode/decode cycle

Measured 2026-11 by block q100, before the modes had their names; not
measured again since.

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

## License

Copyright (c) 2025–2026 s.vanichkin

Babe is dual-licensed:

- **AGPL-3.0-only** ([LICENSE](LICENSE)): free to use, change and distribute.
  If you distribute a program with Babe in it, or let people use a changed Babe
  over a network, you must offer them the source of the whole program under the
  AGPL.
- **Commercial licence** ([COMMERCIAL.md](COMMERCIAL.md)) for closed-source
  products: s.vanichkin@me.com.
