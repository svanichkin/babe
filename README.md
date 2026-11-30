# Babe

**Babe** is an experimental image and video codec in Go with three modes:

| Mode | Key | Format | What it is |
|---|---|---|---|
| **split** | `-s` | BSP1 | an error-split binary tree of filled blocks drawn smoothly between their corners: the most compact (photos, screens, calls) |
| **block** | `-b` | BBL1 | blocks on a grid, solid or two-tone: the fastest, about twice as fast as Go's JPEG to decode a camera frame |
| **text** | `-t` | BTX1 | Text cells, a glyph and two colours each: the smallest pictures, from about 200 bytes |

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
at q5–q30, Kodak +0.45 at q0, the files the same. A 352×288 camera frame
decodes in about 0.19–0.36 ms and codes in 0.21–0.43 ms at q0–q70
(0.9–9.9 KB), against 0.57–0.65 and 0.70–0.77 ms for Go's JPEG; from q80
(macroblocks of 2) 0.6–0.66 ms. At 3.2 KB block is level with JPEG; from 4
to 12 KB JPEG keeps 1.6–4 dB more luma PSNR. Text goes below block's q0: 0.23–1.7 KB on the
same frames (26.9–33.7 dB), coded in 0.10–0.36 ms and decoded in
0.04–0.18 ms.
Below, block, text, split and JPEG each on its own scale on four camera
frames (`tests/ladder.sh`; Kodak and video under
[Benchmark comparison](#benchmark-comparison)).

<img src="docs/charts/encode-q.svg" alt="Encoding time by quality" width="49%"> <img src="docs/charts/decode-q.svg" alt="Decoding time by quality" width="49%">
<img src="docs/charts/rd-psnr.svg" alt="Quality by size: PSNR" width="49%"> <img src="docs/charts/rd-ssim.svg" alt="Quality by size: SSIM" width="49%">
<img src="docs/charts/size-q.svg" alt="Frame size by quality" width="49%">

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

## BabeCam

To view a live camera through Babe on macOS, build and open the native
viewer (Go with cgo and Xcode command-line tools required):

```sh
./scripts/build-babecam.sh
open dist/BabeCam.app
```

The window shows the camera through the codec picked in its menu: Babe
(split, split without the text network, block, text, and the split and
block videos), JPEG, WebP, AVIF, HEIC,
JPEG XL (their command-line tools, from Homebrew), the text cells as video
sent the way a call sends it, QOI, and video codecs
through ffmpeg (x264, x265, VP8, VP9, SVT-AV1, VideoToolbox H.264 and HEVC,
set up as for a call: no B-frames, a keyframe every 300 frames). Below the
picture: the frames shown a second, the average coded frame, the bytes the
codec sends a second, and SSIM and PSNR of the picture shown against the
camera's frame (luma). The slider selects q0–q100 (q100 is lossless for
Babe). "Глифы text" draws the decoded picture again as the text's glyphs, its
slider setting the cells' size. The network menu sends every codec through
a simulated path and shows what arrives: 3% loss in bursts; a link of
1000 kbit/s narrowing to 150 for 10 s of every 30; a path switch every 40 s
(1 s of outage, the round trip up to 6 s and back to about 200 ms over some
15 s); or all of these in a 60 s round. Packets wait in the link's queue
(dropped past 1 s), up to 50 ms more one way, and are lost by 1400-byte
fragment. Pictures go a datagram each, a lost one not shown. Babe text video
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

## Tests

`tests/` holds the tools and scripts that check and measure the codec: files
and pixels against a commit, timing in an order that load cannot favour,
memory, video, the curves against JPEG. See [tests/README.md](tests/README.md).
The experiments and their numbers are in
[docs/BSP1_EXPERIMENTS.md](docs/BSP1_EXPERIMENTS.md), what is left to do in
[docs/BSP1_BACKLOG.md](docs/BSP1_BACKLOG.md).

## Benchmark comparison

### Curves: photos and a call

The same curves as the camera frames' above on the 24 Kodak photos
(768×512, each as a 4:2:0 frame; `tests/ladder.sh`, `cmd/laddercurves`,
best of 5 runs, the codecs' own threads). Split keeps 2.5–4.2 dB more luma
PSNR than block from 0.25 to 3 bits a pixel, and 0.5–2.2 dB more than Go's
JPEG up to 1.5 bits a pixel (some 75 KB; even at 2, JPEG ahead at 3);
block is 0.5–5 dB under JPEG but codes its 8.5–139 KB (q0–q70) in
0.9–2.6 ms and decodes them in 0.7–2.6 ms, against JPEG's 4.1–6.4 and
2.3–4.2 ms for 8.5–115 KB. Text spans 0.6–17 KB (20.4–25.1 dB) in 0.2–1 ms
to code and 0.1–0.5 ms to decode.

<img src="docs/charts/kodak/rd-psnr.svg" alt="Kodak: quality by size, PSNR" width="49%"> <img src="docs/charts/kodak/rd-ssim.svg" alt="Kodak: quality by size, SSIM" width="49%">
<img src="docs/charts/kodak/encode-q.svg" alt="Kodak: encoding time by quality" width="49%"> <img src="docs/charts/kodak/decode-q.svg" alt="Kodak: decoding time by quality" width="49%">
<img src="docs/charts/kodak/size-q.svg" alt="Kodak: size by quality" width="49%">

Video: 300 frames of a recorded call (352×288, 4:2:0) through Babe split
video, Babe block video and Babe text video (text cells sent as a call sends
them) as BabeCam runs them, and x264, x265, VP9 and
SVT-AV1 through ffmpeg as BabeCam runs them (no B-frames, no lookahead, a
keyframe every 300 frames, crf from the quality), all in one thread
(`cmd/videocurves`; ffmpeg's CPU time less that of copying the raw frames
through it). Split video is ahead of x264 at the lowest rates (12 kbit/s:
27.4 dB against 26.2) and even with it near 28 kbit/s; above that x264 keeps
1–2.5 dB more, and VP9 and AV1 are ahead of all below some 100 kbit/s
(16 kbit/s: 32.3 dB). Block video is 3–5 dB under x264. Text video spans 20–121 kbit/s at
26–28.5 dB (its cells hold through the camera's noise, unchanged frames are
not sent), coded in 0.18–0.49 ms a frame and decoded in 0.01–0.06 ms. Split video codes
in 4–25 ms a frame (x264 0.2–1.2, VP9 and AV1 0.4–1.2, x265 1.2–10) and
decodes in 0.8–5.6 ms (x264 0.02–0.9); block video codes in 0.04–5.8 ms and
decodes in 0.01–1 ms.

<img src="docs/charts/video/rd-psnr.svg" alt="Video: quality by bitrate, PSNR" width="49%"> <img src="docs/charts/video/rd-ssim.svg" alt="Video: quality by bitrate, SSIM" width="49%">
<img src="docs/charts/video/encode.svg" alt="Video: encoding time by bitrate" width="49%"> <img src="docs/charts/video/decode.svg" alt="Video: decoding time by bitrate" width="49%">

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

The tables above were measured with the block mode before the modes had
their names (`BABE` there is block).

## License

Copyright (c) 2025–2026 s.vanichkin

Babe is dual-licensed:

- **AGPL-3.0-only** ([LICENSE](LICENSE)): free to use, change and distribute.
  If you distribute a program with Babe in it, or let people use a changed Babe
  over a network, you must offer them the source of the whole program under the
  AGPL.
- **Commercial licence** ([COMMERCIAL.md](COMMERCIAL.md)) for closed-source
  products: s.vanichkin@me.com.
