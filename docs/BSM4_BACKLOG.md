# Babe backlog

Only what is still to do. Each item is done behind a key or as a measured
change, then recorded in `BSM4_EXPERIMENTS.md` (kept or dropped, with the
numbers) and taken off this list.

## Speed

1. **Split's many small leaves at high qualities** (drawing them and
   their sides is most of decoding there: GB82 q90).
2. **YCbCr shown without RGB**: Decoder.DecodeNative hands over planes
   (block, text, split without exact cell colours). BabeCam showing Babe's
   pictures through Core Video and Core Image: done in branch babecam-ycc
   (3d8e583), waiting for the user's eye (the GPU's conversion ±1 level).
   Still to do: the videos (Picture is RGBA), Say's cells, split's exact
   cells (most split frames hand over RGBA for them).
## Networks

All on the text network's base (internal/textmap): a quantized
int8 MLP (32 -> 16 clipped ReLU -> 1, Q5/Q3 weights) with its hidden layer
in NEON and SSE2, integer so that every platform gets the same result bit
for bit (video's encoder and decoder must agree). Training data: the
user's local images, `$HOME/Downloads` (~500 pictures) and
`$HOME/Vault/Media/Screenshots` (~17 600), with Kodak, GB82, GB82-SC and
recorded calls; private: trained locally, never committed. Training and
data collection are heavy: asked for before they run.

3. **A post-filter as VVC's neural filters.** After the decoder draws (out
    of the reference loop, so no drift), a network per pixel over a 3x3 or
    5x5 window of luma (and chroma), with the block's size and level as
    inputs, adds a correction: Babe's artefacts are flat leaves' edges,
    gradients' steps, textured masks, screen cells' steps (no ringing:
    CDEF gave +0.0 to +0.13 dB on photos). About 400 int8 MACs a pixel:
    NEON would double the decoding time, so first only along blocks' edges
    and strokes; Say's window could run it on the GPU or the Neural
    Engine. Trained on pairs (decoded, source) at many qualities. First
    measured without signalling; then a bit a region (on/off, as AV1's
    CDEF strengths) so that it never costs, which is a format change (in
    the stream, not the header). Expected +0.3-1 dB at low qualities. —
    open
4. **Generative prediction for video (talking heads).** Both sides
    predict the next frame from the last ones and a few transmitted
    numbers (face keypoints, as first-order motion models / NVIDIA
    Maxine), and only the correction is coded. Large traffic savings are
    reported for talking heads; but the networks are orders of magnitude
    larger than ours, both encoder and decoder run them (no speed-up, more
    CPU), and their integer inference must agree bit for bit across
    platforms. First an offline estimate on recorded calls: how much a
    keypoint-warped prediction saves against our copies.
5. **The block mode's blocking taken out by a small network** (the
    user's idea). The block mode's flat and two-tone blocks show their
    edges at low and middle qualities; a post-filter network in the
    decoder (the text network's int8 shape, NEON/SSE2) over each block
    and its neighbours, out of the reference loop, trained on (decoded,
    source) pairs from ~/Downloads, Screenshots and the calls at the
    block mode's qualities. Judged by eye on crops first (a
    least-squares fit flattened split's leaves into squares, see the
    bump's correction), then its cost: the block mode decodes at about
    5 ms a megapixel, so the filter must stay cheap (only along block
    edges).

## Quality

10. **Block's colour coding, with what text does well (the user's eye:
    block "as if 16 colours", text's palette builds well; at every
    quality, not only the low ones).** Block codes each channel's levels
    as even steps over 0-255 (powers of two, 8 levels a channel at q0) and
    each block's values apart; text builds a palette from the picture (up
    to 256 colours, Y 6 bits, Cb and Cr 5, ordered and delta coded), each
    cell's two colours indices into it, a field "as the left" or "as the
    above" first. To look at: which of these carry over (levels or a
    joint YCbCr palette from the picture's values, colours as indices
    predicted from the neighbours, the two-tone blocks' pair as one
    palette entry pair), judged by eye on crops and by size at the same
    quality against block as it is.

## Video

9. **A dictionary of blocks learnt from the stream (the user's idea).**
   The first frames go as pixels; both sides count which pixels come
   joined in which order and build the same pyramid of joins from what
   was sent (a 2D LZ78/LZW, the shapes growing), so no dictionary is
   sent, only indices; after each change of the statistics the palette of
   the most used blocks is refined and its blocks grown in shape and
   size; the decoder draws the frame from them. Strong on screens, UI,
   text, pixel art (repeated patterns, hard edges). To solve: a camera's
   noise (no two blocks the same: match within a threshold, or code the
   difference from the neighbours or the frame before); tiling (shapes
   that leave holes: grow only by joining neighbours across or down, or
   by a quadtree); search (the largest block that fits: a trie or a hash,
   the dictionary bounded, the least used evicted).

## Say

11. **Text's "cell as the left" flag (third_party/saycodec frames.go,
    kept 2026-11-21) changes Say's key and full frames:** when Say takes
    Babe's codec back, a new version of Say's protocol
    (network/tcp/hello.go, README).

## Tidying

6. Drop experimental keys and switches no longer needed (the curves'
   -curvemin, -curvecalm, -curvebudget: the blend sets them by quality; -hybhf,
   -nohcchroma, the block video's BlockVideoCopies, Dict, Sub,
   AtlasDrop, FastSearch; temporary helpers).
7. Screens in the charts and the README: GB82-SC's curves (size,
   quality, time) and text's time on screens.

## Last

8. **Babe split's speed (video and the photos' top).** x264 codes the call's frames in 0.4-0.8
   ms, Babe split in 4.7-17 ms (decoding 0.13-0.27 against 0.8-2.6 ms):
   profile the encoder and the decoder in one thread, then SIMD kernels,
   row-wise paths and less searching where it changes nothing, as the
   block video's (3.1 -> 0.67 ms). The photos' top (q92-95) is slow for
   the same reason: the tree's planning 43-51% of coding there.
