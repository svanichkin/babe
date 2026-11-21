# Babe backlog

Only what is still to do. Each item is done behind a key or as a measured
change, then recorded in `BSM4_EXPERIMENTS.md` (kept or dropped, with the
numbers) and taken off this list.

## Speed

1. **The decoder's many small blocks at high qualities** (drawing them is
   most of decoding there).
2. **Classic decoding in planes, one pass to RGBA** (as libjpeg-turbo):
   each channel decoded into a plane of its own, the chroma blurred there,
   then the conversion and interleaving in one NEON/SSE2 pass (now each
   channel is written into RGBA with a stride of 4, fillBlockPix 9.5% of
   decoding, and ycbcrToRGB 14% walks RGBA again; the chroma blur's
   extraction and return two more). No format change.
3. **YCbCr out, no RGB conversion** for say, smooth and classic: the
   decoders hand their planes over, and BabeCam (and Say) show them through
   Core Video / Metal, the GPU converting as it draws.
4. **Entropy decoding by tables** (as JPEG's Huffman: several bits a look
   up, the bits refilled 64 at a time) where the classic mode and its
   container still read a bit a call.
5. **The classic mode's chroma at 4:2:0** (as JPEG): a quarter of the
   chroma to code and decode, enlarged smoothly (which would replace the
   chroma blur). A format change (and classic video's: a new Say protocol
   version): first an estimate of its size and quality.

## Networks

All on the text network's base (internal/textmap): a quantized
int8 MLP (32 -> 16 clipped ReLU -> 1, Q5/Q3 weights) with its hidden layer
in NEON and SSE2, integer so that every platform gets the same result bit
for bit (video's encoder and decoder must agree). Training data: the
user's local images, `$HOME/Downloads` (~500 pictures) and
`$HOME/Vault/Media/Screenshots` (~17 600), with Kodak, GB82, GB82-SC and
recorded calls; private: trained locally, never committed. Training and
data collection are heavy: asked for before they run.

6. **A post-filter as VVC's neural filters.** After the decoder draws (out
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
7. **Generative prediction for video (talking heads).** Both sides
    predict the next frame from the last ones and a few transmitted
    numbers (face keypoints, as first-order motion models / NVIDIA
    Maxine), and only the correction is coded. Large traffic savings are
    reported for talking heads; but the networks are orders of magnitude
    larger than ours, both encoder and decoder run them (no speed-up, more
    CPU), and their integer inference must agree bit for bit across
    platforms. First an offline estimate on recorded calls: how much a
    keypoint-warped prediction saves against our copies.
8. **The classic mode's blocking taken out by a small network** (the
    user's idea). The classic mode's flat and two-tone blocks show their
    edges at low and middle qualities; a post-filter network in the
    decoder (the text network's int8 shape, NEON/SSE2) over each block
    and its neighbours, out of the reference loop, trained on (decoded,
    source) pairs from ~/Downloads, Screenshots and the calls at the
    classic ladder's qualities. Judged by eye on crops first (a
    least-squares fit flattened -smooth's leaves into squares, see the
    bump's correction), then its cost: the classic mode decodes at about
    5 ms a megapixel, so the filter must stay cheap (only along block
    edges).

## Tidying

9. Drop experimental keys and switches no longer needed (the curves'
   -curvemin, -curvecalm, -curvebudget: the blend sets them by quality; -hybhf,
   -nohcchroma, the classic video's ClassicVideoCopies, Dict, Sub,
   AtlasDrop, FastSearch; temporary helpers).
10. A time chart for GB82-SC.

## Last

11. **Babe smooth's speed (video and the photos' top).** x264 codes the call's frames in 0.4-0.8
   ms, Babe smooth in 4.7-17 ms (decoding 0.13-0.27 against 0.8-2.6 ms):
   profile the encoder and the decoder in one thread, then SIMD kernels,
   row-wise paths and less searching where it changes nothing, as the
   classic video's (3.1 -> 0.67 ms). The photos' top (q92-95) is slow for
   the same reason: the tree's planning 43-51% of coding there.
