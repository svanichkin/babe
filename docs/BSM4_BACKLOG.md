# Babe backlog

Only what is still to do. Each item is done behind a key or as a measured
change, then recorded in `BSM4_EXPERIMENTS.md` (kept or dropped, with the
numbers) and taken off this list.


## Screens (our cell colour coder)

1. **Trained starting models for the bands.** Each band of a megapixel
   learns its models afresh (bands cost 3% on GB82-SC).
2. **Block copy with a residual with losses for screens** (2D vectors; the
   cell coder's backward references are exact only).

## Photos (the tree)

3. **Weigh leaves as the decoder draws them** (shared vertices, Coons
   patches) instead of flat, when planning.
4. **Tree coding in bands** (parallel coding; a format change, 1-3% of the
   size).
5. **The hybrid layer's coder at q93-99** (3.4x the classic mode's time for
    16% smaller files). 2026-11-20: at q99 on 4.jpg -smooth gives 60.0 KB
    at 44.25 dB, the classic mode 61.0 KB at 46.30 (R -2.5, G -1.2, B -1.8
    dB): the layer's cells (all first values of small blocks, no masks)
    lose colour. The user's intent: from q93 on photos the classic mode
    itself (screens keep our cell colour coder).
6. **Curves' keys and budget picked from the quality** (now -curves=4
   -curvemin=32 -curvecalm=60 -curvebudget=100 by hand), then the
   experimental curve keys dropped.

## Speed

7. **cblur only outside our coder's cells** (now the whole plane is blurred
    and the cells put back).
8. **The hybrid share's threshold by quickselect** instead of sorting.
9. **The decoder's many small blocks at high qualities** (drawing them is
   most of decoding there).
10. **Memory at high qualities** (3-4 GB for a 40 MP picture).
11. **cblur by NEON/SSE2** (+1.7 ms per 2 MP at q20 and below).

## Networks

All on the text network's base (internal/textmap): a quantized
int8 MLP (32 -> 16 clipped ReLU -> 1, Q5/Q3 weights) with its hidden layer
in NEON and SSE2, integer so that every platform gets the same result bit
for bit (video's encoder and decoder must agree). Training data: the
user's local images, `$HOME/Downloads` (~500 pictures) and
`$HOME/Vault/Media/Screenshots` (~17 600), with Kodak, GB82, GB82-SC and
recorded calls; private: trained locally, never committed. Training and
data collection are heavy: asked for before they run.

12. **A post-filter as VVC's neural filters.** After the decoder draws (out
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
13. **Generative prediction for video (talking heads).** Both sides
    predict the next frame from the last ones and a few transmitted
    numbers (face keypoints, as first-order motion models / NVIDIA
    Maxine), and only the correction is coded. Large traffic savings are
    reported for talking heads; but the networks are orders of magnitude
    larger than ours, both encoder and decoder run them (no speed-up, more
    CPU), and their integer inference must agree bit for bit across
    platforms. First an offline estimate on recorded calls: how much a
    keypoint-warped prediction saves against our copies.
14. **The classic mode's blocking taken out by a small network** (the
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

15. Drop experimental keys and switches no longer needed (-hybhf,
   -nohcchroma, the classic video's ClassicVideoCopies, Dict, Sub,
   AtlasDrop, FastSearch; temporary helpers).
16. A time chart for GB82-SC.

## Last

17. **Babe smooth video's speed.** x264 codes the call's frames in 0.4-0.8
   ms, Babe smooth in 4.7-17 ms (decoding 0.13-0.27 against 0.8-2.6 ms):
   profile the encoder and the decoder in one thread, then SIMD kernels,
   row-wise paths and less searching where it changes nothing, as the
   classic video's (3.1 -> 0.67 ms).
