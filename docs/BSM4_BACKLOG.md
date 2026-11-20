# Babe backlog

Only what is still to do. Each item is done behind a key or as a measured
change, then recorded in `BSM4_EXPERIMENTS.md` (kept or dropped, with the
numbers) and taken off this list.

## Video

1. **Classic video: held tiles left behind a moving head.** Judging a tile
   by its worst 4x4 square sent more tiles (dropped); another way to
   refresh them without more bytes is needed.
2. **Seams of copied blocks in video at low qualities:** the recorded
    calls at q20 show vertical lines along copied blocks (on the shirt
    beside the neck, call2 frame 150), with or without the bump's
    correction.

## Screens (our cell colour coder)

3. **Trained starting models for the bands.** Each band of a megapixel
   learns its models afresh (bands cost 3% on GB82-SC).
4. **Low rates (< 0.12 bits a pixel): a cell palette with an index map,
   with losses**, coded in the cell instead of pixel by pixel; AVIF leads
   by 2-5 dB there.
5. **A transform mode (DCT of the residual) for photo-like cells in
   screens**, with the choice per cell by error + lambda x bits.
6. **Block copy with a residual with losses** (2D vectors), together with 5.
7. **imessage-like screens at q20-30** (coloured antialiased text: our
   coder 53 KB at 36.7 dB where the tree gave 24 KB at 31.6).

## Photos (the tree)

8. **Weigh leaves as the decoder draws them** (shared vertices, Coons
   patches) instead of flat, when planning.
9. **Tree coding in bands** (parallel coding; a format change, 1-3% of the
   size).
10. **The hybrid layer's coder at q93-99** (3.4x the classic mode's time for
    16% smaller files). 2026-11-20: at q99 on 4.jpg -smooth gives 60.0 KB
    at 44.25 dB, the classic mode 61.0 KB at 46.30 (R -2.5, G -1.2, B -1.8
    dB): the layer's cells (all first values of small blocks, no masks)
    lose colour. The user's intent: from q93 on photos the classic mode
    itself (screens keep our cell colour coder).
11. **Curves' keys and budget picked from the quality** (now -curves=4
   -curvemin=32 -curvecalm=60 -curvebudget=100 by hand), then the
   experimental curve keys dropped.
12. **The classic mode's masks by the context model** (-3 to -7% at q10-50,
   measured, not built in).

## Speed

13. **cblur only outside our coder's cells** (now the whole plane is blurred
    and the cells put back).
14. **The hybrid share's threshold by quickselect** instead of sorting.
15. **One map of cell features** shared by screenContent, screenTiles, the
    hybrid masks.
16. **Search order by features / a small model** for the tree (exact
    reordering and data-driven texture skips gave nothing; only real
    skipping with a measured price is left).
17. **Curve search on a shrunk copy** (at most ~2.5% of the CPU).
18. **The decoder's many small blocks at high qualities** (drawing them is
   most of decoding there).
19. **Memory at high qualities** (3-4 GB for a 40 MP picture).
20. **cblur by NEON/SSE2** (+1.7 ms per 2 MP at q20 and below).

## Networks

All three on the text network's base (internal/textmap): a quantized
int8 MLP (32 -> 16 clipped ReLU -> 1, Q5/Q3 weights) with its hidden layer
in NEON and SSE2, integer so that every platform gets the same result bit
for bit (video's encoder and decoder must agree). Training data: the
user's local images, `$HOME/Downloads` (~500 pictures) and
`$HOME/Vault/Media/Screenshots` (~17 600), with Kodak, GB82, GB82-SC and
recorded calls; private: trained locally, never committed. Training and
data collection are heavy: asked for before they run.

21. **Planner decisions by a small network (planSplit).** planSplit is
    60-70% of coding (video and photos); 80% of its nodes are 2x2 and 4x4,
    and textured leaves are fitted 1.9 million times in 300 call frames for
    0.5% kept. A network per node of 8x8 and up, from cheap features (the
    leaf's error and range by the tables, the edges' directions, the copy's
    error, the level, the size, the quality), predicts whether splitting
    below and the texture are worth weighing; where almost surely not,
    they are skipped. Labels: the decisions of the planner as it is, logged
    over the training images and call frames. Expected (as VVC's fast
    partition networks): -30 to -50% planner time for at most ~1% bytes,
    checked by BD-rate and cycles. The format and the decoder stay. The
    quality-eased small splits (smallSplitKAt) are its hand-made first
    version. 2026-11-20 first try (the skip of the search below a node of 8x8
    and up): +5 to +9% coding time on video, the network weighs ~1 million
    nodes to skip 1-4% (docs/BSM4_EXPERIMENTS.md); not kept, the tools
    (cmd/planlog, cmd/trainplannet, classic.PlanLog) stay.
22. **A post-filter as VVC's neural filters.** After the decoder draws (out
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
23. **Generative prediction for video (talking heads).** Both sides
    predict the next frame from the last ones and a few transmitted
    numbers (face keypoints, as first-order motion models / NVIDIA
    Maxine), and only the correction is coded. Large traffic savings are
    reported for talking heads; but the networks are orders of magnitude
    larger than ours, both encoder and decoder run them (no speed-up, more
    CPU), and their integer inference must agree bit for bit across
    platforms. First an offline estimate on recorded calls: how much a
    keypoint-warped prediction saves against our copies.
24. **The classic mode's blocking taken out by a small network** (the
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

25. Drop experimental keys and switches no longer needed (-hybhf,
   -nohcchroma, the classic video's ClassicVideoCopies, Dict, Sub,
   AtlasDrop, FastSearch; temporary helpers).
26. A time chart for GB82-SC.

## Last

27. **Babe smooth video's speed.** x264 codes the call's frames in 0.4-0.8
   ms, Babe smooth in 4.7-17 ms (decoding 0.13-0.27 against 0.8-2.6 ms):
   profile the encoder and the decoder in one thread, then SIMD kernels,
   row-wise paths and less searching where it changes nothing, as the
   classic video's (3.1 -> 0.67 ms).
