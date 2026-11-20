# BSM4 backlog

What can still be tried, in the order we go through it. Each item is done
behind a key or as a measured change, then recorded in
`BSM4_EXPERIMENTS.md` (kept or dropped, with the numbers). Status: open,
done, dropped.

## Screens (our cell colour coder)

1. **Border cells.** Images whose sides are not multiples of 8 leave a strip
   of up to 7 pixels to the tree, so q99 is not lossless there (gui 48.7 dB
   instead of +Inf). Code the part cells too. — done: lossless at q99 at
   any size (gui keeps 48.7 dB: it has an alpha channel)
2. **Contexts for the other flags.** The shape context (pixels two away)
   cut 6-9%; runs, references and the cache flag still use small contexts.
   — dropped: -0.4 to -0.7% for 5-12% more decoding time
3. **Trained starting models for the bands.** Each band of a megapixel
   learns its models afresh (bands cost 3% on GB82-SC). — open
4. **Low rates (< 0.12 bits a pixel): a cell palette with an index map,
   with losses**, coded in the cell instead of pixel by pixel; AVIF leads
   by 2-5 dB there. — open
5. **A transform mode (DCT of the residual) for photo-like cells in
   screens**, with the choice per cell by error + lambda x bits. — open
6. **Block copy with a residual with losses** (2D vectors), together with 5.
   — open
7. **imessage-like screens at q20-30** (coloured antialiased text: our
   coder 53 KB at 36.7 dB where the tree gave 24 KB at 31.6). — open

## Photos (the tree)

8. **Weigh leaves as the decoder draws them** (shared vertices, Coons
   patches) instead of flat, when planning. — open
9. **Tree coding in bands** (parallel coding; a format change, 1-3% of the
   size). — open
10. **The hybrid layer's coder at q93-99** (3.4x the classic mode's time for
    16% smaller files). 2026-11-20: at q99 on 4.jpg -smooth gives 60.0 KB
    at 44.25 dB, the classic mode 61.0 KB at 46.30 (R -2.5, G -1.2, B -1.8
    dB): the layer's cells (all first values of small blocks, no masks)
    lose colour. The user's intent: from q93 on photos the classic mode
    itself (screens keep our cell colour coder). — open

## Speed

11. **cblur only outside our coder's cells** (now the whole plane is blurred
    and the cells put back). — open
12. **The hybrid share's threshold by quickselect** instead of sorting. — open
13. **One map of cell features** shared by screenContent, screenTiles, the
    hybrid masks. — open
14. **Search order by features / a small model** for the tree (exact
    reordering and data-driven texture skips gave nothing; only real
    skipping with a measured price is left). — open
15. **Curve search on a shrunk copy** (at most ~2.5% of the CPU). — open

## Measurements to redo (on a free machine, asked for first)

Lossless -smooth q100 by our cell colour coder (all cells, exact in RGB;
2026-11-20, not committed until measured): the pixels coded outright got
contexts of the local activity, R and B predicted by their difference
from green, and a cache hit only when cheaper, but only without loss
(tolerance 0: q100, and screens and text cells at q99); every lossy stream
is bit for bit as before (checked: Kodak q50, 6.jpg q70, the text
screenshot q80). Sizes so far: -8 to -48% against the classic mode's
q100 (4.jpg 77738 -> 69766 B, Kodak 01 658422 -> 486857, grey 47377 ->
41279, a screenshot 120813 -> 18482).

21. **Video, bit for bit:** identical (30c369965b536a0b). — done
22. **The photo comparison page** (codecs/run_babe2.sh): Babe -smooth only
    at q97, q99 and q100 on the 12 pictures (q5-95 are the same files,
    kept); the classic mode as the CLI (its q ladder) at q5, 10, 20, 30,
    40, 50, 60, 70, 80, 90, 95, 97, 99, 100 (the page still had it without
    the ladder). q100 goes into the page's lossless table (size, coding
    and decoding time). — open
23. **Lossless speed:** -smooth q100 against the classic mode's q100:
    -22.8% bytes, coding x28, decoding x17; kept as an exception for
    lossless (the user's). — done
24. **The classic mode's -cpred and -cctx at q100:** plain, -cpred,
    -cctx, both: sizes so far (all exact) 4.jpg 77738 / 68447 / 74449 /
    65645, Kodak 01 658422 / 564009 / 639462 / 550379, grey 47377 /
    41791 / 45634 / 40262; time unknown at q100 (lossy, earlier: -cctx
    coding x1.4-3.1, decoding up to x2.2; -cpred +37% at q15). If -cpred
    is cheap there, the classic mode's q100 could take it by default. —
    dropped (the user's: not wanted)
25. **Screens at q99** (tolerance 0, the new coding): -1.7% bytes, +7%
    coding, +5% decoding: left as before (the new coding only at q100). —
    done
26. **The video page** (rdcurves): nothing changes if 21 holds (video
    q10-70, stills q10-90 with a tolerance); otherwise its Babe series
    again. — open

27. **Seams of copied blocks in video at low qualities:** the recorded
    calls at q20 show vertical lines along copied blocks (on the shirt
    beside the neck, call2 frame 150), with or without the bump's
    correction. — open

29. **Copies as H.264's (video).** On the call a change frame's copies
    cover 98-99% of the area and their description is half the bytes
    (q20: the tiles' lists of shifts 18%, the choice of shift 11%, flags
    12%, offsets 9%); five cheaper codings of the same parts and the
    plan's prices all failed (docs/BSM4_EXPERIMENTS.md, 2026-11-20).
    Stage 0 (analysis): how often a copy's shift is the median of its
    neighbouring copies' (left, top, top-right) and what coding the
    difference from it would cost, against the lists and choices; if
    seldom, again with the planner pricing a shift by its difference from
    the prediction. Stage 1 (a video format change): a skipped copy (the
    predicted shift, no offset: the copy flag and a bit), other copies the
    shift's difference and the offset; no lists sent. Stage 2: the planner
    prices shifts by the prediction (two passes a tile), coding time
    watched. Stage 3: the video codec page again. Stage 0 done
    (2026-11-20, classic.CopyLog, call2): 134 / 363 copies a frame at q20
    / q40; the shift is the neighbours' median for 49% / 47% of them, a
    skip (that and no offset) 46% / 37%; ideal entropy of the median
    scheme 65.7 / 178.3 B a frame against 36.0 / 75.1 B for the lists and
    choices now (the shifts alone 62.7 / 186.6): a tile's list is a
    dictionary of 1-3 shifts and an index into it costs under a bit, the
    shifts jitter by 1-3 at random. Not built. — dropped

## Networks (later, after the q93-100 top and the codec charts)

All three on the text network's base (internal/textmap): a quantized
int8 MLP (32 -> 16 clipped ReLU -> 1, Q5/Q3 weights) with its hidden layer
in NEON and SSE2, integer so that every platform gets the same result bit
for bit (video's encoder and decoder must agree). Training data: the
user's local images, `$HOME/Downloads` (~500 pictures) and
`$HOME/Vault/Media/Screenshots` (~17 600), with Kodak, GB82, GB82-SC and
recorded calls; private: trained locally, never committed. Training and
data collection are heavy: asked for before they run.

18. **Planner decisions by a small network (planSplit).** planSplit is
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
    (cmd/planlog, cmd/trainplannet, classic.PlanLog) stay. — open
19. **A post-filter as VVC's neural filters.** After the decoder draws (out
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
20. **Generative prediction for video (talking heads).** Both sides
    predict the next frame from the last ones and a few transmitted
    numbers (face keypoints, as first-order motion models / NVIDIA
    Maxine), and only the correction is coded. Large traffic savings are
    reported for talking heads; but the networks are orders of magnitude
    larger than ours, both encoder and decoder run them (no speed-up, more
    CPU), and their integer inference must agree bit for bit across
    platforms. First an offline estimate on recorded calls: how much a
    keypoint-warped prediction saves against our copies. — open

28. **The classic mode's blocking taken out by a small network** (the
    user's idea). The classic mode's flat and two-tone blocks show their
    edges at low and middle qualities; a post-filter network in the
    decoder (the text network's int8 shape, NEON/SSE2) over each block
    and its neighbours, out of the reference loop, trained on (decoded,
    source) pairs from ~/Downloads, Screenshots and the calls at the
    classic ladder's qualities. Judged by eye on crops first (a
    least-squares fit flattened -smooth's leaves into squares, see the
    bump's correction), then its cost: the classic mode decodes at about
    5 ms a megapixel, so the filter must stay cheap (only along block
    edges). — open

## Tidying

16. Drop experimental keys no longer needed (-hybhf, -nohcchroma, ...). — open
17. A time chart for GB82-SC. — open
