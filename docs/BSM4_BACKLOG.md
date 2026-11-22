# Babe backlog

Only what is still to do. Each item is done behind a key or as a measured
change, then recorded in `BSM4_EXPERIMENTS.md` (kept or dropped, with the
numbers) and taken off this list.

## Speed

1. **Split's many small leaves at high qualities** (drawing them and
   their sides is most of decoding there: GB82 q90).
2. **YCbCr shown without RGB**: Decoder.DecodeNative hands over planes
   (block, text, split without exact cell colours). BabeCam showing Babe's
   pictures through Core Video and Core Image: done (merged, the user's
   eye). Still to do: the videos (Picture is RGBA), Say's cells, split's exact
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

4. **Generative prediction for video (talking heads).** Both sides
    predict the next frame from the last ones and a few transmitted
    numbers (face keypoints, as first-order motion models / NVIDIA
    Maxine), and only the correction is coded. Large traffic savings are
    reported for talking heads; but the networks are orders of magnitude
    larger than ours, both encoder and decoder run them (no speed-up, more
    CPU), and their integer inference must agree bit for bit across
    platforms. First an offline estimate on recorded calls: how much a
    keypoint-warped prediction saves against our copies.
5. **The block mode's blocking taken out by a small network** (a linear
   ALF, 2026-11-21, branch block-alf: +0.6 to +1 dB, rejected by eye; the
   corners' rhombi kept instead) (the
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

10. **Block's colour at the low qualities** (tried 2026-11-21: fitted
    chroma levels, the chroma's step at 8 as text's, a band smoother:
    rejected by eye; the bands are q0-q3's luma steps, the scale's bottom).
    Left: a palette as a curve (sorted levels, a few points) if values go
    as indices; below ~1.5 KB a camera frame is text's.

## Video

12. **Block video's low end: what it sends** (2026-11-22). By eye the
    block video at q80 is about as good as split's at q40 for some 15
    times the bytes; at q0 the background behind a moving head is left
    a mottled halo and the colour is off (a beige shirt green, the face
    pink: the chroma's step 32). Next: break its packets down (tile map,
    subtiles, copies, the atlas's values, masks, chroma) to see what the
    bytes go to; flat background tiles solid; the ladder's bottom (q0 now
    177 B a frame at 26.7 dB where it was 16 B at 19 dB). Broken down
    (2026-11-22, the experiments): at q0 three quarters of a frame are the
    tile map (copies' shifts), the subtiles' map and the atlas's container.
    Left: the halo (copies taken when only 10% better than holding: only
    copies within the limit, flat tiles solid); the copies' map (a motion
    shared by a region, not a shift a tile: the neighbour's shift lost
    quality); the user's one tile for luma and colour together, as text's
    cells.
14. **The chat mode's keyframes and top** (block_chat.go): a keyframe in
    the chat mode weighs (all its colours at once): with losses q40 +19%
    against the plain mode. Colours predicted from the block above and left
    as text's ("as left", "as above"), the colour palette kept across
    keyframes already; and q60-q80 (many small blocks) to win too.

13. **The adaptive palette's overhead** (block_palette_ack.go): a frame's
    header (about 5-6 bytes: the number, the epoch, the last taken, the
    frames passed over) and each channel's palette fields (about 7 bytes)
    even when the palette gives nothing: the low qualities +3-5%. The
    epoch only when it changes, the palette's flag only on channels it
    helps.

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
   the dictionary bounded, the least used evicted). A first step done
   (2026-11-22): the adaptive palette of cells and groups
   (block_palette.go, block_palette_ack.go).

## Say

11. **Text's "cell as the left" flag (third_party/saycodec frames.go,
    kept 2026-11-21) changes Say's key and full frames:** when Say takes
    Babe's codec back, a new version of Say's protocol
    (network/tcp/hello.go, README).

## Babe exp

15. **A region's own shift.** The tracked points give one shift for the
    frame (their median): on a call the head moves and the background
    does not, so the median is 0. Each region its nearest points' shift
    (the grid cut where they say), shapes matched there.
16. **New fragments cut into the palette's pieces.** Before coding a new
    shape, the palette's smaller shapes that fit inside it (their pixels
    within near(q)) taken greedily; the rest coded.
17. **More caches** (hot and cold, by size) once the pixels are cheap and
    the indices weigh.

## Babe pts

18. **Points placed smartly.** A quarter tree by detail gave nothing on
    a call; by features or by motion (groups) still to try.
19. **Groups:** points moving alike as one, a shift and a palette shared.
20. **q100:** lossless views (now half the points a new view a frame).
21. **One palette of 8 x 8s for the call**, not a point's: joining and
    births lose nothing learnt; an index among the views seen near
    first.
22. **The atlas' chroma:** Go's JPEG is 4:2:0, an atlas' 8 x 8s from
    apart share a chroma block (q20 -1 dB, spots on the background?).

## Tidying

7. Screens in the charts and the README: GB82-SC's curves (size,
   quality, time) and text's time on screens.

## Last

8. **Babe split's speed (video and the photos' top).** x264 codes the call's frames in 0.4-0.8
   ms, Babe split in 4.7-17 ms (decoding 0.13-0.27 against 0.8-2.6 ms):
   profile the encoder and the decoder in one thread, then SIMD kernels,
   row-wise paths and less searching where it changes nothing, as the
   block video's (3.1 -> 0.67 ms). The photos' top (q92-95) is slow for
   the same reason: the tree's planning 43-51% of coding there.
