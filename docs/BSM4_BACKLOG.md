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
    16% smaller files). — open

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

## Tidying

16. Drop experimental keys no longer needed (-hybhf, -nohcchroma, ...). — open
17. A time chart for GB82-SC. — open
