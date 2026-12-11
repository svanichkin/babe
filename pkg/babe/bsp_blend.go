package babe

import "math"

// The blend (Encoder.Blend, split by default): each stretch of the
// quality scale uses the means that pay there, fading them in and out
// instead of switching.
//
//   - The tree takes the qualities 0 to blendTop, stretched to its whole
//     scale: it reaches its finest at blendTop, where it stops gaining
//     (about 41 dB on Kodak).
//   - Block glyph cells (the hybrid layer) above blendTop: none below it
//     (not even the mask search), then the share of cells grows to all of
//     them at q99, at full precision (no flat chroma, full masks): past the
//     tree's ceiling up to the block mode's quality (Kodak: 44.1 dB at
//     8.4 bits a pixel, against 44.4 dB at 9.9 for the block mode).
//     Below the tree's ceiling glyph cells never paid. The quality sets the
//     share of the cells, straight from none at blendTop to all at q99
//     (HybridShare 1): the bytes and the error are each a mix of the tree's
//     and the block mode's by that share, so each step adds about the
//     same 0.4-0.6 dB on Kodak (a noise threshold left q93-95 all tree and
//     made q96-99 the whole jump). Which cells go first hardly matters
//     (within 0.06 dB): the tree's error is much the same in every cell.

// A means already set is left as set.
const (
	blendTop      = 93
	blendScreenQS = 0 // screen content: the block cells from here
	blendScreenCC = 0 // screen content: our colour coder from here
)

// blendScreenTol is the candidates' tolerance of our cell colour coder on
// screen content at quality q (from blendScreenCC on), capped per pixel by
// the source's local range (ccState.nearAt). GB82-SC at q99 by tolerance:
// 0 0.379/57.9 (lossless counted as 60 dB), 1 0.303/57.6, 2 0.285/57.4,
// 4 0.265/55.8, 6 0.251/53.9, 8 0.240/51.8, 12 0.222/48.8, 16 0.210/46.5,
// 24 0.192/43.4, 32 0.180/41.2, 48 0.162/37.6 (bits a pixel / dB). 64 merged
// the colours of a palette (windows95: 22 dB instead of lossless at 56).
// The coder starts at once: easing it in by tiles made the files shrink as
// q rose (the tree's part dearer than the coder's); below about 0.12 bits a
// pixel it cannot go, the tree tops out about 30 dB there, so the curve
// rises steeply at blendScreenCC. Below q22 the tolerance grows to 96 at
// q12: on text the tree there costs more for less (a text page at q20:
// the tree 36 KB at 24.4 dB, our coder 17 KB at 24.0; at q12 10.8 KB for
// what the tree gave at q8 in 19 KB); GB82-SC q16 -10% bytes at the same
// quality, q20 +2.2 dB for less. Above 96 a palette's colours merge (and
// even from 64 for windows95, which then stays near the tree's quality).
// A tolerance strictly under the local range would keep palettes but cost
// 40-100% more bytes (fine noise in flat areas).
var blendScreenTols = [...]struct{ q, tol int }{
	{99, 0}, {97, 1}, {93, 2}, {88, 3}, {82, 4}, {75, 6}, {68, 8}, {62, 10},
	{56, 12}, {48, 16}, {42, 20}, {36, 24}, {30, 32}, {26, 40}, {22, 48},
	{19, 64}, {16, 80}, {12, 96}, {8, 112}, {4, 128}, {0, 160},
}

func blendScreenTol(q int) int {
	i := 0
	for q < blendScreenTols[i].q { // q is at least the last's, 0
		i++
	}
	return blendScreenTols[i].tol
}

// Screen content (cellMap.screen): text, interfaces, diagrams. From
// blendScreenCC on all its cells are coded by our cell colour coder within
// blendScreenTol (bsp_cellcolours.go). The tree's
// smooth leaves stop gaining on it early (GB82-SC: about 33 dB from q55 on),
// while the block mode keeps going (40 dB at 0.7 bits a pixel, 46 at 0.95),
// so there the block cells' share grows from blendScreenQS instead of
// blendTop: +1.7 to +2.5 dB at 0.5-0.75 bits a pixel. On photos the same
// would cost several dB. An image is screen content when at least
// screenFlat of its 8x8 luma cells are of one value and at least screenFew
// of the others of at most four: GB82-SC 36-90% and 24-97%; Kodak and the
// GB82 photos at most 9% flat, or with flat skies and backgrounds (35%)
// under 5% of few values. Cells of a plain ground (at least segEq of their
// 112 neighbour pairs equal) count with the few: a text page as a JPEG has
// 34% flat cells but only 7% of few values (the JPEG's noise), 52% with
// them; the photos have at most 13.5% such cells.
const (
	screenFlat = 0.30
	screenFew  = 0.15
)

// isScreen tells once per encoding whether the luma plane y is screen
// content (cellMap.screen).
func (e *Encoder) isScreen(y []byte, w, h int) bool {
	if e.screen == 0 {
		e.screen = 1
		if e.cells(y, w, h).screen() {
			e.screen = 2
		}
	}
	return e.screen == 2
}

// blendTreeQ is the tree's quality for quality q.
func blendTreeQ(q int) int {
	if q >= 100 {
		return q
	}
	return min(99, int(math.Round(float64(max(0, q))*99/blendTop)))
}

// applyBlend sets the means of quality q the caller left unset and returns
// the function that restores the Encoder's settings.
func (e *Encoder) applyBlend(q int) func() {
	hyb, hq := e.hybrid, e.hybridQ
	e.screen = 0
	restore := func() {
		e.screen = 0
		e.hybrid, e.hybridQ = hyb, hq
	}
	if !e.hybrid && !e.NoScreen && q >= blendScreenQS {
		// Below blendTop only on screen content (the encoder tells).
		e.hybrid, e.hybridQ = true, q
	}
	return restore
}
