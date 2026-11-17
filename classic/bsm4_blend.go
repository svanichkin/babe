package classic

import "math"

// The blend (Encoder.Blend, -smooth by default): each stretch of the
// quality scale uses the means that pay there, fading them in and out
// instead of switching.
//
//   - The tree takes the qualities 0 to blendTop, stretched to its whole
//     scale: it reaches its finest at blendTop, where it stops gaining
//     (about 41 dB on Kodak).
//   - Edge curves at the low end: their budget full up to blendCurveFull,
//     fading to none at blendCurveNone. Without a budget the curve search is
//     skipped.
//   - Film grain: full up to blendGrainFull, fading softly (smoothstep) to
//     none at blendGrainNone.
//   - Classic glyph cells (the hybrid layer) above blendTop: none below it
//     (not even the mask search), then the share of cells grows to all of
//     them at q99, at full precision (no flat chroma, full masks): past the
//     tree's ceiling up to the classic mode's quality (Kodak: 44.1 dB at
//     8.4 bits a pixel, against 44.4 dB at 9.9 for the classic mode).
//     Below the tree's ceiling glyph cells never paid. The quality sets the
//     share of the cells, straight from none at blendTop to all at q99
//     (HybridShare 1): the bytes and the error are each a mix of the tree's
//     and the classic mode's by that share, so each step adds about the
//     same 0.4-0.6 dB on Kodak (a noise threshold left q93-95 all tree and
//     made q96-99 the whole jump). Which cells go first hardly matters
//     (within 0.06 dB): the tree's error is much the same in every cell.
//
// The ends were chosen by eye on 4.jpg against the tree's own scale: curves
// with grain won up to q25, grain alone at q30-55, nothing at q60-70. On the
// blend's scale (the tree's q times blendTop/99) that is curves to 23,
// gone at 28; grain winning to 52, no better at 56. The grain fades over a
// longer stretch, 50 to 66 (two thirds left at 56, a third at 60), so it
// leaves the picture gradually.
//
// A means the caller set (Curves, FilmGrain, Hybrid) is left as set.
const (
	blendTop          = 93
	blendCurveFull    = 23
	blendCurveNone    = 28
	blendGrainFull    = 50
	blendGrainNone    = 66
	blendCurveMin     = 10   // the least curve budget worth the search, bytes
	blendScreenQS     = 20   // screen content: the classic cells from here
	blendScreenCC     = 20   // screen content: our colour coder from here (graphic tiles first)
	blendScreenFull   = 30   // ... and on every screen-like tile from here
	blendScreenStrict = 0.70 // the tile rule at blendScreenCC
)

// blendScreenTol is the candidates' tolerance of our cell colour coder on
// screen content at quality q (from blendScreenCC on). By the set's mean
// the tolerance pays down to 32 (0.149 bits a pixel, as the tree there),
// but image by image text breaks from 8 on (GB82-SC at q99, KB/dB, by
// tolerance 0/2/5/8/12: codec_wiki 92/44.2, 50/43.3, 44/42.7, 39/35.9,
// 33/34.3; gui 33/48.6, 26/47.3, 21/40.5, 17/35.2, 14/31.4; windows95
// 65 dB at every one lifts the mean). Tolerances 12 and 16 at q25-29 made
// the set's mean seamless (0.152 bits a pixel at 36.6 dB where the tree
// has 31.2) but lost to the tree image by image on text (gui 11 KB at 30.6
// dB against 9 KB at 36.6, imessage 35/32.1 against 33/33.2); only pixel
// art gained. So 8 at most, from blendScreenCC on; choosing per image
// would need both coded.
var blendScreenTols = [...]struct{ q, tol int }{
	{99, 0}, {97, 1}, {93, 2}, {88, 3}, {82, 4}, {75, 6}, {68, 8}, {62, 10},
	{56, 12}, {48, 16}, {40, 24}, {32, 32}, {25, 48}, {0, 64},
}

func blendScreenTol(q int) int {
	for _, t := range blendScreenTols {
		if q >= t.q {
			return t.tol
		}
	}
	return 64
}

// blendScreenTiles is the tile rule of our cell colour coder at quality q
// (screenTiles): from blendScreenCC to blendScreenFull it eases from only
// the plainly graphic tiles (blendScreenStrict) to screenTileFlat and
// screenTileFew, so the coder takes the screen over gradually instead of
// at once.
func blendScreenTiles(q int) (flat, few float64) {
	t := blendRamp(q, blendScreenCC, blendScreenFull) // 1 at blendScreenCC, 0 at blendScreenFull
	return screenTileFlat + t*(blendScreenStrict-screenTileFlat), screenTileFew + t*(blendScreenStrict-screenTileFew)
}

// Screen content (screenContent): text, interfaces, diagrams. From
// blendScreenCC on all its cells are coded by our cell colour coder within
// blendScreenTol (bsm4_cellcolours.go), and it gets no grain (noise over
// exact text) and no edge curves: their diffusion softens the letters' edges the tree keeps
// sharp (GB82-SC -0.65 to -1.1 dB at q13-25), and the search costs ~10 ms. The tree's
// smooth leaves stop gaining on it early (GB82-SC: about 33 dB from q55 on),
// while the classic mode keeps going (40 dB at 0.7 bits a pixel, 46 at 0.95),
// so there the classic cells' share grows from blendScreenQS instead of
// blendTop: +1.7 to +2.5 dB at 0.5-0.75 bits a pixel. On photos the same
// would cost several dB. An image is screen content when at least
// screenFlat of its 8x8 luma cells are of one value and at least screenFew
// of the others of at most four: GB82-SC 36-90% and 24-97%; Kodak and the
// GB82 photos at most 9% flat, or with flat skies and backgrounds (35%)
// under 5% of few values.
const (
	screenFlat = 0.30
	screenFew  = 0.15
)

// isScreen tells once per encoding whether the luma plane y is screen
// content.
func (e *Encoder) isScreen(y []byte, w, h int) bool {
	if e.screen == 0 {
		e.screen = 1
		if screenContent(y, w, h, e.Parallel) {
			e.screen = 2
		}
	}
	return e.screen == 2
}

// screenContent reports whether the w x h luma plane is screen content.
func screenContent(y []byte, w, h int, parallel bool) bool {
	rows := h / 8
	if rows == 0 || w < 8 {
		return false
	}
	flat, few := make([]int, rows), make([]int, rows)
	runParallel(rows, parallel, func(r int) {
		for cx := 0; cx+8 <= w; cx += 8 {
			var vals [4]byte
			n := 0
		cell:
			for py := r * 8; py < r*8+8; py++ {
				for _, v := range y[py*w+cx : py*w+cx+8] {
					k := 0
					for k < n && vals[k] != v {
						k++
					}
					if k == n {
						if n == 4 {
							n = 5
							break cell
						}
						vals[n] = v
						n++
					}
				}
			}
			switch {
			case n == 1:
				flat[r]++
			case n <= 4:
				few[r]++
			}
		}
	})
	nf, nw := 0, 0
	for r := range flat {
		nf, nw = nf+flat[r], nw+few[r]
	}
	cells := rows * (w / 8)
	return float64(nf) >= screenFlat*float64(cells) && float64(nw) >= screenFew*float64(max(1, cells-nf))
}

// blendTreeQ is the tree's quality for quality q.
func blendTreeQ(q int) int {
	if q >= 100 {
		return q
	}
	return min(99, int(math.Round(float64(max(0, q))*99/blendTop)))
}

// blendRamp is 1 up to full, 0 from none on, linear between.
func blendRamp(q, full, none int) float64 {
	return max(0, min(1, float64(none-q)/float64(none-full)))
}

// blendSmooth is blendRamp eased at both ends (smoothstep).
func blendSmooth(q, full, none int) float64 {
	t := blendRamp(q, full, none)
	return t * t * (3 - 2*t)
}

// applyBlend sets the means of quality q the caller left unset and returns
// the function that restores the Encoder's settings.
func (e *Encoder) applyBlend(q int) func() {
	curves, cmin, ccalm, cbudget := e.Curves, e.CurveMin, e.CurveCalm, e.CurveBudget
	grain, gscale := e.FilmGrain, e.grainScale
	hyb, hhf, hflat, hhalf, hcomp, hq, hshare, hscr := e.Hybrid, e.HybridHF, e.HybridFlatChroma, e.HybridHalfMask, e.HybridCompact, e.hybridQ, e.HybridShare, e.blendScreen
	e.screen = 0
	restore := func() {
		e.blendCurves, e.blendGrain, e.screen = false, false, 0
		e.Curves, e.CurveMin, e.CurveCalm, e.CurveBudget = curves, cmin, ccalm, cbudget
		e.FilmGrain, e.grainScale = grain, gscale
		e.Hybrid, e.HybridHF, e.HybridFlatChroma, e.HybridHalfMask, e.HybridCompact, e.hybridQ, e.HybridShare, e.blendScreen = hyb, hhf, hflat, hhalf, hcomp, hq, hshare, hscr
	}
	if e.Curves == 0 && e.CurveCells == 0 {
		if b := int(math.Round(100 * blendRamp(q, blendCurveFull, blendCurveNone))); b >= blendCurveMin {
			e.Curves, e.CurveMin, e.CurveCalm, e.CurveBudget = 4, 32, 60, b
			e.blendCurves = true
		}
	}
	if !e.FilmGrain {
		if f := blendSmooth(q, blendGrainFull, blendGrainNone); f > 0 {
			e.FilmGrain, e.grainScale, e.blendGrain = true, f, true
		}
	}
	if !e.Hybrid && q >= blendScreenQS {
		// Below blendTop only on screen content (the encoder tells).
		e.Hybrid, e.blendScreen = true, true
		e.HybridHF = [4]float64{1.5, 0, 1, blendTop}
		e.HybridFlatChroma, e.HybridHalfMask, e.HybridCompact = false, false, true
		e.hybridQ = q
		if e.HybridShare == 0 {
			e.HybridShare = 1
		}
	}
	return restore
}

// scaleGrain scales the strengths of a grain model by f (0 to 1).
func scaleGrain(fg *filmGrain, f float64) {
	for k := range fg.scale {
		fg.scale[k] = uint8(math.Round(float64(fg.scale[k]) * f))
	}
	for k := range fg.chroma {
		fg.chroma[k] = uint8(math.Round(float64(fg.chroma[k]) * f))
	}
}
