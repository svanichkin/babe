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
	blendTop       = 93
	blendCurveFull = 23
	blendCurveNone = 28
	blendGrainFull = 50
	blendGrainNone = 66
	blendCurveMin  = 10 // the least curve budget worth the search, bytes
	blendScreenQS  = 0 // screen content: the classic cells from here
	blendScreenCC  = 0 // screen content: our colour coder from here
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
	for _, t := range blendScreenTols {
		if q >= t.q {
			return t.tol
		}
	}
	return 160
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
