package pyr

import "image"

// Prediction is an existing cache reference or a copy from the preceding
// picture, followed by ordinary paint commands for the areas it missed.
func (e *RegionEncoder) predictPaint(whole regionEdit, t, step int, shift image.Point) []regionEdit {
	r := whole.r
	if r.Dx()*r.Dy() < 64 || min(r.Dx(), r.Dy()) < 4 {
		return nil
	}
	source := view(e.source, r)
	canvas := view(e.work, r)
	noise := e.cameraNoise.region(r)
	// Retaining prediction errors repeatedly is more visible than one
	// isolated cache hit. Keep the correction threshold below the normal
	// update threshold and bound the noise allowance.
	t = max(2, t/2)
	for channel := range noise {
		noise[channel] = min(noise[channel], max(8, 2*t))
	}
	bestBytes := len(whole.data)
	var best []regionEdit
	try := func(base regionEdit) {
		var gaps []image.Rectangle
		for y := 0; y < r.Dy(); y += 4 {
			y1 := min(y+4, r.Dy())
			start := -1
			for x := 0; x < r.Dx(); x += 4 {
				cell := image.Rect(x, y, min(x+4, r.Dx()), y1)
				if !noise.matches(view(source, cell), view(base.px, cell), t) {
					if start < 0 {
						start = x
					}
				} else if start >= 0 {
					gaps = appendTileGap(gaps, image.Rect(start, y, x, y1))
					start = -1
				}
			}
			if start >= 0 {
				gaps = appendTileGap(gaps, image.Rect(start, y, r.Dx(), y1))
			}
		}
		cost := len(base.data)
		edits := make([]regionEdit, 0, len(gaps)+1)
		if len(base.data) != 0 {
			edits = append(edits, base)
		}
		for _, gap := range gaps {
			patch := e.paintEdit(gap.Add(r.Min), view(whole.px, gap), step, false)
			cost += len(patch.data)
			if cost >= bestBytes {
				return
			}
			edits = append(edits, patch)
		}
		if cost < bestBytes {
			best, bestBytes = edits, cost
		}
	}
	try(regionEdit{px: canvas})
	if bestBytes == 0 {
		return best
	}

	sourceSig := signature(source)
	score := func(candidate thumbnail) int {
		valid := max(8, 2*t)
		var errorSum int
		for i, a := range sourceSig {
			errorSum += min(delta(a, candidate[i]), valid*3)
		}
		return errorSum
	}
	canvasScore := score(signature(canvas))
	bestMotionScore := canvasScore
	var motion regionEdit
	var motionSource image.Point
	for _, off := range [...]image.Point{
		shift.Mul(-1),
		{X: -1}, {X: 1}, {Y: -1}, {Y: 1},
		{X: -1, Y: -1}, {X: 1, Y: -1}, {X: -1, Y: 1}, {X: 1, Y: 1},
		{X: -2}, {X: 2}, {Y: -2}, {Y: 2},
	} {
		target := r.Add(off)
		if off == (image.Point{}) || !target.In(e.bounds) {
			continue
		}
		p := view(e.prev, target)
		if errorSum := score(signature(p)); errorSum < bestMotionScore {
			bestMotionScore = errorSum
			motion = regionEdit{r: r, px: p}
			motionSource = target.Min
		}
	}
	if !motion.r.Empty() {
		motion.data = moveCommand(r, motionSource, e.bounds.Dx())
		try(motion)
	}
	if e.DisableCache || len(e.variants.byHash) == 0 {
		return best
	}
	bestCacheScore := canvasScore
	var sample *regionVariant
	e.variants.hashGroups(regionHashKey{r.Dx(), r.Dy(), regionHash(source)}, func(group []*regionVariant) bool {
		for i := len(group) - 1; i >= max(0, len(group)-4); i-- {
			v := group[i]
			if !v.confirmed {
				continue
			}
			if errorSum := score(signature(v.px)); errorSum < bestCacheScore {
				bestCacheScore, sample = errorSum, v
			}
		}
		return false
	})
	if sample != nil {
		try(e.variantEdit(r, sample))
	}
	return best
}

// A nil prediction means full paint. A non-nil empty prediction means the
// reconstructed canvas is already within the correction tolerance.
func (e *RegionEncoder) applyPrediction(b []byte, whole regionEdit, prediction []regionEdit) []byte {
	if prediction == nil {
		return e.apply(b, whole)
	}
	start := len(b)
	for _, piece := range prediction {
		b = e.apply(b, piece)
		if piece.data[0] == useVariant {
			e.Stats.HashHits++
			e.Stats.PredictionHits++
		}
	}
	e.Stats.Predicted++
	e.Stats.PredictionSavings += len(whole.data) - (len(b) - start)
	return b
}

func regionEditsSize(edits []regionEdit) int {
	size := 0
	for _, edit := range edits {
		size += len(edit.data)
	}
	return size
}
