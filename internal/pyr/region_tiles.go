package pyr

import "image"

const regionTileSide = 8

// Split a paint command around reusable tiles. Tile coordinates stay aligned
// with the scene when the camera pans. Borders remain ordinary rectangles.
func (e *RegionEncoder) reuseTiles(b []byte, whole regionEdit, prediction []regionEdit, t, step int) []byte {
	costLimit := len(whole.data)
	if prediction != nil {
		costLimit = regionEditsSize(prediction)
		if costLimit == 0 {
			return e.applyPrediction(b, whole, prediction)
		}
	}
	r := whole.r
	firstX := r.Min.X + ((e.tilePhase.X - r.Min.X) & (regionTileSide - 1))
	firstY := r.Min.Y + ((e.tilePhase.Y - r.Min.Y) & (regionTileSide - 1))
	lastX := r.Max.X - ((r.Max.X - e.tilePhase.X) & (regionTileSide - 1))
	lastY := r.Max.Y - ((r.Max.Y - e.tilePhase.Y) & (regionTileSide - 1))
	if firstX >= lastX || firstY >= lastY {
		return e.applyPrediction(b, whole, prediction)
	}

	var tiles []image.Rectangle
	var edits []regionEdit
	var gaps []image.Rectangle
	var hits, covered int
	for y := firstY; y < lastY; y += regionTileSide {
		start := r.Min.X
		for x := firstX; x < lastX; x += regionTileSide {
			tile := image.Rect(x, y, x+regionTileSide, y+regionTileSide)
			tiles = append(tiles, tile)
			src := view(e.source, tile)
			noise := e.cameraNoise.region(tile)
			unchanged := noise.matches(src, view(e.work, tile), t)
			var v *regionVariant
			if !unchanged {
				v = e.variants.find(src, t, noise)
				if v == nil || !v.confirmed {
					continue
				}
			}
			if start < x {
				gaps = appendTileGap(gaps, image.Rect(start, y, x, y+regionTileSide))
			}
			start = x + regionTileSide
			covered++
			if v != nil {
				edits = append(edits, e.variantEdit(tile, v))
				hits++
			}
		}
		if start < r.Max.X {
			gaps = appendTileGap(gaps, image.Rect(start, y, r.Max.X, y+regionTileSide))
		}
	}
	chosen := false
	if covered > 0 {
		gaps = append(gaps, image.Rect(r.Min.X, r.Min.Y, r.Max.X, firstY),
			image.Rect(r.Min.X, lastY, r.Max.X, r.Max.Y))
		cost := 0
		for _, edit := range edits {
			cost += len(edit.data)
		}
		for _, gap := range gaps {
			if gap.Empty() {
				continue
			}
			patch := view(whole.px, gap.Sub(r.Min))
			edit := e.paintEdit(gap, patch, step, false)
			edits = append(edits, edit)
			cost += len(edit.data)
			if cost >= costLimit {
				break
			}
		}
		if cost < costLimit {
			chosen = true
			for _, edit := range edits {
				b = e.apply(b, edit)
			}
			e.Stats.HashHits += hits
			e.Stats.TileHits += hits
			e.Stats.TileSavings += len(whole.data) - cost
		}
	}
	if !chosen {
		b = e.applyPrediction(b, whole, prediction)
		if prediction != nil {
			return b
		}
	}
	// Define samples from the actual reconstructed canvas. Repeated
	// observations and a per-frame wire budget limit dictionary churn.
	for _, tile := range tiles {
		if e.tileLearnBudget < 16 {
			break
		}
		if chosen && matches(view(e.work, tile), view(e.prev, tile), 0) {
			continue
		}
		prior := len(b)
		b = e.learnRecurring(b, tile, view(e.work, tile))
		e.tileLearnBudget -= len(b) - prior
	}
	return b
}

// Merge consecutive bands with identical horizontal spans before encoding
// the pixel remainder.
func appendTileGap(gaps []image.Rectangle, next image.Rectangle) []image.Rectangle {
	for i := range gaps {
		r := &gaps[i]
		if r.Max.Y == next.Min.Y && r.Min.X == next.Min.X && r.Max.X == next.Max.X {
			r.Max.Y = next.Max.Y
			return gaps
		}
	}
	return append(gaps, next)
}
