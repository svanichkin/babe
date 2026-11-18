package classic

// neuralTextCells converts the classifier's raster map to the existing
// hybrid bit masks. Only complete 8x8 cells enter the mask; the RGB colour
// coder also preserves partial border cells. RGB restoration protects cells from
// smoothing, grain and curve corrections during decoding.
func (e *Encoder) neuralTextCells(y []byte, w, h int) ([]uint64, error) {
	m, err := e.textDetector.Luma(y, w, h, w)
	if err != nil {
		return nil, err
	}
	threshold := e.TextNNThreshold
	if threshold == 0 {
		threshold = 160
	}
	threshold = min(255, max(1, threshold))
	tw, th := (w+63)/64, (h+63)/64
	masks := make([]uint64, tw*th)
	cw, ch := w/8, h/8
	on := make([]bool, cw*ch)
	for cy := 0; cy < ch; cy++ {
		for cx := 0; cx < cw; cx++ {
			on[cy*cw+cx] = m.Scores[cy*m.Width+cx] >= byte(threshold)
		}
	}
	// Holes: a flat cell (range at most nnHoleRange; the network never
	// scores flat cells) between ours left and right or above and below, or
	// with at least nnHoleMany of its eight neighbours ours, is ours too,
	// repeated so wider insides fill: left to the tree, the inside of a play
	// button took a dark smear from the patch between its neighbours. A
	// stray cell on a smooth ground fills nothing.
	cm := e.cells(y, w, h)
	for pass := 0; pass < nnHolePasses; pass++ {
		var add []int
		at := func(x, y int) bool { return x >= 0 && y >= 0 && x < cw && y < ch && on[y*cw+x] }
		for cy := 0; cy < ch; cy++ {
			for cx := 0; cx < cw; cx++ {
				if on[cy*cw+cx] || int(cm.f[cy*cw+cx].rng) > nnHoleRange {
					continue
				}
				n := 0
				for dy := -1; dy <= 1; dy++ {
					for dx := -1; dx <= 1; dx++ {
						if (dx != 0 || dy != 0) && at(cx+dx, cy+dy) {
							n++
						}
					}
				}
				if at(cx-1, cy) && at(cx+1, cy) || at(cx, cy-1) && at(cx, cy+1) || n >= nnHoleMany {
					add = append(add, cy*cw+cx)
				}
			}
		}
		if len(add) == 0 {
			break
		}
		for _, i := range add {
			on[i] = true
		}
	}
	for cy := 0; cy < ch; cy++ {
		for cx := 0; cx < cw; cx++ {
			if on[cy*cw+cx] {
				masks[(cy/8)*tw+cx/8] |= uint64(1) << uint((cy%8)*8+cx%8)
			}
		}
	}
	return masks, nil
}

// The holes filled among the network's cells (see neuralTextCells).
const (
	nnHoleRange  = 5
	nnHoleMany   = 5
	nnHolePasses = 4
)
