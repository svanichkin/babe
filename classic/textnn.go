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
	for cy := 0; cy < h/8; cy++ {
		for cx := 0; cx < w/8; cx++ {
			if m.Scores[cy*m.Width+cx] >= byte(threshold) {
				masks[(cy/8)*tw+cx/8] |= uint64(1) << uint((cy%8)*8+cx%8)
			}
		}
	}
	return masks, nil
}
