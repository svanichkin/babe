package babe

import "math"

// The text cells' scale (Encoder.Mode ModeText, the command line's -t):
// q0-q100, each its own grid, about even in size, from textMinCells at the lowest to the
// picture's own 4x8 blocks (160x60 on 640x480, within the text's 160x80), the
// cells about 3% more each step and never the same grid twice; never
// finer than the picture's pixels. On camera frames from 240 B to 1.8 KB
// (33.7 dB).
const (
	textSteps    = 101
	textMinCells = 200 // the smallest file about the same at any size (330 B on camera frames)
)

// TextScale is the scale of text cells (Encoder.TextCellScale) at quality q
// (0-100) of a w x h picture: from about 200 cells at q0 to the picture's
// 4x8 blocks at q100 (the command line's -t).
func TextScale(q, w, h int) float64 {
	return textStep(max(0, min(100, q)), w, h)
}

// textStep is the text's scale at step q: the cells growing by one ratio from
// textMinCells to the picture's 4x8 blocks, each step's grid more cells
// than the one before while the scale allows.
func textStep(q, w, h int) float64 {
	cols, rows := textGrid(w, h, 1)
	full := float64(cols * rows)
	lo := min(full, textMinCells)
	prev, s := 0, 0.0
	for k := 0; k <= q; k++ {
		cells := lo * math.Pow(full/lo, float64(k)/float64(textSteps-1))
		s = max(1, math.Sqrt(float64(w*h)/(32*cells)))
		for {
			c, r := textGrid(w, h, s)
			if c*r > prev || s <= 1 {
				prev = c * r
				break
			}
			s = max(1, s*0.995)
		}
	}
	return s
}
