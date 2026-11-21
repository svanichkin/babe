package classic

import "math"

// The classic mode's scale with Say's cells at the bottom
// (Encoder.ClassicLadder; the command line's and BabeCam's classic mode,
// -cplain the mode's own scale), its steps about even in size from the
// smallest file to the largest lossy one: q0-q42 Say's cells
// (classic_say.go), from ladderMinCells at q0 to the picture's own 4x8
// blocks at q42 (160x60 on 640x480, within Say's 160x80), the cells about
// 7% more each step and never the same grid twice; never finer than the
// picture's pixels. From q43 the classic mode's q15-q99 (its scale is even
// in size: classicScaleTable), q100 lossless. On camera frames Say goes
// from 240 B to 1.8 KB (33.7 dB), the classic mode from 2.2 KB (34.0 dB)
// to 24 KB; below that the classic blocks blotch the colour and Say looks
// better (by eye, the user's).
const (
	ladderSaySteps    = 43
	ladderMinCells    = 200 // the smallest file about the same at any size (330 B on camera frames)
	ladderClassicFrom = 15  // the first classic quality as good as Say's 4x8 cells (by PSNR)
)

// Ladder is what quality q (0-100) of the ladder codes on a w x h picture:
// Say's cells at scale say (above 0: Encoder.ClassicSay), else the classic
// mode at quality inner.
func Ladder(q, w, h int) (say float64, inner int) {
	q = max(0, min(100, q))
	if q < ladderSaySteps {
		return ladderSay(q, w, h), 0
	}
	if q == 100 {
		return 0, 100
	}
	n := ladderSaySteps
	return 0, ladderClassicFrom + int(math.Round(float64(q-n)*float64(99-ladderClassicFrom)/float64(99-n)))
}

// SayScale is the scale of Say's cells (Encoder.ClassicSay) at quality q
// (0-100) of a w x h picture: the ladder's Say steps stretched over the
// whole range, from about 200 cells at q0 to the picture's 4x8 blocks at
// q100 (the command line's -t).
func SayScale(q, w, h int) float64 {
	q = max(0, min(100, q))
	return ladderSay((q*(ladderSaySteps-1)+50)/100, w, h)
}

// ladderSay is Say's scale at step q: the cells growing by one ratio from
// ladderMinCells to the picture's 4x8 blocks, each step's grid more cells
// than the one before while the scale allows.
func ladderSay(q, w, h int) float64 {
	cols, rows := sayGrid(w, h, 1)
	full := float64(cols * rows)
	lo := min(full, ladderMinCells)
	prev, s := 0, 0.0
	for k := 0; k <= q; k++ {
		cells := lo * math.Pow(full/lo, float64(k)/float64(ladderSaySteps-1))
		s = max(1, math.Sqrt(float64(w*h)/(32*cells)))
		for {
			c, r := sayGrid(w, h, s)
			if c*r > prev || s <= 1 {
				prev = c * r
				break
			}
			s = max(1, s*0.995)
		}
	}
	return s
}
