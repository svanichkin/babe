package classic

import "math"

// The classic mode's scale with Say's cells at the bottom
// (Encoder.ClassicLadder; the command line's and BabeCam's classic mode,
// -cplain the mode's own scale): q0-q11 Say's cells (classic_say.go), from
// ladderMinCells at q0 to the picture's own 4x8 blocks at q11 (160x60 on
// 640x480, within Say's 160x80), the number of cells growing by the same
// ratio each step (88x36 on 352x288: 16x32 pixel cells at q0); never finer
// than the picture's pixels: finer cells cost up to twice the time and,
// past 2.8x5.6 pixels, lost to the classic mode at the same size. From
// q12 the classic mode from its q4 (its q3 is below Say's 4x8 by PSNR) to
// q100 (lossless, as it is), the chroma held back (ladderChroma). On
// camera frames Say goes from 330 B a frame to 2.8 KB, the classic mode
// picks up at 4 KB.
const (
	ladderSaySteps    = 12
	ladderMinCells    = 200 // the smallest file about the same at any size (330 B on camera frames)
	ladderClassicFrom = 4
	ladderChromaFrom  = 15
)

// Ladder is what quality q (0-100) of the ladder codes on a w x h picture:
// Say's cells at scale say (above 0: Encoder.ClassicSay), else the classic
// mode at quality inner, its chroma at quality chroma (Encoder.ClassicChromaQ,
// 0: as the luma).
func Ladder(q, w, h int) (say float64, inner, chroma int) {
	q = max(0, min(100, q))
	if q < ladderSaySteps {
		cols, rows := sayGrid(w, h, 1)
		full := float64(cols * rows)
		lo := min(full, ladderMinCells)
		cells := lo * math.Pow(full/lo, float64(q)/float64(ladderSaySteps-1))
		return max(1, math.Sqrt(float64(w*h)/(32*cells))), 0, 0
	}
	if q == 100 {
		return 0, 100, 0
	}
	n := ladderSaySteps
	inner = ladderClassicFrom + int(math.Round(float64(q-n)*float64(100-ladderClassicFrom)/float64(100-n)))
	return 0, inner, ladderChroma(inner)
}

// ladderChroma is the chroma's quality under the classic quality q: from
// ladderChromaFrom to q40 the classic mode's bytes went to the chroma alone
// (to 52 dB on camera frames, the luma at 36-37), so the chroma stays at
// ladderChromaFrom's (41 dB) while the luma climbs to 41 dB at q40, then
// catches up by q70 (the chroma's step is the finest from its q24 on:
// above, the classic mode as it is). At q30 on camera frames 13.3 KB
// instead of 21.7, the luma the same.
func ladderChroma(q int) int {
	return min(q, ladderChromaFrom+max(0, (q-40)*(24-ladderChromaFrom)/30))
}
