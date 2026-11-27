package brushpaint

import "math"

// The stamps told by an adaptive range coder: the code lengths of a model
// both ends keep from frame to frame (the bits an ideal range coder takes;
// a real one is within a fraction of a percent). A stamp: its kind; its size
// (by kind); its turn (kinds that turn, by kind); hardness and half
// opacity; the place as the high bits of x and y (eights, adaptive) and
// their low three bits as they are; the colour as its difference from the
// canvas under the stamp's centre before it (levels, adaptive by channel).

// adaptN: an adaptive model of n symbols.
type adaptN struct{ c []float64 }

func (a *adaptN) bits(v, n int) float64 {
	if a.c == nil {
		a.c = make([]float64, n)
	}
	if v < 0 || v >= n {
		return 32 // out of the alphabet (not seen)
	}
	var tot float64
	for _, c := range a.c {
		tot += c
	}
	p := (a.c[v] + 0.2) / (tot + 0.2*float64(n))
	a.c[v]++
	if tot > 8192 {
		for i := range a.c {
			a.c[i] /= 2
		}
	}
	return -math.Log2(p)
}

type stampModel struct {
	kind       adaptN
	size, turn [kinds]adaptN
	hard, half adaptN
	xh, yh     adaptN
	col        [3]adaptN
}

// colRange: a channel's colour levels (Y in 4s, Cb and Cr in 8s).
var colRange = [3]int{64, 32, 32}

// bits: the code length of s (the model learns it).
func (m *stampModel) bits(s Stamp) float64 {
	b := m.kind.bits(s.Kind, kinds)
	b += m.size[s.Kind].bits(s.Size, 9)
	if s.Kind != kRound && s.Kind != kHex {
		b += m.turn[s.Kind].bits(s.Turn, 64)
	}
	b += m.hard.bits(s.Hard, 2) + m.half.bits(s.Half, 2)
	b += m.xh.bits(s.X>>3, 512) + m.yh.bits(s.Y>>3, 512) + 6
	for k := 0; k < 3; k++ {
		n := colRange[k]
		b += m.col[k].bits(s.Col[k]-s.Pre[k]+n, 2*n+1)
	}
	return b
}
