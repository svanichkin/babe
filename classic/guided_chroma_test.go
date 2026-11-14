package classic

import "testing"

// referenceGuided is a direct float64 guided filter of one chroma channel.
func referenceGuided(pix []byte, w, h, c, r int, eps float64) []byte {
	mean := func(f func(x, y int) float64, x, y int) float64 {
		var s float64
		n := 0
		for yy := max(0, y-r); yy <= min(h-1, y+r); yy++ {
			for xx := max(0, x-r); xx <= min(w-1, x+r); xx++ {
				s += f(xx, yy)
				n++
			}
		}
		return s / float64(n)
	}
	I := func(x, y int) float64 { return float64(pix[(y*w+x)*4]) }
	P := func(x, y int) float64 { return float64(pix[(y*w+x)*4+c]) }
	a, b := make([]float64, w*h), make([]float64, w*h)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			mI, mP := mean(I, x, y), mean(P, x, y)
			mII := mean(func(x, y int) float64 { return I(x, y) * I(x, y) }, x, y)
			mIP := mean(func(x, y int) float64 { return I(x, y) * P(x, y) }, x, y)
			a[y*w+x] = (mIP - mI*mP) / (mII - mI*mI + eps)
			b[y*w+x] = mP - a[y*w+x]*mI
		}
	}
	out := make([]byte, w*h)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			ma := mean(func(x, y int) float64 { return a[y*w+x] }, x, y)
			mb := mean(func(x, y int) float64 { return b[y*w+x] }, x, y)
			out[y*w+x] = byte(max(0, min(255, int(ma*I(x, y)+mb+0.5))))
		}
	}
	return out
}

func TestGuidedChromaMatchesReference(t *testing.T) {
	var state uint32 = 7
	next := func() byte {
		state = state*1664525 + 1013904223
		return byte(state >> 24)
	}
	for _, dims := range [][2]int{{1, 1}, {2, 5}, {7, 3}, {33, 70}, {70, 131}} {
		w, h := dims[0], dims[1]
		pix := make([]byte, w*h*4)
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				o := (y*w + x) * 4
				// A luma edge with block-constant chroma, plus noise.
				v := 60
				if x+y/2 > w/2 {
					v = 190
				}
				pix[o] = byte(v + int(next()%16))
				pix[o+1], pix[o+2] = byte(100+(x/8)*7), byte(150-(y/8)*5)
				pix[o+3] = 255
			}
		}
		want := [2][]byte{referenceGuided(pix, w, h, 1, guidedChromaRadius, float64(guidedChromaEps)), referenceGuided(pix, w, h, 2, guidedChromaRadius, float64(guidedChromaEps))}
		for _, parallel := range []bool{false, true} {
			got := append([]byte(nil), pix...)
			d := NewDecoder()
			d.Parallel = parallel
			d.guidedChroma(got, w*4, w, h)
			for i := 0; i < w*h; i++ {
				if got[i*4] != pix[i*4] {
					t.Fatalf("%dx%d: luma changed", w, h)
				}
				for c := 0; c < 2; c++ {
					if diff := int(got[i*4+1+c]) - int(want[c][i]); diff < -1 || diff > 1 {
						t.Fatalf("%dx%d parallel=%v pixel %d channel %d: %d, reference %d", w, h, parallel, i, c+1, got[i*4+1+c], want[c][i])
					}
				}
			}
		}
	}
}
