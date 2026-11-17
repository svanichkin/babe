package classic

import (
	"math"
	"slices"
)

// Noise as grain (Encoder.Denoise, experimental, with Encoder.FilmGrain):
// the encoder takes the source's fine noise out before coding (an edge
// keeping bilateral filter whose range is Denoise times the noise level
// measured on the plane) and measures the grain on the source as it was;
// the grain model then says it is to be laid over every leaf, not only the
// large ones, so the decoder puts back a noise of the same character that
// the tree did not pay for.

// noiseSigma estimates the noise level of plane p (w x h): the median
// absolute difference from the 3x3 mean, as a Gaussian's sigma.
func noiseSigma(p, smooth []byte) float64 {
	var hist [256]int
	for i, v := range p {
		d := int(v) - int(smooth[i])
		hist[min(255, absInt(d))]++
	}
	half, n := len(p)/2, 0
	for d, c := range hist {
		n += c
		if n > half {
			// |x - mean3| of Gaussian noise has a median 0.6745 sqrt(8/9) sigma.
			return (float64(d) + 0.5) / (0.6745 * math.Sqrt(8.0/9))
		}
	}
	return 0
}

// denoisePlane filters p (w x h) in place by a 5x5 bilateral filter of
// spatial sigma 1.2 and range sigma sr.
func denoisePlane(p []byte, w, h int, sr float64, parallel bool) {
	if sr < 0.5 {
		return
	}
	src := slices.Clone(p)
	var rw [256]float32
	for d := range rw {
		rw[d] = float32(math.Exp(-float64(d*d) / (2 * sr * sr)))
	}
	var sw [5][5]float32
	for dy := -2; dy <= 2; dy++ {
		for dx := -2; dx <= 2; dx++ {
			sw[dy+2][dx+2] = float32(math.Exp(-float64(dx*dx+dy*dy) / (2 * 1.2 * 1.2)))
		}
	}
	parallelRows(parallel, w, h, func(y0, y1 int) {
		for y := y0; y < y1; y++ {
			for x := 0; x < w; x++ {
				c := int(src[y*w+x])
				var s, n float32
				for dy := -2; dy <= 2; dy++ {
					yy := max(0, min(h-1, y+dy))
					row := src[yy*w:]
					for dx := -2; dx <= 2; dx++ {
						v := int(row[max(0, min(w-1, x+dx))])
						k := sw[dy+2][dx+2] * rw[absInt(v-c)]
						s += k * float32(v)
						n += k
					}
				}
				p[y*w+x] = byte(min(255, max(0, int(s/n+0.5))))
			}
		}
	})
}
