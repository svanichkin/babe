//go:build !arm64 || purego

package anchorhash

import "math"

func projectHash(x *[96]float32) uint32 {
	var h [64]float32
	for j := range h {
		s := hashB1[j]
		for i, v := range x {
			s += hashW1[j][i] * v
		}
		h[j] = float32(math.Tanh(float64(s)))
	}
	var out uint32
	for k := range 32 {
		s := hashB2[k]
		for j, v := range h {
			s += hashW2[k][j] * v
		}
		if s >= 0 {
			out |= 1 << k
		}
	}
	return out
}
