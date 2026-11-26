//go:build arm64 && !purego

package anchorhash

import "math"

// Sixteen independent neurons share each input load. The inputs are visited
// in training order, preserving the scalar arm64 fused multiply-add rounding.
var hiddenWeights [4][96][16]float32
var outputWeights [2][64][16]float32

func init() {
	for n, weights := range hashW1 {
		for i, w := range weights {
			hiddenWeights[n/16][i][n%16] = w
		}
	}
	for n, weights := range hashW2 {
		for i, w := range weights {
			outputWeights[n/16][i][n%16] = w
		}
	}
}

//go:noescape
func project16(input, weights, bias, out *float32, count int)

func projectHash(x *[96]float32) uint32 {
	var h [64]float32
	for group := range hiddenWeights {
		project16(&x[0], &hiddenWeights[group][0][0], &hashB1[group*16], &h[group*16], len(x))
	}
	for i, v := range h {
		h[i] = float32(math.Tanh(float64(v)))
	}
	var scores [32]float32
	for group := range outputWeights {
		project16(&h[0], &outputWeights[group][0][0], &hashB2[group*16], &scores[group*16], len(h))
	}
	var bits uint32
	for i, v := range scores {
		if v >= 0 {
			bits |= 1 << i
		}
	}
	return bits
}
