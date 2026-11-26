package pyr

const regionHashBits = 12

// The contrast gate feeds one fixed input to the learned projection.
var flatRegionHash = inferRegionHash(new([16]uint8), &regionHashWeights)

// Sample four luminance values per cell. The same learned projection operates
// on native 4×4 patches and on larger regions sampled down to 4×4.
func regionHash(p pixels) uint16 {
	var input [16]uint8
	luma := p.p[0]
	lo, hi := uint8(255), uint8(0)
	// On 2x2 and 4x4 patches all four samples per cell coincide.
	switch {
	case p.w == 2 && p.h == 2:
		a, b, c, d := luma[0], luma[1], luma[p.stride], luma[p.stride+1]
		lo, hi = min(a, b, c, d), max(a, b, c, d)
		if hi-lo < 12 {
			return flatRegionHash
		}
		input = [16]byte{a, a, b, b, a, a, b, b, c, c, d, d, c, c, d, d}
	case p.w == 4 && p.h == 4:
		for y := range 4 {
			row := luma[y*p.stride:][:4]
			copy(input[y*4:], row)
			lo = min(lo, row[0], row[1], row[2], row[3])
			hi = max(hi, row[0], row[1], row[2], row[3])
		}
	default:
		for y := 0; y < 4; y++ {
			y0, y1 := (4*y+1)*p.h/16*p.stride, (4*y+3)*p.h/16*p.stride
			for x := 0; x < 4; x++ {
				x0, x1 := (4*x+1)*p.w/16, (4*x+3)*p.w/16
				value := uint8((int(luma[y0+x0]) + int(luma[y0+x1]) + int(luma[y1+x0]) + int(luma[y1+x1]) + 2) / 4)
				input[4*y+x] = value
				lo, hi = min(lo, value), max(hi, value)
			}
		}
	}
	// Below the training contrast floor, noise can flip many signs.
	// Use a flat input and let pixel verification reject false matches.
	if hi-lo < 12 {
		return flatRegionHash
	}
	return inferRegionHash(&input, &regionHashWeights)
}

func inferRegionHashGo(input *[16]uint8, weights *[regionHashBits][16]uint8) (hash uint16) {
	for i, neuron := range weights {
		sum := 0
		for j, w := range neuron {
			sum += (int(w) - 128) * (int(input[j]) - 128)
		}
		if sum >= 0 {
			hash |= 1 << i
		}
	}
	return hash
}

type regionHashKey struct {
	width, height int
	hash          uint16
}
