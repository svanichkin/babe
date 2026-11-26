package pyr

import (
	"image"
	"math/rand/v2"
	"testing"
)

func TestRegionHashMatchesIntegerReference(t *testing.T) {
	rng := rand.New(rand.NewPCG(91, 52))
	for range 1024 {
		var input [16]uint8
		for i := range input {
			input[i] = uint8(rng.Uint32())
		}
		if got, want := inferRegionHash(&input, &regionHashWeights), inferRegionHashGo(&input, &regionHashWeights); got != want {
			t.Fatalf("hash = %03x, want %03x for %v", got, want, input)
		}
	}
}

func TestRegionHashBrightness(t *testing.T) {
	for _, side := range []int{4, 8, 16} {
		p := planes(image.NewYCbCr(image.Rect(0, 0, side, side), image.YCbCrSubsampleRatio444))
		for i := range p.p[0] {
			p.p[0][i] = uint8(32 + (19*i+i/side*13)%152)
		}
		before := regionHash(p)
		for i := range p.p[0] {
			p.p[0][i] += 24
		}
		if after := regionHash(p); before != after {
			t.Fatalf("%d×%d brightness shift changed hash %03x to %03x", side, side, before, after)
		}
	}
}
