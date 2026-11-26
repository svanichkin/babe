//go:build !arm64 || purego

package pyr

func inferRegionHash(input *[16]uint8, weights *[regionHashBits][16]uint8) uint16 {
	return inferRegionHashGo(input, weights)
}
