//go:build arm64 && !purego

package pyr

//go:noescape
func inferRegionHash(input *[16]uint8, weights *[regionHashBits][16]uint8) uint16
