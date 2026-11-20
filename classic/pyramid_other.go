//go:build !(arm64 || amd64) || purego

package classic

func pyr2(r0, r1 []uint8, sum []uint16, lo, hi []uint8) { pyr2Go(r0, r1, sum, lo, hi, 0) }
