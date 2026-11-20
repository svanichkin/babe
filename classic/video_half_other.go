//go:build !arm64 || purego

package classic

// halfSAD16: no kernel here (subSAD sums in Go).
func halfSAD16(src, r []byte, stride, rows, bx, by int) (int, bool) { return 0, false }
