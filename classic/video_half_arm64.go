//go:build arm64 && !purego

package classic

//go:noescape
func half2NEON(src, a, b *byte, sstride, rstride, rows int, out *[4]uint32)

//go:noescape
func half4NEON(src, a, b, c, e *byte, sstride, rstride, rows int, out *[4]uint32)

// halfSAD16 is subSAD for a half-pixel shift of 16 pixels a row (rows
// rows; src and the reference r a row stride apart, the reference's
// neighbour across at +bx, down at +by rows): the sum of |2s - a - b| or
// |4s - a - b - c - e|, and ok.
func halfSAD16(src, r []byte, stride, rows, bx, by int) (int, bool) {
	if rows <= 0 {
		return 0, true
	}
	last := (rows-1)*stride + 15
	_, _ = src[last], r[last+by*stride+bx]
	var out [4]uint32
	switch {
	case bx == 1 && by == 1:
		half4NEON(&src[0], &r[0], &r[1], &r[stride], &r[stride+1], stride, stride, rows, &out)
	case bx == 1:
		half2NEON(&src[0], &r[0], &r[1], stride, stride, rows, &out)
	default:
		half2NEON(&src[0], &r[0], &r[stride], stride, stride, rows, &out)
	}
	return int(out[0]) + int(out[1]) + int(out[2]) + int(out[3]), true
}
