//go:build arm64 && !purego

package babe

//go:noescape
func upRowNEON(dst, near, far *byte, n8 int)

// upRow is upRowGo over the whole row: the inner source pixels 8 at a
// time, the edges in Go.
func upRow(dst, near, far []byte, cw int) {
	n := 0
	if cw >= 10 {
		n = (cw - 2) / 8
		_, _ = near[8*n+1], far[8*n+1]
		_ = dst[16*n+1]
		upRowNEON(&dst[2], &near[0], &far[0], n)
	}
	upRowGo(dst, near, far, cw, 0, 1)
	upRowGo(dst, near, far, cw, 1+8*n, cw)
}
