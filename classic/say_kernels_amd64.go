//go:build amd64 && !purego

package classic

//go:noescape
func vsumSSE(rows **byte, wts *uint16, k int, dst *uint16, n int)

//go:noescape
func interleave3SSE(o, a, b, c *byte, n int)

// vsum sums the weighted rows into dst (vsumGo), 16 values at a time.
func vsum(rows [][]byte, wts []uint16, dst []uint16) {
	n := len(dst) &^ 15
	if n > 0 && len(rows) <= len(vsumPtrs{}) {
		var p vsumPtrs
		for j, r := range rows {
			p[j] = &r[:n][0]
		}
		_ = wts[len(rows)-1]
		vsumSSE(&p[0], &wts[0], len(rows), &dst[0], n)
	} else {
		n = 0
	}
	vsumGo(rows, wts, dst, n)
}

// vsumPtrs holds the rows of one vsum (as on arm64).
type vsumPtrs [32]*byte

// interleave3 packs the planes into o (interleave3Go), 16 pixels at a
// time, at least the last pixel in Go (the kernel writes a byte past its
// own).
func interleave3(o, a, b, c []byte) {
	n := (len(o)/3 - 1) &^ 15
	if n > 0 {
		_, _, _, _ = o[3*n], a[n-1], b[n-1], c[n-1]
		interleave3SSE(&o[0], &a[0], &b[0], &c[0], n)
	} else {
		n = 0
	}
	interleave3Go(o, a, b, c, n)
}
