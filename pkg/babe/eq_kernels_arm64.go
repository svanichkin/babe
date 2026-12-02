//go:build arm64 && !purego

package babe

//go:noescape
func eqRowsNEON(y, co, cg, dst *byte, n8 int)

// eqRowsSIMD is eqRowsGo, 8 pixels at a time.
func eqRowsSIMD(y, co, cg, dst []byte) {
	n := len(y) / 8
	if n > 0 {
		_, _, _ = co[8*n-1], cg[8*n-1], dst[32*n-1]
		eqRowsNEON(&y[0], &co[0], &cg[0], &dst[0], n)
	}
	eqRowsGo(y, co, cg, dst, 8*n)
}
