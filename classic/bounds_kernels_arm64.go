//go:build arm64 && !purego

package classic

// The rectangle bounds with NEON: byte minima and maxima 16 at a time.

//go:noescape
func boundsBase64NEON(sm *byte, W int, l41, h41, l14, h14, l22, h22 *byte)

//go:noescape
func boundsPairsNEON(lo, hi, sl, sh *byte, n int)

//go:noescape
func boundsRowsNEON(lo, hi, al, ah, bl, bh *byte, n int)

func boundsBase64(sm []byte, W int, l41, h41, l14, h14, l22, h22 []byte) {
	_ = sm[63*W+63]
	_, _, _, _, _, _ = l41[1023], h41[1023], l14[1023], h14[1023], l22[1023], h22[1023]
	boundsBase64NEON(&sm[0], W, &l41[0], &h41[0], &l14[0], &h14[0], &l22[0], &h22[0])
}

func boundsPairs(lo, hi, sl, sh []byte) {
	n := len(lo) &^ 15
	if n > 0 {
		_, _, _ = hi[n-1], sl[2*n-1], sh[2*n-1]
		boundsPairsNEON(&lo[0], &hi[0], &sl[0], &sh[0], n)
	}
	boundsPairsGo(lo, hi, sl, sh, n)
}

func boundsRows(lo, hi, al, ah, bl, bh []byte) {
	n := len(lo) &^ 15
	if n > 0 {
		_, _, _, _, _ = hi[n-1], al[n-1], ah[n-1], bl[n-1], bh[n-1]
		boundsRowsNEON(&lo[0], &hi[0], &al[0], &ah[0], &bl[0], &bh[0], n)
	}
	boundsRowsGo(lo, hi, al, ah, bl, bh, n)
}
