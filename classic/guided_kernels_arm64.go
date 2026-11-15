//go:build arm64 && !purego

package classic

// The guided chroma kernels with NEON: four pixels a step, the same float32
// operations in the same order as the Go versions (no fused multiply-add),
// so the same pixels; the Go versions finish rows not a multiple of four.

//go:noescape
func guidedFitRowNEON(acc, add, sub *int32, invCols *float32, invRows, eps float32, ab *float32, w, n int)

//go:noescape
func guidedApplyRowNEON(facc, add, sub, invCols *float32, invRows float32, pix, cb, cr *byte, w, n int)

func guidedFitRow(acc, add, sub []int32, invCols []float32, invRows float32, ab []float32, w int) {
	n := w &^ 3
	if n > 0 {
		_, _, _, _, _ = acc[6*w-1], add[6*w-1], sub[6*w-1], invCols[w-1], ab[4*w-1]
		guidedFitRowNEON(&acc[0], &add[0], &sub[0], &invCols[0], invRows, guidedChromaEps, &ab[0], w, n)
	}
	guidedFitRowGo(acc, add, sub, invCols, invRows, ab, w, n)
}

func guidedApplyRow(facc, add, sub, invCols []float32, invRows float32, pix, cb, cr []byte, w int) {
	n := w &^ 3
	if n > 0 {
		_, _, _, _, _, _, _ = facc[4*w-1], add[4*w-1], sub[4*w-1], invCols[w-1], pix[4*w-1], cb[w-1], cr[w-1]
		guidedApplyRowNEON(&facc[0], &add[0], &sub[0], &invCols[0], invRows, &pix[0], &cb[0], &cr[0], w, n)
	}
	guidedApplyRowGo(facc, add, sub, invCols, invRows, pix, cb, cr, w, n)
}

//go:noescape
func guidedMomentsRowNEON(pix *byte, mom *int32, stride, n int)

//go:noescape
func boxSum7I32NEON(src, dst *int32, n int)

//go:noescape
func boxSum7F32NEON(src, dst *float32, n int)

func guidedMomentsRow(pix []byte, mom []int32, w, r int) {
	n := w &^ 3
	if n > 0 {
		_, _ = pix[4*w-1], mom[6*(w+2*r)-1]
		guidedMomentsRowNEON(&pix[0], &mom[r], w+2*r, n)
	}
	guidedMomentsRowGo(pix, mom, w, r, n)
}

func boxSumI32(src, dst []int32, w, r int) {
	n := 0
	if r == 3 {
		n = w &^ 3
		if n > 0 {
			_, _ = src[w+5], dst[w-1]
			boxSum7I32NEON(&src[0], &dst[0], n)
		}
	}
	boxSumI32Go(src, dst, w, r, n)
}

func boxSumF32(src, dst []float32, w, r int) {
	n := 0
	if r == 3 {
		n = w &^ 3
		if n > 0 {
			_, _ = src[w+5], dst[w-1]
			boxSum7F32NEON(&src[0], &dst[0], n)
		}
	}
	boxSumF32Go(src, dst, w, r, n)
}
