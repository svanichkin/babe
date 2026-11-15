//go:build !(arm64 || amd64) || purego

package classic

// The guided chroma kernels in Go (assembly on arm64).

func guidedFitRow(acc, add, sub []int32, invCols []float32, invRows float32, ab []float32, w int) {
	guidedFitRowGo(acc, add, sub, invCols, invRows, ab, w, 0)
}

func guidedApplyRow(facc, add, sub, invCols []float32, invRows float32, pix, cb, cr []byte, w int) {
	guidedApplyRowGo(facc, add, sub, invCols, invRows, pix, cb, cr, w, 0)
}

func guidedMomentsRow(pix []byte, mom []int32, w, r int) { guidedMomentsRowGo(pix, mom, w, r, 0) }

func boxSumI32(src, dst []int32, w, r int) { boxSumI32Go(src, dst, w, r, 0) }

func boxSumF32(src, dst []float32, w, r int) { boxSumF32Go(src, dst, w, r, 0) }
