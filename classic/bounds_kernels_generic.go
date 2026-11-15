//go:build !(arm64 || amd64) || purego

package classic

func boundsBase64(sm []byte, W int, l41, h41, l14, h14, l22, h22 []byte) {
	boundsBase64Go(sm, W, l41, h41, l14, h14, l22, h22)
}

func boundsPairs(lo, hi, sl, sh []byte) { boundsPairsGo(lo, hi, sl, sh, 0) }

func boundsRows(lo, hi, al, ah, bl, bh []byte) { boundsRowsGo(lo, hi, al, ah, bl, bh, 0) }
