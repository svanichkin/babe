//go:build arm64 && !purego

package classic

//go:noescape
func planes2rgbaNEON(y, cb, cr, dst *byte, n int)

//go:noescape
func ycc2rgbaNEON(y, cb, cr, dst *byte, n int)

func planes2rgba(y, cb, cr, dst []byte) {
	n := len(y) &^ 15
	if n > 0 {
		_, _, _ = cb[n-1], cr[n-1], dst[4*n-1]
		planes2rgbaNEON(&y[0], &cb[0], &cr[0], &dst[0], n)
	}
	planes2rgbaGo(y, cb, cr, dst, n)
}

func ycc2rgba(y, cb, cr, dst []byte) {
	n := len(y) &^ 15
	if n > 0 {
		_, _, _ = cb[n-1], cr[n-1], dst[4*n-1]
		ycc2rgbaNEON(&y[0], &cb[0], &cr[0], &dst[0], n)
	}
	ycc2rgbaGo(y, cb, cr, dst, n)
}

//go:noescape
func rgba2yccNEON(pix, y, cb, cr *byte, n int)

// rgba2ycc converts len(y) RGBA pixels of pix into the planes y, cb and cr.
func rgba2ycc(pix, y, cb, cr []byte) {
	n := len(y) &^ 15
	if n > 0 {
		_, _, _ = cb[n-1], cr[n-1], pix[4*n-1]
		rgba2yccNEON(&pix[0], &y[0], &cb[0], &cr[0], n)
	}
	rgba2yccGo(pix, y, cb, cr, n)
}

//go:noescape
func dup2NEON(a, b, sa, sb *byte, n int)

// dup2 fills a and b with every byte of sa and sb twice: a[x] = sa[x/2].
func dup2(a, b, sa, sb []byte) {
	n := len(a) &^ 31
	if n > 0 {
		_, _, _ = b[n-1], sa[n/2-1], sb[n/2-1]
		dup2NEON(&a[0], &b[0], &sa[0], &sb[0], n)
	}
	dup2Go(a, b, sa, sb, n)
}
