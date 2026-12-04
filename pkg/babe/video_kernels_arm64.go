//go:build arm64 && !purego

package babe

//go:noescape
func sadNEON(a, b *byte, stride, n16, rows int) uint32

//go:noescape
func sadOffNEON(a, b *byte, stride, n16, rows, off int) uint32

//go:noescape
func sumNEON(a *byte, stride, n16, rows int) uint32

//go:noescape
func satSqDiffNEON(src, ref *byte, W int, sat *uint32, rows int)

//go:noescape
func satSumNEON(src *byte, W int, sat *uint32, rows int)

// sadRows is the sum of |a - b| over rows rows of w bytes (a multiple of
// 16, at most 64), stride apart.
func sadRows(a, b []byte, stride, w, rows int) int {
	if rows <= 0 {
		return 0
	}
	last := (rows-1)*stride + w - 1
	_, _ = a[last], b[last]
	return int(sadNEON(&a[0], &b[0], stride, w/16, rows))
}

// sadOffRows is the sum of |a - (b + off)| (b + off clamped to 0-255)
// over rows rows of w bytes (a multiple of 16, at most 64), stride apart.
func sadOffRows(a, b []byte, stride, w, rows, off int) int {
	if rows <= 0 {
		return 0
	}
	last := (rows-1)*stride + w - 1
	_, _ = a[last], b[last]
	return int(sadOffNEON(&a[0], &b[0], stride, w/16, rows, max(-255, min(255, off))))
}

// sumRows is the sum of the bytes of rows rows of w bytes (a multiple of
// 16, at most 64), stride apart.
func sumRows(a []byte, stride, w, rows int) int {
	if rows <= 0 {
		return 0
	}
	_ = a[(rows-1)*stride+w-1]
	return int(sumNEON(&a[0], stride, w/16, rows))
}

// satSqDiff fills rows 1..rows of a tile's table (see copyTable): 64 pixels
// a row, src against ref, rows W apart.
func satSqDiff(src, ref []byte, W int, sat *[65 * 65]uint32, rows int) {
	if rows <= 0 {
		return
	}
	last := (rows-1)*W + 63
	_, _ = src[last], ref[last]
	satSqDiffNEON(&src[0], &ref[0], W, &sat[1], rows)
}

// satSum fills rows 1..rows of a tile's table with the pixels of p.
func satSum(p []byte, W int, sat *[65 * 65]uint32, rows int) {
	if rows <= 0 {
		return
	}
	_ = p[(rows-1)*W+63]
	satSumNEON(&p[0], W, &sat[1], rows)
}

//go:noescape
func tap6NEON(dst, a, b, c, d, e, f *byte, n16 int)

// tap6Row is tap6RowGo from the first.
func tap6Row(dst, a, b, c, d, e, f []byte) {
	n := len(dst) / 16
	if n > 0 {
		last := n*16 - 1
		_, _, _, _, _, _ = a[last], b[last], c[last], d[last], e[last], f[last]
		tap6NEON(&dst[0], &a[0], &b[0], &c[0], &d[0], &e[0], &f[0], n)
	}
	tap6RowGo(dst, a, b, c, d, e, f, n*16)
}

//go:noescape
func avgNEON(dst, a, b *byte, n16 int)

// avgRow is avgRowGo from the first.
func avgRow(dst, a, b []byte) {
	n := len(dst) / 16
	if n > 0 {
		_, _ = a[n*16-1], b[n*16-1]
		avgNEON(&dst[0], &a[0], &b[0], n)
	}
	avgRowGo(dst, a, b, n*16)
}

//go:noescape
func sad8NEON(a, b *byte, sa, sb, rows int) uint32

// sad8 is the sum of |a - b| over rows rows (at most 256) of 8 bytes, a's
// rows sa apart, b's sb.
func sad8(a, b []byte, sa, sb, rows int) int {
	if rows <= 0 {
		return 0
	}
	_, _ = a[(rows-1)*sa+7], b[(rows-1)*sb+7]
	return int(sad8NEON(&a[0], &b[0], sa, sb, rows))
}
