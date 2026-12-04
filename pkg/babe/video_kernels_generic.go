//go:build !(arm64 || amd64) || purego

package babe

func sadRows(a, b []byte, stride, w, rows int) int { return sadRowsGo(a, b, stride, w, rows) }

func satSqDiff(src, ref []byte, W int, sat *[65 * 65]uint32, rows int) {
	satSqDiffGo(src, ref, W, sat, rows)
}

func satSum(p []byte, W int, sat *[65 * 65]uint32, rows int) { satSumGo(p, W, sat, rows) }

func sadOffRows(a, b []byte, stride, w, rows, off int) int {
	return sadOffRowsGo(a, b, stride, w, rows, off)
}

func sumRows(a []byte, stride, w, rows int) int { return sumRowsGo(a, stride, w, rows) }

func tap6Row(dst, a, b, c, d, e, f []byte) { tap6RowGo(dst, a, b, c, d, e, f, 0) }

func avgRow(dst, a, b []byte) { avgRowGo(dst, a, b, 0) }

func sad8(a, b []byte, sa, sb, rows int) int { return sad8Go(a, b, sa, sb, rows) }
