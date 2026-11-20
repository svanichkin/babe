//go:build !(arm64 || amd64) || purego

package classic

func sadRows(a, b []byte, stride, w, rows int) int { return sadRowsGo(a, b, stride, w, rows) }

func satSqDiff(src, ref []byte, W int, sat *[65 * 65]uint32, rows int) {
	satSqDiffGo(src, ref, W, sat, rows)
}

func satSum(p []byte, W int, sat *[65 * 65]uint32, rows int) { satSumGo(p, W, sat, rows) }
