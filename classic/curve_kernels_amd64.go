//go:build amd64 && !purego

package classic

//go:noescape
func crvDiffuseSSE(c *int32, runs *crvRun, n, w int, factor int32)

func crvDiffuse(c []int32, runs []crvRun, w, channels int) {
	if channels != 3 {
		crvDiffuseGo(c, runs, w, channels)
		return
	}
	if len(runs) != 0 {
		crvDiffuseSSE(&c[0], &runs[0], len(runs), w, int32(crvSpread[4]))
	}
}
