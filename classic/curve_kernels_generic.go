//go:build !(arm64 || amd64) || purego

package classic

func crvDiffuse(c []int32, runs []crvRun, w, channels int) {
	crvDiffuseGo(c, runs, w, channels)
}
