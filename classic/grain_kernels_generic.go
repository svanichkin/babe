//go:build !(arm64 || amd64) || purego

package classic

func grainAdd(p []byte, step, x0, x1 int, s, t []int16) {
	grainAddGo(p, step, x0, x1, s, t)
}
