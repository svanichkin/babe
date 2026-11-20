//go:build !(arm64 || amd64) || purego

package classic

func box3Row(p, c, n, o []byte, w int) { box3RowGo(p, c, n, o, w, 1) }

func satRows(src, sm []byte, W int, sat *[65 * 65][2]uint64, cw, ch int) {
	satRowsGo(src, sm, W, sat, cw, ch, 0)
}

func cell2Sums(src []byte, W int, dst *[32 * 32]uint16, cw, ch int) {
	cell2SumsGo(src, W, dst, cw, ch)
}

// hBlurSIMD and vBlurSIMD have no kernels here: Go blurs every pixel.
func hBlurSIMD(row, out []byte, r, inv int) int { return 0 }

func vBlurSIMD(col []uint16, add, sub, out []byte, inv int) int { return 0 }
