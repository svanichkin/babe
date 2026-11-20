//go:build arm64 && !purego

package classic

//go:noescape
func box3RowNEON(p, c, n, o *byte, cnt int)

// box3Row smooths 16 pixels a step from x = 1 with NEON, the rest in Go.
func box3Row(p, c, n, o []byte, w int) {
	cnt := (w - 2) &^ 15
	if cnt > 0 {
		_, _, _, _ = p[cnt+1], c[cnt+1], n[cnt+1], o[cnt]
		box3RowNEON(&p[0], &c[0], &n[0], &o[1], cnt)
	}
	box3RowGo(p, c, n, o, w, 1+cnt)
}

//go:noescape
func satRowsNEON(src, sm *byte, W int, sat *[2]uint64, rows int)

// satRows fills the summed-area table of a tile (see satRowsGo); the rows
// of a tile a whole 64 pixels wide go to the kernel.
func satRows(src, sm []byte, W int, sat *[65 * 65][2]uint64, cw, ch int) {
	y0 := 0
	if cw == 64 && ch > 0 {
		_, _ = src[(ch-1)*W+63], sm[(ch-1)*W+63]
		satRowsNEON(&src[0], &sm[0], W, &sat[1], ch)
		y0 = ch
	}
	satRowsGo(src, sm, W, sat, cw, ch, y0)
}

//go:noescape
func cell2SumsNEON(src *byte, W int, dst *uint16)

// cell2Sums fills dst with the 2x2 cell sums of a tile (see cell2SumsGo).
func cell2Sums(src []byte, W int, dst *[32 * 32]uint16, cw, ch int) {
	if cw == 64 && ch == 64 {
		_ = src[63*W+63]
		cell2SumsNEON(&src[0], W, &dst[0])
		return
	}
	cell2SumsGo(src, W, dst, cw, ch)
}

//go:noescape
func hBlurNEON(row, out *byte, taps, inv, cnt int)

// hBlurSIMD blurs row into out from x = r, 16 pixels a step while the
// window stays within the row, by the sum of the 2r+1 pixels around x times
// inv (1/(2r+1) in 1/65536, rounded): the pixels done.
func hBlurSIMD(row, out []byte, r, inv int) int {
	cnt := (len(row) - 2*r) &^ 15
	if cnt > 0 {
		_, _ = row[cnt+2*r-1], out[r+cnt-1]
		hBlurNEON(&row[0], &out[r], 2*r+1, inv, cnt)
	}
	return max(0, cnt)
}

//go:noescape
func vBlurNEON(col *uint16, add, sub, out *byte, inv, cnt int)

// vBlurSIMD writes the column sums col times inv to out and moves them a
// row down (+add, -sub), 16 pixels a step: the pixels done.
func vBlurSIMD(col []uint16, add, sub, out []byte, inv int) int {
	cnt := len(out) &^ 15
	if cnt > 0 {
		_, _, _, _ = col[cnt-1], add[cnt-1], sub[cnt-1], out[cnt-1]
		vBlurNEON(&col[0], &add[0], &sub[0], &out[0], inv, cnt)
	}
	return cnt
}
