package babe

// The Go side of video's kernels (video_kernels_*.go): the plan's tables of
// copies and the sums of absolute differences the shifts are searched by.
// The kernels and these compute the same: the encoder's choices do not
// depend on the machine.

// copyTable fills sat, a tile's 65x65 summed-area table (row and column 0
// zero), with the squared differences of src against ref moved by mv
// (the edge's pixel outside the plane), W x H planes, the tile at (tx, ty);
// pixels of the tile outside the plane count none.
func copyTable(sat *[65 * 65]uint32, src, ref []byte, W, H, tx, ty int, mv [2]int) {
	clear(sat[:65])
	rows := min(64, H-ty)
	for r := 1; r <= rows; r++ {
		sat[r*65] = 0
	}
	if tx+64 <= W && tx+mv[0] >= 0 && tx+mv[0]+64 <= W && ty+mv[1] >= 0 && ty+mv[1]+rows <= H {
		satSqDiff(src[ty*W+tx:], ref[(ty+mv[1])*W+tx+mv[0]:], W, sat, rows)
	} else {
		// At the plane's edge: the rows made whole first (the reference's
		// edge pixel outside it; outside the plane both the same, none).
		var bs, br [64 * 64]byte
		n := min(64, W-tx)
		for r := range rows {
			copy(bs[r*64:r*64+n], src[(ty+r)*W+tx:])
			edgeRow(br[r*64:r*64+n], ref, W, H, tx+mv[0], ty+r+mv[1])
		}
		satSqDiff(bs[:], br[:], 64, sat, rows)
	}
	tableRest(sat, rows)
}

// sumTable fills sat as copyTable, with the pixels of p moved by mv.
func sumTable(sat *[65 * 65]uint32, p []byte, W, H, tx, ty int, mv [2]int) {
	clear(sat[:65])
	rows := min(64, H-ty)
	for r := 1; r <= rows; r++ {
		sat[r*65] = 0
	}
	if tx+64 <= W && tx+mv[0] >= 0 && tx+mv[0]+64 <= W && ty+mv[1] >= 0 && ty+mv[1]+rows <= H {
		satSum(p[(ty+mv[1])*W+tx+mv[0]:], W, sat, rows)
	} else {
		var bp [64 * 64]byte
		n := min(64, W-tx)
		for r := range rows {
			edgeRow(bp[r*64:r*64+n], p, W, H, tx+mv[0], ty+r+mv[1])
		}
		satSum(bp[:], 64, sat, rows)
	}
	tableRest(sat, rows)
}

// tableRest fills a table's rows below the plane (rows+1 on): each as the
// one above (they add none).
func tableRest(sat *[65 * 65]uint32, rows int) {
	for r := rows + 1; r <= 64; r++ {
		copy(sat[r*65:r*65+65], sat[(r-1)*65:r*65])
		sat[r*65] = 0
	}
}

// edgeRow fills dst with row sy of the W x H plane p from column sx on,
// the edge's pixel outside the plane (refAt).
func edgeRow(dst, p []byte, W, H, sx, sy int) {
	row := p[min(H-1, max(0, sy))*W:][:W]
	n := len(dst)
	lo := min(n, max(0, -sx))
	hi := min(n, max(lo, W-sx))
	for i := range dst[:lo] {
		dst[i] = row[0]
	}
	if hi > lo {
		copy(dst[lo:hi], row[sx+lo:sx+hi])
	}
	for i := range dst[hi:] {
		dst[hi+i] = row[W-1]
	}
}

// satRect is a block's four corners in a tile's tables (tableRect's), to
// sum it in many tables.
type satRect struct{ i0, i0w, i1, i1w int }

func satRectOf(tx, ty, x, y, w, h int) satRect {
	rx, ry := x-tx, y-ty
	i0, i1 := ry*65+rx, (ry+h)*65+rx
	return satRect{i0, i0 + w, i1, i1 + w}
}

// sum is the block summed in sat (as tableRect).
func (r satRect) sum(sat *[65 * 65]uint32) uint32 {
	return sat[r.i1w] - sat[r.i0w] - sat[r.i1] + sat[r.i0]
}

// tableRect is the sum over the block (x, y, w, h) of a tile at (tx, ty).
func tableRect(sat *[65 * 65]uint32, tx, ty, x, y, w, h int) uint32 {
	rx, ry := x-tx, y-ty
	i0, i1 := ry*65+rx, (ry+h)*65+rx
	return sat[i1+w] - sat[i0+w] - sat[i1] + sat[i0]
}

// blockSAD is the sum of |src - ref moved by (dx, dy)| over the block (bx,
// by, bw, bh), every rowStep-th row from its first, whole rows (the edge's
// pixel outside the plane).
func blockSAD(src, ref []byte, W, H, bx, by, bw, bh, dx, dy, rowStep int) int {
	rows := (bh + rowStep - 1) / rowStep
	if bw%16 == 0 && bw <= 64 && bx+dx >= 0 && bx+dx+bw <= W && by+dy >= 0 && by+dy+(rows-1)*rowStep < H {
		return sadRows(src[by*W+bx:], ref[(by+dy)*W+bx+dx:], W*rowStep, bw, rows)
	}
	if bw > 64 || rows > 64 {
		s := 0
		for y := 0; y < bh; y += rowStep {
			row := src[(by+y)*W+bx:]
			for x := range bw {
				d := int(row[x]) - int(refAt(ref, W, H, bx+x+dx, by+y+dy))
				if d < 0 {
					d = -d
				}
				s += d
			}
		}
		return s
	}
	// At the plane's edge, or not of whole 16s: the rows made whole first
	// (the edge's pixel outside the plane), the 16s by the kernel, the rest
	// one by one.
	var bs, br [64 * 64]byte
	for r := range rows {
		y := by + r*rowStep
		copy(bs[r*64:r*64+bw], src[y*W+bx:])
		edgeRow(br[r*64:r*64+bw], ref, W, H, bx+dx, y+dy)
	}
	n16 := bw &^ 15
	s := 0
	if n16 > 0 {
		s = sadRows(bs[:], br[:], 64, n16, rows)
	}
	if n16 < bw {
		for r := range rows {
			a, b := bs[r*64+n16:r*64+bw], br[r*64+n16:r*64+bw]
			for i, v := range a {
				d := int(v) - int(b[i])
				if d < 0 {
					d = -d
				}
				s += d
			}
		}
	}
	return s
}

func sadOffRowsGo(a, b []byte, stride, w, rows, off int) int {
	s := 0
	for r := range rows {
		ra, rb := a[r*stride:r*stride+w], b[r*stride:r*stride+w]
		for i, v := range ra {
			d := int(v) - max(0, min(255, int(rb[i])+off))
			if d < 0 {
				d = -d
			}
			s += d
		}
	}
	return s
}

func sumRowsGo(a []byte, stride, w, rows int) int {
	s := 0
	for r := range rows {
		for _, v := range a[r*stride : r*stride+w] {
			s += int(v)
		}
	}
	return s
}

func sadRowsGo(a, b []byte, stride, w, rows int) int {
	s := 0
	for r := range rows {
		ra, rb := a[r*stride:r*stride+w], b[r*stride:r*stride+w]
		for i, v := range ra {
			d := int(v) - int(rb[i])
			if d < 0 {
				d = -d
			}
			s += d
		}
	}
	return s
}

func satSqDiffGo(src, ref []byte, W int, sat *[65 * 65]uint32, rows int) {
	for ry := range rows {
		var row uint32
		s, r := src[ry*W:ry*W+64], ref[ry*W:ry*W+64]
		for rx := range 64 {
			d := int(s[rx]) - int(r[rx])
			row += uint32(d * d)
			sat[(ry+1)*65+rx+1] = sat[ry*65+rx+1] + row
		}
	}
}

func satSumGo(p []byte, W int, sat *[65 * 65]uint32, rows int) {
	for ry := range rows {
		var row uint32
		s := p[ry*W : ry*W+64]
		for rx := range 64 {
			row += uint32(s[rx])
			sat[(ry+1)*65+rx+1] = sat[ry*65+rx+1] + row
		}
	}
}

// sad8Go is sad8 in Go.
func sad8Go(a, b []byte, sa, sb, rows int) int {
	s := 0
	for r := range rows {
		ra, rb := a[r*sa:][:8], b[r*sb:][:8]
		for x, p := range ra {
			s += absInt(int(p) - int(rb[x]))
		}
	}
	return s
}
