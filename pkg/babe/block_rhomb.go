package babe

// Block's corners (the user's idea): where four blocks meet (a vertex of
// the 4x4 grid, between four pixels), the luma's pixels within a rhombus of
// radius r around it (city-block distance d from the vertex, 1 for the four
// pixels at it) move toward the four pixels' mean, by (r+1-d)/(r+1): the
// staircase of flat blocks rounds off. The luma alone (the chroma has its
// blur), drawn in the goroutine that decoded the luma while the chroma is
// decoded and blurred: on camera frames free, on Kodak +16 to +40% (the
// luma's goroutine the longest there). Vertices whose four lumas differ by
// more than blockRhombEdge are an edge and stay. Each rhombus reads the
// planes as decoded (the rhombi of neighbouring vertices overlap; the
// later one is drawn over): a band of six rows a row of vertices. On the display only: not in block video.

// blockRhombEdge is the largest luma range of a vertex's four pixels that
// is smoothed.
const blockRhombEdge = 64

// blockRhombR is the rhombus' radius at the vertex whose four 4x4 cells
// have the block sizes a, b, c, d (kinds): 3 where all four are blocks of 8
// (the flat staircase of the lowest qualities), 1 beside blocks of 4, none
// beside smaller ones (their own edges).
func blockRhombR(a, b, c, d byte) int {
	switch m := min(a, b, c, d); {
	case m >= 8:
		return 3
	case m >= 4:
		return 1
	}
	return 0
}

// blockRhombi draws the rhombi on the w x h luma plane y (kinds: its block
// sizes by 4x4 cell), in the goroutine that decoded it: a row of vertices
// reads the plane as decoded within rows y0-3..y0+2 (band, its first row
// y0-3), the two above y0-1 drawn by the row before and kept from before it
// drew them (carry); where two rows' rhombi overlap the lower is drawn last.
func (d *Decoder) blockRhombi(y, kinds []byte, w, h int) {
	kw := (w + 3) / 4
	vw, vh := (w-1)/4, (h-1)/4 // the vertices at 4..: x0 = 4(i+1)
	if vw < 1 || vh < 1 {
		return
	}
	const above, rows = 3, 6
	d.rhombSrc[0] = grow(d.rhombSrc[0], (rows+2)*w)
	band, carry := d.rhombSrc[0][:rows*w], d.rhombSrc[0][rows*w:(rows+2)*w]
	copy(carry, y[w:3*w]) // rows 1 and 2: y0-3 and y0-2 of the first row
	for j := range vh {
		y0 := 4 * (j + 1)
		copy(band[:2*w], carry)
		copy(band[2*w:], y[(y0-1)*w:min(h, y0+3)*w])
		if y0+3 <= h {
			copy(carry, band[4*w:6*w]) // rows y0+1, y0+2 for the next row
		}
		s := band[:min(rows, h-(y0-above))*w]
		base := (y0 - above) * w // the band's offset in the plane
		krow := (y0 / 4) * kw
		for i := range vw {
			x0 := 4 * (i + 1)
			k := krow + x0/4
			r := blockRhombR(kinds[k-kw-1], kinds[k-kw], kinds[k-1], kinds[k])
			if r == 0 {
				continue
			}
			so := y0*w + x0 - base // in the band
			q0, q1, q2, q3 := s[so-w-1], s[so-w], s[so-1], s[so]
			lo, hi := min(q0, q1, q2, q3), max(q0, q1, q2, q3)
			if hi-lo > blockRhombEdge || hi == lo {
				continue // an edge, or one value
			}
			m4 := int(q0) + int(q1) + int(q2) + int(q3)
			o := y0*w + x0
			if x0 >= r && x0+r <= w && y0+r <= h {
				// v + (r+1-d)/(r+1)·(m4/4 - v), rounded: the numerator
				// a·m4 + (4(r+1)-4a)·v + 2(r+1) is not negative and 4(r+1) is
				// 8 or 16, a shift.
				if r == 1 {
					// The four pixels at the vertex, weight 1 of 2.
					a := m4 + 4
					for _, off := range [4]int{-w - 1, -w, -1, 0} {
						y[o+off] = byte((a + 4*int(s[so+off])) >> 3)
					}
					continue
				}
				// r 3: rows y0-3..y0+2 of widths 2, 4, 6, 6, 4, 2, weights by
				// the distance (1 at the rim, 3 at the vertex): (a·m4 + 8 +
				// (16-4a)·v) >> 4, each row a slice of fixed length.
				a1, a2, a3 := m4+8, 2*m4+8, 3*m4+8
				for _, dy := range [2]int{-3, 2} {
					src := s[so+dy*w-1 : so+dy*w+1 : so+dy*w+1]
					dst := y[o+dy*w-1 : o+dy*w+1 : o+dy*w+1]
					dst[0] = byte((a1 + 12*int(src[0])) >> 4)
					dst[1] = byte((a1 + 12*int(src[1])) >> 4)
				}
				for _, dy := range [2]int{-2, 1} {
					src := s[so+dy*w-2 : so+dy*w+2 : so+dy*w+2]
					dst := y[o+dy*w-2 : o+dy*w+2 : o+dy*w+2]
					dst[0] = byte((a1 + 12*int(src[0])) >> 4)
					dst[1] = byte((a2 + 8*int(src[1])) >> 4)
					dst[2] = byte((a2 + 8*int(src[2])) >> 4)
					dst[3] = byte((a1 + 12*int(src[3])) >> 4)
				}
				for _, dy := range [2]int{-1, 0} {
					src := s[so+dy*w-3 : so+dy*w+3 : so+dy*w+3]
					dst := y[o+dy*w-3 : o+dy*w+3 : o+dy*w+3]
					dst[0] = byte((a1 + 12*int(src[0])) >> 4)
					dst[1] = byte((a2 + 8*int(src[1])) >> 4)
					dst[2] = byte((a3 + 4*int(src[2])) >> 4)
					dst[3] = byte((a3 + 4*int(src[3])) >> 4)
					dst[4] = byte((a2 + 8*int(src[4])) >> 4)
					dst[5] = byte((a1 + 12*int(src[5])) >> 4)
				}
				continue
			}
			for yy := max(0, y0-r); yy < min(h, y0+r); yy++ {
				dy := yy - y0
				if dy < 0 {
					dy = -dy - 1
				}
				for xx := max(0, x0-r); xx < min(w, x0+r); xx++ {
					dx := xx - x0
					if dx < 0 {
						dx = -dx - 1
					}
					dd := dx + dy + 1
					if dd > r {
						continue
					}
					v := int(s[yy*w+xx-base])
					num := (r+1-dd)*(m4-4*v) + 4*(r+1)*v
					den := 4 * (r + 1)
					y[yy*w+xx] = byte((num + den/2) / den)
				}
			}
		}
	}
}
