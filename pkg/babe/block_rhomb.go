package babe

import "runtime"

// Block's corners (the user's idea): where four blocks meet (a vertex of
// the 4x4 grid, between four pixels), the luma's pixels within a rhombus of
// radius r around it (city-block distance d from the vertex, 1 for the four
// pixels at it) move toward the four pixels' mean, by (r+1-d)/(r+1): the
// staircase of flat blocks rounds off. The luma alone (the chroma has its
// blur), drawn in the goroutine that decoded the luma while the chroma is
// decoded and blurred (from blockRhombParallel pixels by chunks in
// parallel): a camera frame +1 to +3% (0.19 ms), Kodak +11 to +19%. Vertices whose four lumas differ by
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
// sizes by 4x4 cell), in the goroutine that decoded it (large pictures:
// their rows of vertices in chunks, in parallel). A row of vertices reads
// the plane as decoded within rows y0-3..y0+2 (band, its first row y0-3),
// the two above y0-1 drawn by the row before and kept from before it drew
// them (carry); where two rows' rhombi overlap (the upper's rows y0+1 and
// y0+2) the lower is drawn last. Between chunks: a chunk's last row draws
// those two rows into side (marked in sideSet), the next chunk's first row
// draws them in the plane (marked in lowSet); then, at each seam, side's
// pixels the lower row did not draw. Each chunk's top two rows as decoded
// are taken first (snaps).
func (d *Decoder) blockRhombi(y, kinds []byte, w, h int) {
	kw := (w + 3) / 4
	vw, vh := (w-1)/4, (h-1)/4 // the vertices at 4..: x0 = 4(i+1)
	if vw < 1 || vh < 1 {
		return
	}
	chunks := 1
	if d.Parallel && w*h >= blockRhombParallel {
		chunks = max(1, min(runtime.GOMAXPROCS(0), vh/8))
	}
	const above, rows = 3, 6
	per, seam := (rows+2)*w, 2*w
	d.rhombSrc[0] = grow(d.rhombSrc[0], chunks*per+4*(chunks+1)*seam)
	buf := d.rhombSrc[0]
	snaps := buf[chunks*per:][:(chunks+1)*seam]
	side := buf[chunks*per+(chunks+1)*seam:][:(chunks+1)*seam]
	sideSet := buf[chunks*per+2*(chunks+1)*seam:][:(chunks+1)*seam]
	lowSet := buf[chunks*per+3*(chunks+1)*seam:][:(chunks+1)*seam]
	from := func(t int) int { return t * vh / chunks } // chunk t's first row of vertices
	for t := range chunks + 1 {
		if y0 := 4 * (from(t) + 1); y0-3 < h {
			copy(snaps[t*seam:][:seam], y[(y0-3)*w:min(h, y0-1)*w])
		}
	}
	if chunks > 1 {
		clear(sideSet)
		clear(lowSet)
	}
	runParallel(chunks, chunks > 1, func(t int) {
		band := buf[t*per:][:rows*w]
		carry := buf[t*per+rows*w:][:2*w]
		copy(carry, snaps[t*seam:][:seam])
		j0, j1 := from(t), from(t+1)
		for j := j0; j < j1; j++ {
			y0 := 4 * (j + 1)
			below := j == j1-1 && t+1 < chunks // its rows y0+1, y0+2 into side
			first := j == j0 && t > 0          // its rows y0-3, y0-2 marked
			copy(band[:2*w], carry)
			copy(band[2*w:4*w], y[(y0-1)*w:(y0+1)*w])
			if y0+1 < h {
				if below {
					copy(band[4*w:6*w], snaps[(t+1)*seam:][:seam])
				} else {
					copy(band[4*w:], y[(y0+1)*w:min(h, y0+3)*w])
				}
			}
			if y0+3 <= h {
				copy(carry, band[4*w:6*w]) // rows y0+1, y0+2 for the next row
			}
			s := band[:min(rows, h-(y0-above))*w]
			base := (y0 - above) * w // the band's offset in the plane
			// dst is where the row dy of a rhombus draws, from column x for
			// n pixels; mark, when not nil, is set where it draws.
			dst := func(dy, x, n int) (out, mark []byte) {
				switch {
				case below && dy >= 1:
					k := (t+1)*seam + (dy-1)*w + x
					return side[k : k+n : k+n], sideSet[k : k+n : k+n]
				case first && dy <= -2:
					k := t*seam + (dy+3)*w + x
					o := (y0+dy)*w + x
					return y[o : o+n : o+n], lowSet[k : k+n : k+n]
				}
				o := (y0+dy)*w + x
				return y[o : o+n : o+n], nil
			}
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
				if x0 >= r && x0+r <= w && y0+r <= h && !below && !first {
					// Within the chunk: straight into the plane.
					o := y0*w + x0
					if r == 1 {
						a := m4 + 4
						for _, dy := range [2]int{-1, 0} {
							src := s[so+dy*w-1 : so+dy*w+1 : so+dy*w+1]
							out := y[o+dy*w-1 : o+dy*w+1 : o+dy*w+1]
							out[0] = byte((a + 4*int(src[0])) >> 3)
							out[1] = byte((a + 4*int(src[1])) >> 3)
						}
						continue
					}
					a1, a2, a3 := m4+8, 2*m4+8, 3*m4+8
					for _, dy := range [2]int{-3, 2} {
						src := s[so+dy*w-1 : so+dy*w+1 : so+dy*w+1]
						out := y[o+dy*w-1 : o+dy*w+1 : o+dy*w+1]
						out[0] = byte((a1 + 12*int(src[0])) >> 4)
						out[1] = byte((a1 + 12*int(src[1])) >> 4)
					}
					for _, dy := range [2]int{-2, 1} {
						src := s[so+dy*w-2 : so+dy*w+2 : so+dy*w+2]
						out := y[o+dy*w-2 : o+dy*w+2 : o+dy*w+2]
						out[0] = byte((a1 + 12*int(src[0])) >> 4)
						out[1] = byte((a2 + 8*int(src[1])) >> 4)
						out[2] = byte((a2 + 8*int(src[2])) >> 4)
						out[3] = byte((a1 + 12*int(src[3])) >> 4)
					}
					for _, dy := range [2]int{-1, 0} {
						src := s[so+dy*w-3 : so+dy*w+3 : so+dy*w+3]
						out := y[o+dy*w-3 : o+dy*w+3 : o+dy*w+3]
						out[0] = byte((a1 + 12*int(src[0])) >> 4)
						out[1] = byte((a2 + 8*int(src[1])) >> 4)
						out[2] = byte((a3 + 4*int(src[2])) >> 4)
						out[3] = byte((a3 + 4*int(src[3])) >> 4)
						out[4] = byte((a2 + 8*int(src[4])) >> 4)
						out[5] = byte((a1 + 12*int(src[5])) >> 4)
					}
					continue
				}
				if x0 >= r && x0+r <= w && y0+r <= h {
					// A seam's row: through dst.
					// v + (r+1-d)/(r+1)·(m4/4 - v), rounded: the numerator
					// a·m4 + (4(r+1)-4a)·v + 2(r+1) is not negative and
					// 4(r+1) is 8 or 16, a shift.
					if r == 1 {
						// The four pixels at the vertex, weight 1 of 2.
						a := m4 + 4
						for _, dy := range [2]int{-1, 0} {
							src := s[so+dy*w-1 : so+dy*w+1 : so+dy*w+1]
							out, _ := dst(dy, x0-1, 2)
							out[0] = byte((a + 4*int(src[0])) >> 3)
							out[1] = byte((a + 4*int(src[1])) >> 3)
						}
						continue
					}
					// r 3: rows y0-3..y0+2 of widths 2, 4, 6, 6, 4, 2,
					// weights by the distance (1 at the rim, 3 at the
					// vertex): (a·m4 + 8 + (16-4a)·v) >> 4.
					a1, a2, a3 := m4+8, 2*m4+8, 3*m4+8
					for _, dy := range [2]int{-3, 2} {
						src := s[so+dy*w-1 : so+dy*w+1 : so+dy*w+1]
						out, mark := dst(dy, x0-1, 2)
						out[0] = byte((a1 + 12*int(src[0])) >> 4)
						out[1] = byte((a1 + 12*int(src[1])) >> 4)
						if mark != nil {
							mark[0], mark[1] = 1, 1
						}
					}
					for _, dy := range [2]int{-2, 1} {
						src := s[so+dy*w-2 : so+dy*w+2 : so+dy*w+2]
						out, mark := dst(dy, x0-2, 4)
						out[0] = byte((a1 + 12*int(src[0])) >> 4)
						out[1] = byte((a2 + 8*int(src[1])) >> 4)
						out[2] = byte((a2 + 8*int(src[2])) >> 4)
						out[3] = byte((a1 + 12*int(src[3])) >> 4)
						if mark != nil {
							mark[0], mark[1], mark[2], mark[3] = 1, 1, 1, 1
						}
					}
					for _, dy := range [2]int{-1, 0} {
						src := s[so+dy*w-3 : so+dy*w+3 : so+dy*w+3]
						out, _ := dst(dy, x0-3, 6)
						out[0] = byte((a1 + 12*int(src[0])) >> 4)
						out[1] = byte((a2 + 8*int(src[1])) >> 4)
						out[2] = byte((a3 + 4*int(src[2])) >> 4)
						out[3] = byte((a3 + 4*int(src[3])) >> 4)
						out[4] = byte((a2 + 8*int(src[4])) >> 4)
						out[5] = byte((a1 + 12*int(src[5])) >> 4)
					}
					continue
				}
				for yy := max(0, y0-r); yy < min(h, y0+r); yy++ {
					dy := yy - y0
					ay := dy
					if ay < 0 {
						ay = -ay - 1
					}
					for xx := max(0, x0-r); xx < min(w, x0+r); xx++ {
						dx := xx - x0
						if dx < 0 {
							dx = -dx - 1
						}
						dd := dx + ay + 1
						if dd > r {
							continue
						}
						v := int(s[yy*w+xx-base])
						num := (r+1-dd)*(m4-4*v) + 4*(r+1)*v
						den := 4 * (r + 1)
						out, mark := dst(dy, xx, 1)
						out[0] = byte((num + den/2) / den)
						if mark != nil {
							mark[0] = 1
						}
					}
				}
			}
		}
	})
	// The seams: the upper row's pixels where the lower row drew none.
	for t := 1; t < chunks; t++ {
		y0 := 4 * (from(t) + 1)
		for dr := range 2 {
			yy := y0 - 3 + dr // within: a chunk's first row of vertices is not the last
			row := y[yy*w : yy*w+w]
			k0 := t*seam + dr*w
			for xx := range w {
				if sideSet[k0+xx] != 0 && lowSet[k0+xx] == 0 {
					row[xx] = side[k0+xx]
				}
			}
		}
	}
}

// blockRhombParallel is the least picture (pixels) whose rhombi are drawn by
// chunks in parallel: below it the luma's goroutine draws them while the
// chroma is decoded (on camera frames as fast as without them).
const blockRhombParallel = 1 << 18
