package babe

// Block's corners (the user's idea): where four blocks meet (a vertex of
// the 4x4 grid, between four pixels), the pixels within a rhombus of radius
// r around it (city-block distance d from the vertex, 1 for the four
// pixels at it) move toward the four pixels' mean, by (r+1-d)/(r+1): the
// staircase of flat blocks rounds off. Vertices whose four lumas differ by
// more than blockRhombEdge are an edge and stay. Each rhombus reads the
// planes as decoded (the rhombi of neighbouring vertices overlap; the
// later one is drawn over). On the display only: not in block video.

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

// blockRhombi draws the rhombi on the w x h planes (cb, cr nil: none),
// reading copies kept in d.
func (d *Decoder) blockRhombi(y, cb, cr, kinds []byte, w, h int) {
	kw := (w + 3) / 4
	planes := [3][]byte{y, cb, cr}
	var src [3][]byte
	for c, p := range planes {
		if p != nil {
			d.rhombSrc[c] = append(d.rhombSrc[c][:0], p[:w*h]...)
			src[c] = d.rhombSrc[c]
		}
	}
	runParallel(3, d.Parallel && w*h >= 64<<10, func(c int) {
		p, s := planes[c], src[c]
		if p == nil {
			return
		}
		ys := src[0]
		for y0 := 4; y0 < h; y0 += 4 {
			for x0 := 4; x0 < w; x0 += 4 {
				k := (y0/4)*kw + x0/4
				r := blockRhombR(kinds[k-kw-1], kinds[k-kw], kinds[k-1], kinds[k])
				if r == 0 {
					continue
				}
				i := y0*w + x0
				// The four lumas: an edge stays.
				a, b, e, f := ys[i-w-1], ys[i-w], ys[i-1], ys[i]
				lo, hi := min(a, b, e, f), max(a, b, e, f)
				if hi-lo > blockRhombEdge || hi == lo && c == 0 {
					continue
				}
				m4 := int(s[i-w-1]) + int(s[i-w]) + int(s[i-1]) + int(s[i])
				if c > 0 && s[i-w-1] == s[i-w] && s[i-w] == s[i-1] && s[i-1] == s[i] {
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
						v := int(s[yy*w+xx])
						// v + (r+1-dd)/(r+1)·(m4/4 - v), rounded.
						num := (r+1-dd)*(m4-4*v) + 4*(r+1)*v
						den := 4 * (r + 1)
						p[yy*w+xx] = byte((num + den/2) / den)
					}
				}
			}
		}
	})
}
