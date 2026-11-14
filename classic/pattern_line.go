package classic

import "math/bits"

// Line patterns. A two-tone block whose fg/bg boundary is close to a straight
// line can store that line instead of its mask: two points on the block's
// perimeter, A and B. Pixels to the left of A->B (positive cross product) are
// foreground, so the order of the points selects the side. All arithmetic is
// on integers. The decoder renders the edge with coverage: each pixel blends
// fg and bg by how many of its 4x4 sub-samples lie on the foreground side,
// which avoids the staircase of a hard mask.

// The perimeter of an n x n block has 4n lattice points, numbered clockwise
// from the top-left corner: top edge (k, 0), right edge (n, k-n), bottom
// edge (3n-k, n), left edge (0, 4n-k).
func perimeterPoint(n, k int) (int, int) {
	switch {
	case k < n:
		return k, 0
	case k < 2*n:
		return n, k - n
	case k < 3*n:
		return 3*n - k, n
	default:
		return 0, 4*n - k
	}
}

// lineIndexBits is the number of bits of a perimeter point index.
func lineIndexBits(n int) int {
	if n == 8 {
		return 5
	}
	return 4
}

// validLine reports whether A and B are distinct points that are not on the
// same block side, so that the line crosses the block.
func validLine(n, a, b int) bool {
	if a == b || a < 0 || b < 0 || a >= 4*n || b >= 4*n {
		return false
	}
	ax, ay := perimeterPoint(n, a)
	bx, by := perimeterPoint(n, b)
	return !(ax == bx && (ax == 0 || ax == n)) && !(ay == by && (ay == 0 || ay == n))
}

// lineSide returns the cross product sign test for a point in 1/8 pixels.
func lineSide(ax, ay, bx, by, px, py int) bool {
	return (bx-ax)*(py-ay)-(by-ay)*(px-ax) > 0
}

// lineMask returns the hard mask (pixel centres) in raster bit order.
func lineMask(n, a, b int) uint64 {
	ax, ay := perimeterPoint(n, a)
	bx, by := perimeterPoint(n, b)
	ax, ay, bx, by = ax*8, ay*8, bx*8, by*8
	var bits uint64
	for y := 0; y < n; y++ {
		for x := 0; x < n; x++ {
			bits <<= 1
			if lineSide(ax, ay, bx, by, x*8+4, y*8+4) {
				bits |= 1
			}
		}
	}
	return bits
}

// lineBlock renders the block: each pixel blends fg and bg by its coverage
// out of 16 sub-samples at (x + (2i+1)/8, y + (2j+1)/8). fg > bg.
func lineBlock(n, a, b int, fg, bg uint8, out *[64]byte) {
	ax, ay := perimeterPoint(n, a)
	bx, by := perimeterPoint(n, b)
	ax, ay, bx, by = ax*8, ay*8, bx*8, by*8
	dx, dy := bx-ax, by-ay
	diff := int(fg) - int(bg)
	for y := 0; y < n; y++ {
		for x := 0; x < n; x++ {
			cov := 0
			for j := 0; j < 4; j++ {
				// cross = dx*(py-ay) - dy*(px-ax), linear in px along a row.
				py := y*8 + 2*j + 1
				c := dx*(py-ay) - dy*(x*8+1-ax)
				for i := 0; i < 4; i++ {
					if c > 0 {
						cov++
					}
					c -= 2 * dy
				}
			}
			out[y*n+x] = byte(int(bg) + (diff*cov+8)/16)
		}
	}
}

// writeLine reconstructs a line block into rec.
func (st *smoothChannelState) writeLine(x0, y0, n, a, b int, fg, bg uint8) {
	var block [64]byte
	lineBlock(n, a, b, fg, bg, &block)
	w := st.geo.w
	for py := 0; py < n; py++ {
		copy(st.rec[(y0+py)*w+x0:(y0+py)*w+x0+n], block[py*n:py*n+n])
	}
}

// borderTransitions returns the perimeter points where the mask's border
// pixels change value, walking clockwise; a simple two-region mask with one
// boundary has exactly two.
func borderTransitions(bits uint64, n int, out *[64]int) int {
	// Border pixels clockwise with their position along the perimeter,
	// doubled so that pixel centres are odd.
	var px, pos [28]int
	m := 0
	add := func(x, y, t2 int) {
		px[m], pos[m] = int(maskBit(bits, n, x, y)), t2
		m++
	}
	for x := 0; x < n; x++ {
		add(x, 0, 2*x+1)
	}
	for y := 1; y < n; y++ {
		add(n-1, y, 2*(n+y)+1)
	}
	for x := n - 2; x >= 0; x-- {
		add(x, n-1, 2*(3*n-1-x)+1)
	}
	for y := n - 2; y >= 1; y-- {
		add(0, y, 2*(4*n-1-y)+1)
	}
	count := 0
	for i := 0; i < m; i++ {
		j := (i + 1) % m
		if px[i] == px[j] {
			continue
		}
		a, b := pos[i], pos[j]
		if b < a {
			b += 8 * n
		}
		out[count] = ((a+b)/4 + 4*n) % (4 * n) // midpoint, in lattice points
		count++
	}
	return count
}

// lineCandidate searches lines near the mask's two border crossings and
// returns the best by squared error against src (n x n source values), or
// ok false. Candidates are ranked by how many pixels their hard mask gets
// wrong, which also fixes their orientation; only the two best are rendered
// with coverage and compared with the source.
func lineCandidate(n int, mask uint64, fg, bg uint8, src *[64]int32) (a, b int, sse int64, ok bool) {
	var cross [64]int
	if borderTransitions(mask, n, &cross) != 2 {
		return 0, 0, 0, false
	}
	full := uint64(1)<<(n*n) - 1
	if n == 8 {
		full = ^uint64(0)
	}
	type cand struct{ a, b, miss int }
	var top [2]cand
	nTop := 0
	for da := -2; da <= 2; da++ {
		for db := -2; db <= 2; db++ {
			p := (cross[0] + da + 4*n) % (4 * n)
			q := (cross[1] + db + 4*n) % (4 * n)
			if !validLine(n, p, q) {
				continue
			}
			m := lineMask(n, p, q)
			if m == 0 || m == full {
				continue
			}
			c := cand{p, q, bits.OnesCount64(m ^ mask)}
			if flip := n*n - c.miss; flip < c.miss {
				// Swapping the points inverts the mask except at pixel
				// centres exactly on the line, so check the swapped mask.
				m2 := lineMask(n, q, p)
				if m2 == 0 || m2 == full {
					continue
				}
				c = cand{q, p, bits.OnesCount64(m2 ^ mask)}
			}
			switch {
			case nTop < len(top):
				top[nTop] = c
				nTop++
			case c.miss < top[0].miss || c.miss < top[1].miss:
				if top[0].miss > top[1].miss {
					top[0] = c
				} else {
					top[1] = c
				}
			}
		}
	}
	for t := 0; t < nTop; t++ {
		var block [64]byte
		lineBlock(n, top[t].a, top[t].b, fg, bg, &block)
		var e int64
		for i := 0; i < n*n; i++ {
			d := int64(src[i] - int32(block[i]))
			e += d * d
		}
		if !ok || e < sse {
			a, b, sse, ok = top[t].a, top[t].b, e, true
		}
	}
	return
}
