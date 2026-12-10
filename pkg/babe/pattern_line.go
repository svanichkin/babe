package babe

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

func maskBit(bits uint64, side, x, y int) uint64 {
	return bits >> (side*side - 1 - (y*side + x)) & 1
}
