package classic

import (
	"math"
	"math/bits"
)

// Split direction table. A node whose both cuts are allowed falls into a
// context cell: its shape, the log ratio of the error reductions of the two
// cuts (in half-unit buckets) and a quality bucket. bsm4DirShare holds, per
// cell, the share (per mille) of the full search's split nodes that needed
// the cut across x and across y; the plan skips a cut its cell needed in
// less than bsm4DirLimit of them. TestGenBSM4Dir builds the table.

const bsm4DirCells = 7 * 7 * 16 * 4

// bsm4DirLimit is the least share of a searched cut (0: search both) and
// bsm4DirMinArea the least area of a node the table decides for.
var (
	bsm4DirLimit   = 0.2
	bsm4DirMinArea = 32
)

// blockSSE is the weighted squared error of the block around its means over
// the luma and joint chroma planes, from the table's sums.
func (c *bsm3Coder) blockSSE(x, y, w, h int) float64 {
	if x >= c.ch.w || y >= c.ch.h {
		return 0
	}
	n := float64(min(w, c.ch.w-x) * min(h, c.ch.h-y))
	tab := c.rects
	rx, ry := x-tab.tx, y-tab.ty
	i0, i1 := ry*65+rx, (ry+h)*65+rx
	e := 0.0
	for p := 0; p <= len(c.joint); p++ {
		sat := &tab.sat[p]
		s1 := sat[i1+w][0] - sat[i0+w][0] - sat[i1][0] + sat[i0][0]
		s2 := sat[i1+w][1] - sat[i0+w][1] - sat[i1][1] + sat[i0][1]
		sum := float64(uint32(s1))
		v := max(0, float64(uint32(s2))-sum*sum/n)
		if p > 0 {
			v *= c.splitT / c.joint[p-1].splitT
		}
		e += v
	}
	return e
}

// bsm4DirRatio[k] is the error-reduction ratio at which bucket k+1 starts:
// e^((k-7)/2).
var bsm4DirRatio = func() (t [15]float64) {
	for k := range t {
		t[k] = math.Exp(float64(k-7) / 2)
	}
	return t
}()

// dirQBucket is the quality bucket of the direction table.
func dirQBucket(q int) int {
	switch {
	case q >= 45:
		return 3
	case q >= 20:
		return 2
	case q >= 6:
		return 1
	}
	return 0
}

// dirCell is the direction table cell of the node (x, y, w, h).
func (c *bsm3Coder) dirCell(x, y, w, h int) int {
	p := c.blockSSE(x, y, w, h)
	gx := p - c.blockSSE(x, y, w/2, h) - c.blockSSE(x+w/2, y, w/2, h)
	gy := p - c.blockSSE(x, y, w, h/2) - c.blockSSE(x, y+h/2, w, h/2)
	rx, ry := max(0, gx)+1, max(0, gy)+1
	r := 0
	for r < 15 && rx >= bsm4DirRatio[r]*ry {
		r++
	}
	a, b := 7-bits.Len(uint(w)), 7-bits.Len(uint(h))
	return ((a*7+b)*16+r)*4 + c.dirQ
}

// dirSkips reports which cuts (across x, across y) the plan skips.
func (c *bsm3Coder) dirSkips(x, y, w, h int) (skip [2]bool) {
	cell := c.dirCell(x, y, w, h)
	lim := c.dirLimit * 1000
	skip[0] = float64(bsm4DirShare[cell][0]) < lim
	skip[1] = float64(bsm4DirShare[cell][1]) < lim
	if skip[0] && skip[1] {
		return [2]bool{}
	}
	return skip
}

func b2i(b bool) int {
	if b {
		return 1
	}
	return 0
}
