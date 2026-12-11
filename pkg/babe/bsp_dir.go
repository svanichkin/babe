package babe

import (
	"math"
	"math/bits"
)

// Split direction table. A node whose both cuts are allowed falls into a
// context cell: its shape, the log ratio of the error reductions of the two
// cuts (in half-unit buckets) and a quality bucket. bspDirShare holds, per
// cell, the share (per mille) of the full search's split nodes that needed
// the cut across x and across y; the plan skips a cut its cell needed in
// less than bspDirLimit of them. TestGenBSPDir builds the table.

const bspDirCells = 7 * 7 * 16 * 4

// bspDirLimit is the least share of a searched cut (0: search both) and
// bspDirMinArea the least area of a node the table decides for.
var (
	bspDirLimit   = 0.2
	bspDirMinArea = 32
)

// blockSSE is the weighted squared error of the block around its means over
// the luma and joint chroma planes, from the table's sums.
func (c *bspCoder) blockSSE(x, y, w, h int) float64 {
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

// bspDirRatio[k] is the error-reduction ratio at which bucket k+1 starts:
// e^((k-7)/2).
var bspDirRatio = func() (t [15]float64) {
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
func (c *bspCoder) dirCell(x, y, w, h int) int {
	p := c.blockSSE(x, y, w, h)
	gx := p - c.blockSSE(x, y, w/2, h) - c.blockSSE(x+w/2, y, w/2, h)
	gy := p - c.blockSSE(x, y, w, h/2) - c.blockSSE(x, y+h/2, w, h/2)
	rx, ry := max(0, gx)+1, max(0, gy)+1
	r := 0
	for r < 15 && rx >= bspDirRatio[r]*ry {
		r++
	}
	a, b := 7-bits.Len(uint(w)), 7-bits.Len(uint(h))
	return ((a*7+b)*16+r)*4 + c.dirQ
}

// dirSkips reports which cuts (across x, across y) the plan skips.
func (c *bspCoder) dirSkips(x, y, w, h int) (skip [2]bool) {
	cell := c.dirCell(x, y, w, h)
	if w*h <= bspOneDir && c.ch.ref != nil {
		// Video, one cut weighed: the one the table says wins more often.
		if bspDirShare[cell][0] >= bspDirShare[cell][1] {
			return [2]bool{false, true}
		}
		return [2]bool{true, false}
	}
	lim := c.dirLimit * 1000
	skip[0] = float64(bspDirShare[cell][0]) < lim
	skip[1] = float64(bspDirShare[cell][1]) < lim
	return skip // never both: no cell of the table is under bspDirLimit both ways
}

func b2i(b bool) int {
	if b {
		return 1
	}
	return 0
}

// bspOneDir: split video weighs one cut a node up to this area (dirSkips).
var bspOneDir = 64 // the largest area (0: none)
