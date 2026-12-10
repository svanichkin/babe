package babe

import (
	"math"
	"sync"
)

// Data for the planner's network (docs/BSP1_BACKLOG.md, item 18): a small
// network is to tell, at a node of 8x8 and up, whether the full search
// below it is worth running, from features that cost O(1) (the tile's
// summed-area tables). PlanLog collects the nodes and what the full search
// decided (cmd/planlog); nothing here changes the coding.

// PlanFeatures is the number of a planned node's features.
const PlanFeatures = 24

// PlanSample is a node the full search weighed splitting.
type PlanSample struct {
	F     [PlanFeatures]float32
	Split bool // the search split it (luma alone, or luma and chroma)
	BTC   bool // its leaf is two-tone
	Copy  bool // video: it copies the reference
	W, H  int
	Depth int
}

// PlanLog, when set, receives every node of at least planLogArea pixels,
// outside block cells, that the split test let the search split. It is
// called from the planner: set it only with a serial encoder (Parallel
// off) or make it safe for concurrent calls. The sample is reused.
var PlanLog func(s *PlanSample)

const planLogArea = 64

// satSum is the luma's sum and sum of squares over the block (x, y, w, h)
// of the current tile, from its summed-area table when there is one.
func (c *bspCoder) satSum(x, y, w, h int) (sum, sq float64) {
	if w <= 0 || h <= 0 {
		return 0, 0
	}
	if tab := c.rects; tab != nil {
		rx, ry := x-tab.tx, y-tab.ty
		sat := &tab.sat[0]
		i0, i1 := ry*65+rx, (ry+h)*65+rx
		a, b, e, f := &sat[i0], &sat[i0+w], &sat[i1], &sat[i1+w]
		s1, s2 := f[0]-b[0]-e[0]+a[0], f[1]-b[1]-e[1]+a[1]
		return float64(uint32(s1)), float64(uint32(s2))
	}
	st := c.planeStats(0, x, y, w, h)
	return float64(st.sum()), float64(st.sq())
}

// planFeatures fills s.F for the node (x, y) of cw x ch pixels in the image
// (w x h planned) at depth: its plain leaf's luma error lumaSSE and chroma
// cost chromaLeaf, the split test's outcome and the price of a bit lam (feature 9,
// once a curve weight, stays 1: the trained weights index it).
func (c *bspCoder) planFeatures(s *PlanSample, st splitStats, x, y, w, h, cw, ch, depth int, lumaSSE, chromaLeaf, lam float64, small, btcTried, btc bool) {
	n := float64(cw * ch)
	mean := float64(st.sum()) / n
	sm := float64(st.ssum()) / n
	vr := max(0, float64(st.sq())/n-mean*mean)
	l := max(lam, 1e-9) * n
	b2f := func(b bool) float32 {
		if b {
			return 1
		}
		return 0
	}
	lg := func(v float64) float32 { return float32(math.Log2(1 + max(0, v))) }
	f := &s.F
	f[0], f[1] = float32(math.Log2(float64(w))), float32(math.Log2(float64(h)))
	f[2] = float32(depth)
	f[3] = lg(c.splitT)
	f[4] = lg(lumaSSE / l)
	f[5] = lg(vr)
	f[6] = float32(max(sm-float64(st.lo), float64(st.hi)-sm) / 16)
	f[7] = lg(chromaLeaf / l)
	f[8], f[9], f[10] = b2f(small), 1, b2f(btcTried)
	f[11] = b2f(btc)
	// The quarters: their means against the node's and their spread.
	hw, hh := max(1, cw/2), max(1, ch/2)
	var qm [4]float64
	for k := 0; k < 4; k++ {
		qx, qy := x+(k&1)*hw, y+(k>>1)*hh
		qw, qh := hw, hh
		if k&1 == 1 {
			qw = cw - hw
		}
		if k>>1 == 1 {
			qh = ch - hh
		}
		sum, sq := c.satSum(qx, qy, qw, qh)
		qn := float64(max(1, qw*qh))
		qm[k] = sum / qn
		f[12+k] = float32((qm[k] - mean) / 16)
		f[16+k] = lg(sq/qn - qm[k]*qm[k])
	}
	f[20] = float32(math.Abs(qm[0]+qm[2]-qm[1]-qm[3]) / 32) // left against right
	f[21] = float32(math.Abs(qm[0]+qm[1]-qm[2]-qm[3]) / 32) // top against bottom
	f[22] = -1
	if c.copyTile {
		rc := satRectOf(c.tileX, c.tileY, x, y, cw, ch)
		f[22] = lg(float64(rc.sum(&c.copySat[0])) / l)
	}
	f[23] = float32(mean / 128)
	s.W, s.H, s.Depth = w, h, depth
}

// VideoLog (analysis), when set, gets every block a frame of video coded
// against a reference ends as: its size, whether it copies the reference,
// the planner's estimates (squared error weighed plus lambda times the
// bits) of the best without a copy and of the best copy, the best copy's
// luma squared error, and lambda. A pruned copy shows its lower bound. Set
// it only with a serial encoder; VideoLogReset before each frame.
var VideoLog func(w, h int, copied bool, inner, bestCopy, bestCopySSE, lam float64)

var (
	videoLogMu   sync.Mutex
	videoLogPlan = map[[4]int32][4]float64{}
)

// VideoLogReset forgets the planner's notes of the frame before.
func VideoLogReset() {
	videoLogMu.Lock()
	clear(videoLogPlan)
	videoLogMu.Unlock()
}

func (c *bspCoder) videoLog(x, y, w, h, index int, copied bool) {
	videoLogMu.Lock()
	v, ok := videoLogPlan[[4]int32{int32(x), int32(y), int32(w), int32(h)}]
	videoLogMu.Unlock()
	if !ok {
		return
	}
	VideoLog(min(w, c.ch.w-x), min(h, c.ch.h-y), copied, v[0], v[1], v[2], v[3])
}

// CopyLog (analysis), when set, gets every copy a frame of video codes:
// its size, shift and luma offset (in steps), the median of the shifts of
// the neighbouring copies (left, top, top-right or else top-left; none:
// zero; one: its shift; two: the median with zero, as H.264) and how many
// there were. Set it only with a serial encoder.
var CopyLog func(w, h int, mv, pred [2]int, nb, off int, sameLeft, sameTop bool)

func (c *bspCoder) copyLog(x, y, w, h int, mv [2]int, off int) {
	ch := c.ch
	if len(ch.copyMV) < ch.w*ch.h {
		ch.copyMV = make([][3]int8, ch.w*ch.h)
	}
	me := [3]int8{int8(mv[0]), int8(mv[1]), int8(off)}
	same := func(px, py int) bool {
		if !c.avail(px, py) {
			return false
		}
		o := py*ch.w + px
		return ch.copied[o] != 0 && ch.copyMV[ch.copyID[o]-1] == me
	}
	sameLeft, sameTop := same(x-1, y), same(x, y-1)
	var nbs [][2]int
	at := func(px, py int) bool {
		if !c.avail(px, py) {
			return false
		}
		o := py*ch.w + px
		if ch.copied[o] == 0 {
			return false
		}
		m := ch.copyMV[ch.copyID[o]-1]
		nbs = append(nbs, [2]int{int(m[0]), int(m[1])})
		return true
	}
	at(x-1, y)
	at(x, y-1)
	if !at(x+w, y-1) {
		at(x-1, y-1)
	}
	var pred [2]int
	n := len(nbs)
	switch n {
	case 1:
		pred = nbs[0]
	case 2, 3:
		for len(nbs) < 3 {
			nbs = append(nbs, [2]int{})
		}
		for k := range 2 {
			a, b, d := nbs[0][k], nbs[1][k], nbs[2][k]
			pred[k] = max(min(a, b), min(max(a, b), d))
		}
	}
	ch.copyMV[y*ch.w+x] = me
	CopyLog(min(w, ch.w-x), min(h, ch.h-y), mv, pred, n, off, sameLeft, sameTop)
}
