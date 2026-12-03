package babe

import (
	"math"
	"math/bits"
	"sync"
)

// A tile plan discards branches whose quantized reconstruction does not
// justify their estimated bits. It also supplies leaf means to the coder,
// so leaf pixels are not scanned again while emitting entropy symbols.
// bspSplitRate scales the split threshold A into the plan's price of a
// bit (in squared error) at qualities up to 50.
var bspSplitRate = 0.25

// bspSplitK, when positive, replaces bspSplitRate: a bit costs K times
// the squared per-pixel limit.
var bspSplitK = 2.0

type bspPlanNode struct {
	bspKeptNode         // the decisions: what coding reads
	gen         uint32  // the plan generation (tile) that decided this node
	block       bool    // a hybrid cell, coded as the block mode does
	cost        float64 // the subtree's cost
	// The tree and cost when the chroma is inherited from above: only
	// luma decides.
	costL float64
}

// bspSplitDir lets square blocks choose the direction of their split.
var bspSplitDir = false

// bspSplitDirAll lets every block of both sides above 1 choose.
var bspSplitDirAll = true

// Rectangles of a tile: widths and heights 64>>a and 64>>b at every
// position that is a multiple of half their size (aligned or, for ternary
// splits, shifted by half). bspRectPos[a] counts the positions of a side
// of 64>>a; bspRectBase[a][b] is the first id of the 64>>a by 64>>b
// rectangles.
var bspRectPos = func() (t [7]int) {
	for a := 0; a < 7; a++ {
		if a == 6 {
			t[a] = 64
		} else {
			t[a] = 2<<a - 1
		}
	}
	return t
}()

const bspRectCount = 184 * 184

var bspRectBase = func() (t [7][7]int) {
	n := 0
	for a := 0; a < 7; a++ {
		for b := 0; b < 7; b++ {
			t[a][b] = n
			n += bspRectPos[a] * bspRectPos[b]
		}
	}
	return t
}()

// rectPos is the position index of an offset along a side of size n.
func rectPos(off, n int) int {
	if n == 1 {
		return off
	}
	return off / (n / 2)
}

// rectID identifies the block (x, y, w, h) of the tile at (tx, ty). A side
// 64>>a has positions at multiples of half of it (of 1 for a side of 1).
func rectID(tx, ty, x, y, w, h int) int {
	a, b := 7-bits.Len(uint(w)), 7-bits.Len(uint(h))
	return bspRectBase[a][b] + (y-ty)>>max(0, 5-b)*bspRectPos[a] + (x-tx)>>max(0, 5-a)
}

type bspPlan struct {
	nodes  [bspRectCount]bspPlanNode
	cur    uint32
	factor [bspSplitDepths]float64
	// Video's tables (bspCoder.copySat, copySatMV, copySums), kept with the
	// plan so that each frame's planners do not make them anew.
	copySat   *[3][65 * 65]uint32
	copySatMV []*[3][65 * 65]uint32
	copySums  []*[65 * 65]uint32
	// keep is keepPlan's scratch: a tile's nodes gathered here, then copied
	// out at their number (growing a slice tile by tile cleared and threw
	// away more memory than the plan holds).
	keep tilePlan
}

// usePlan gives the coder plan p, with the video tables kept in it.
func (c *bspCoder) usePlan(p *bspPlan) {
	c.splitPlan = p
	c.copySat, c.copySatMV, c.copySums = p.copySat, p.copySatMV, p.copySums
}

// bspJointChromaBits is the plan's estimate of the bits of a joint leaf's
// two chroma corrections, which are mostly zero.
var bspJointChromaBits = 4.0

// bspJointChromaTest lets chroma errors split joint blocks; otherwise
// chroma follows the luma tree.
var bspJointChromaTest = true

// bspJointRDQ is the estimated bits of a nonzero joint chroma correction:
// a leaf keeps the predicted chroma unless the error saved pays for them
// (0 disables).
var bspJointRDQ = 8.0

// splitStats sums a source block and bounds its smoothed pixels.
// The sums are packed in pairs, each half below 2^32 within a 64x64 tile
// (sq ≤ 4096·255²), so one addition merges two of them.
type splitStats struct {
	s1     uint64 // Σv | Σsmoothed<<32
	s2     uint64 // Σv²
	lo, hi byte
}

func (s splitStats) sum() uint32  { return uint32(s.s1) }
func (s splitStats) ssum() uint32 { return uint32(s.s1 >> 32) }
func (s splitStats) sq() uint32   { return uint32(s.s2) }

// add adds a pixel v with smoothed value sm and luma l.
func (s *splitStats) add(v, sm, l byte) {
	s.s1 += uint64(v) | uint64(sm)<<32
	s.s2 += uint64(uint32(v) * uint32(v))
	s.lo = min(s.lo, sm)
	s.hi = max(s.hi, sm)
}

// sse is the squared error of filling n pixels with v.
func (s splitStats) sse(v, n int64) float64 {
	return float64(int64(s.sq()) - 2*v*int64(s.sum()) + n*v*v)
}

func blockSplitStats(src, smooth []byte, stride, x, y, w, h int) splitStats {
	s := splitStats{lo: 255}
	for yy := y; yy < y+h; yy++ {
		row := src[yy*stride+x : yy*stride+x+w]
		sm := smooth[yy*stride+x : yy*stride+x+w]
		for i, v := range row {
			s.s1 += uint64(v) | uint64(sm[i])<<32
			s.s2 += uint64(uint32(v) * uint32(v))
			s.lo = min(s.lo, sm[i])
			s.hi = max(s.hi, sm[i])
		}
	}
	return s
}

// level is the quantized mean and sse the squared error of filling with it.
func (s splitStats) level(lv *levelMap, area int) (byte, float64) {
	idx := int(lv.near[(s.sum()+uint32(area)/2)/uint32(area)])
	v := int64(lv.lvl[idx])
	return byte(v), s.sse(v, int64(area))
}

// exceeds applies the split test with limits t (mean squared error) and d
// (smoothed pixel deviation).
func (s splitStats) exceeds(area int, t, d float64) bool {
	n := float64(area)
	mean, sm := float64(s.sum())/n, float64(s.ssum())/n
	return float64(s.sq())/n-mean*mean > t || max(sm-float64(s.lo), float64(s.hi)-sm) > d
}

func bspSplitFactor(area int) float64 {
	f := math.Pow(math.Sqrt(float64(area))/8, bspSplitSizePow)
	if bspSplitSmallCap > 0 {
		f = min(f, bspSplitSmallCap)
	}
	return f
}

// Free lists of plans and rectangle tables. Unlike a sync.Pool they survive
// garbage collections, which would otherwise free and reallocate them on
// every encode.
var (
	bspFreeMu    sync.Mutex
	bspFreePlans []*bspPlan
	bspFreeRects []*bspRectTable
)

func getBSPPlan() *bspPlan {
	bspFreeMu.Lock()
	defer bspFreeMu.Unlock()
	if n := len(bspFreePlans); n > 0 {
		p := bspFreePlans[n-1]
		bspFreePlans = bspFreePlans[:n-1]
		return p
	}
	return newBSPPlan()
}

func getBSPRects() *bspRectTable {
	bspFreeMu.Lock()
	defer bspFreeMu.Unlock()
	if n := len(bspFreeRects); n > 0 {
		r := bspFreeRects[n-1]
		bspFreeRects = bspFreeRects[:n-1]
		return r
	}
	return new(bspRectTable)
}

func newBSPPlan() *bspPlan {
	p := new(bspPlan)
	for d := range p.factor {
		p.factor[d] = bspSplitFactor(4096 >> d)
	}
	return p
}

var bspEmptyPlan bspPlanNode

func (c *bspCoder) planSplit(x, y, w, h, depth, index int) *bspPlanNode {
	if x >= c.ch.w || y >= c.ch.h {
		return &bspEmptyPlan
	}
	pl := c.splitPlan
	if node := &pl.nodes[index]; node.gen == pl.cur {
		return node
	}
	cw, ch := min(w, c.ch.w-x), min(h, c.ch.h-y)
	area := cw * ch
	rel := c.cellRel(x, y, w, h)
	if rel == cellPartial || rel == cellExact {
		// Hybrid: a block cutting a block cell is impossible; the cell
		// itself is coded apart (its cost is the same on every path).
		node := &pl.nodes[index]
		*node = bspPlanNode{gen: pl.cur, block: rel == cellExact}
		if rel == cellPartial {
			node.cost, node.costL = math.Inf(1), math.Inf(1)
		}
		return node
	}
	// Rate estimates: a split flag (and direction) per split, roughly
	// four bits per leaf level; not an exact trial of the adaptive coder.
	lam := c.splitT * c.splitRate
	node := &pl.nodes[index]
	*node = bspPlanNode{}
	if depth == 0 && c.copyTile && c.tileStatic && rel == cellNone {
		// Video: the tile stands still, copied whole (buildCopyStats).
		node.copy, node.gen = true, pl.cur
		node.cost, node.costL = lam*bspCopyBits, lam*bspCopyBits
		return node
	}
	chromaLeaf := 0.0
	uniform := true
	test := false
	var logS *PlanSample // PlanLog: this node's sample
	small := true        // splits into a side below 4 weighed (smallSplitKAt)
	if rel == cellCovers {
		// Holding block cells: it must split (no leaf to weigh), and its
		// chroma is not shared.
		node.costL, node.cost = math.Inf(1), math.Inf(1)
		test, uniform = true, false
	} else {
		st := c.rectStats(0, index, x, y, w, h, cw, ch)
		var sse float64
		node.level, sse = st.level(&c.ch.lv, area)
		lumaSSE := sse
		// Errors on edge curves weigh more (CurveWeight).
		wt := c.curveWeight(x, y, cw, ch)
		lumaLeaf := sse*wt + lam*bspLeafBits
		btcOK := c.btcOn && btcEligible(cw, ch)
		if btcOK {
			lumaLeaf += lam * bspBTCFlagBits
		}
		var cst [2]splitStats
		for k, j := range c.joint {
			cst[k] = c.rectStats(k+1, index, x, y, w, h, cw, ch)
			node.clevel[k], sse = cst[k].level(&j.ch.lv, area)
			// Chroma errors weigh as in separate coding: by the ratio of the
			// limits.
			chromaLeaf += sse * c.splitT / j.splitT * wt
			if bspChromaInhDev > 0 {
				// Only chroma that is uniform over the node may be shared.
				n := float64(area)
				mean := float64(cst[k].ssum()) / n
				dev := max(mean-float64(cst[k].lo), float64(cst[k].hi)-mean)
				if dev > bspChromaInhDev*float64(int(node.level)+16)/128 {
					uniform = false
				}
			}
		}
		if len(c.joint) > 0 {
			chromaLeaf += lam * bspJointChromaBits
		}
		if area > 1 && c.dirs(w, h) != nil {
			f := pl.factor[depth]
			if area != w*h {
				f = bspSplitFactor(area)
			}
			ft, fd := f/wt, f/math.Sqrt(wt)
			test = st.exceeds(area, c.splitT*ft, c.splitD*fd)
			for k, j := range c.joint {
				test = test || bspJointChromaTest && cst[k].exceeds(area, j.splitT*ft, j.splitD*fd)
			}
			if k := c.smallK; k > 0 {
				// Below a side of 4 only where the luma errs k times what a
				// split needs (smallSplitKAt).
				small = st.exceeds(area, c.splitT*ft*k, c.splitD*fd*k)
			}
		}
		if btcOK && lam > 0 {
			// Where the plain leaf's error is under bspBTCTryLo or at least
			// bspBTCTryHi times lambda a pixel a texture (almost) never wins:
			// no search.
			e := lumaSSE / (lam * float64(area))
			// And by the leaf's size only where a texture was kept for at
			// least about 1% of the fits (btcNarrowRange).
			r := btcNarrowRange(area)
			btcOK = e >= bspBTCTryLo && e < bspBTCTryHi && e >= r[0] && e < r[1]
		}
		if btcOK {
			if _, cost, ok := c.btcBest(x, y, cw, ch, node.level, lumaSSE, lam/wt, c.rects != nil); ok {
				lumaLeaf, node.btc = lumaLeaf+cost*wt, true
			}
		}
		node.costL = lumaLeaf
		node.cost = lumaLeaf + chromaLeaf
		if PlanLog != nil && test && area >= planLogArea && rel == cellNone {
			logS = new(PlanSample)
			c.planFeatures(logS, st, x, y, w, h, cw, ch, depth, lumaSSE, chromaLeaf, lam, wt, small, btcOK, node.btc)
		}
	}
	if area > 1 {
		if test {
			inh := bspChromaInherit && len(c.joint) > 0
			flag := 0.0
			if inh && bspJointPlan {
				flag = lam * bspChromaFlagBits
			}
			dirs := c.feasibleDirs(x, y, w, h)
			splitCost := lam
			if len(dirs) == 2 {
				splitCost += lam // the direction bit
			}
			// A leaf costs at least its luma bits: a bound for children
			// not yet planned.
			lb := lam * bspLeafBits
			sharedMin := flag + chromaLeaf
			// hopeless reports that a split cannot beat the best option
			// found, given the planned parts' costs and the least cost of
			// the rest (rest: a leaf's luma bits per unplanned part inside
			// the image; parts outside cost nothing).
			hopeless := func(aL, aF, rest, cost float64) bool {
				return bspPlanPrune && aL+rest+cost >= node.costL && aF+rest+cost+flag >= node.cost &&
					!(inh && bspJointPlan && uniform && aL+rest+cost+sharedMin < node.cost)
			}
			// least is the least cost of an unplanned part: a leaf's bits
			// (none outside the image).
			least := func(px, py, pw, ph int) float64 {
				if px >= c.ch.w || py >= c.ch.h {
					return 0
				}
				return lb
			}
			var skipDir [2]bool
			if c.dirLimit > 0 && len(dirs) == 2 && area >= c.dirMinArea && rel == cellNone {
				skipDir = c.dirSkips(x, y, w, h)
			}
			for _, dir := range dirs {
				if skipDir[b2i(dir)] {
					continue
				}
				if !small && (!dir && w/2 < 4 || dir && h/2 < 4) {
					continue // smallSplitKAt
				}
				tbit := 0.0
				if c.ternOK(w, h, dir) {
					tbit = lam // the ternary flag
				}
				x2, y2, w2, h2 := x+w/2, y, w/2, h
				if dir {
					x2, y2, w2, h2 = x, y+h/2, w, h/2
				}
				restB := least(x2, y2, w2, h2)
				a, b := &bspEmptyPlan, &bspEmptyPlan
				binary := !hopeless(0, 0, least(x, y, w2, h2)+restB, splitCost+tbit)
				if binary {
					a = c.planSplit(x, y, w2, h2, depth+1, rectID(c.tileX, c.tileY, x, y, w2, h2))
					binary = !hopeless(a.costL, a.cost, restB, splitCost+tbit)
				}
				if binary {
					b = c.planSplit(x2, y2, w2, h2, depth+1, rectID(c.tileX, c.tileY, x2, y2, w2, h2))
				}
				// Equal quantized leaves carry no additional signal (and
				// sibling leaves never repeat their luma). Otherwise keep the
				// children only when the reduction of error pays for their
				// bits.
				shared := chromaLeaf
				okL := binary && (a.splitL || b.splitL || a.block || b.block || a.level != b.level)
				if cand := a.costL + b.costL + splitCost + tbit; okL && cand < node.costL {
					node.splitL, node.dirL, node.ternL, node.costL = true, dir, false, cand
				}
				// Chroma coded per subtree below.
				if binary && (a.split || b.split || a.block || b.block || a.copy || b.copy || a.level != b.level || !bspExclLuma && a.clevel != b.clevel) {
					if cand := a.cost + b.cost + splitCost + tbit + flag; cand < node.cost {
						node.split, node.dir, node.tern, node.chere, node.cost = true, dir, false, false, cand
					}
				}
				// Chroma coded once here, the subtrees decided by luma.
				if inh && bspJointPlan && uniform && okL {
					if cand := a.costL + b.costL + splitCost + tbit + flag + shared; cand < node.cost {
						node.split, node.dir, node.tern, node.chere, node.cost = true, dir, false, true, cand
					}
				}
				cut := w // the side the direction cuts
				if dir {
					cut = h
				}
				if tbit > 0 && !(c.ternSide8 && cut < 8) && !c.fast && (small || cut/4 >= 4) {
					// 1:2:1: quarter, half (shifted by a quarter), quarter.
					var t [3]*bspPlanNode
					tc := splitCost + tbit
					// Each part costs at least a leaf's luma bits.
					parts := ternaryParts(x, y, w, h, dir)
					var leastFrom [4]float64
					for i := 2; i >= 0; i-- {
						r := parts[i]
						leastFrom[i] = leastFrom[i+1] + least(r[0], r[1], r[2], r[3])
					}
					dead := func(sumL, sumF float64, from int) bool {
						return hopeless(sumL, sumF, leastFrom[from], tc)
					}
					var sL, sF float64
					skip := dead(0, 0, 0)
					for i, r := range parts {
						if skip {
							break
						}
						dd := depth + 2
						if i == 1 {
							dd = depth + 1
						}
						t[i] = c.planSplit(r[0], r[1], r[2], r[3], dd, rectID(c.tileX, c.tileY, r[0], r[1], r[2], r[3]))
						sL, sF = sL+t[i].costL, sF+t[i].cost
						if i < 2 && dead(sL, sF, i+1) {
							skip = true
						}
					}
					if skip {
						continue
					}
					okL3 := (t[0].splitL || t[1].splitL || t[0].level != t[1].level) && (t[1].splitL || t[2].splitL || t[1].level != t[2].level)
					okF3 := (t[0].split || t[1].split || t[0].copy || t[1].copy || t[0].level != t[1].level) && (t[1].split || t[2].split || t[1].copy || t[2].copy || t[1].level != t[2].level)
					sumL := t[0].costL + t[1].costL + t[2].costL
					if cand := sumL + tc; okL3 && cand < node.costL {
						node.splitL, node.dirL, node.ternL, node.costL = true, dir, true, cand
					}
					if cand := t[0].cost + t[1].cost + t[2].cost + tc + flag; okF3 && bspExclLuma && cand < node.cost {
						node.split, node.dir, node.tern, node.chere, node.cost = true, dir, true, false, cand
					}
					if inh && bspJointPlan && uniform && okL3 {
						if cand := sumL + tc + flag + shared; cand < node.cost {
							node.split, node.dir, node.tern, node.chere, node.cost = true, dir, true, true, cand
						}
					}
				}
			}
		}
	}
	// Video: copying the reference costs its error and a bit; it wins
	// where the picture stands still.
	if c.copyTile && rel == cellNone {
		inner := node.cost // the best without a copy (VideoLog)
		best, bestY := math.Inf(1), 0.0
		note := func(cost, sseY float64) {
			if cost < best {
				best, bestY = cost, sseY
			}
		}
		wt := c.curveWeight(x, y, cw, ch)
		cwt := 1.0 // the chroma's
		if c.ch.half != nil {
			cwt = copyChroma
		}
		// The block in the tile's tables, found once for all of them.
		rc := satRectOf(c.tileX, c.tileY, x, y, cw, ch)
		sse0 := float64(rc.sum(&c.copySat[0]))
		cost := sse0*wt + lam*bspCopyBits
		for k, j := range c.joint {
			cost += float64(rc.sum(&c.copySat[k+1])) * c.splitT / j.splitT * wt * cwt
		}
		note(cost, sse0)
		if cost < node.cost {
			node.copy, node.copyMV, node.copyOff, node.cost = true, 0, 0, cost
		}
		// The same with the luma moved by its mean difference (rounded to
		// copyOffStep): costs the offset's bits. sum: the source's luma
		// less the reference's (as copySum).
		n := float64(cw * ch)
		st := float64(copyOffStep(c.ch))
		var src int64
		if bspCopyOffset {
			src = int64(rc.sum(c.copySums[0]))
		}
		offset := func(m int, sseY, rest, bits, sum float64) {
			if !bspCopyOffset || cw < c.copyOffMin || ch < c.copyOffMin {
				return
			}
			d := max(-bspCopyOffMax, min(bspCopyOffMax, math.Round(sum/n/st)))
			if d == 0 {
				return
			}
			dv := d * st
			sse := sseY - 2*dv*sum + n*dv*dv
			cost := sse*wt + rest + lam*(bits+copyOffBits[int(math.Abs(d))])
			note(cost, sse)
			if cost < node.cost {
				node.copy, node.copyMV, node.copyOff, node.cost = true, int8(m+1), int8(d), cost
			}
		}
		if bspCopyOffset {
			offset(-1, sse0, cost-sse0*wt-lam*bspCopyBits, bspCopyBits, float64(src-int64(rc.sum(c.copySums[1]))))
		}
		bits := c.mvBits
		for m := range c.planMVs {
			sseY := float64(rc.sum(&c.copySatMV[m][0]))
			sum := 0.0
			if bspCopyOffset {
				sum = float64(src - int64(rc.sum(c.copySums[m+2])))
			}
			// The least either copy by this shift could cost (the chroma's
			// error none; the offset's luma error the least any offset
			// leaves, its bits the fewest): as dear as the best, neither
			// is weighed (the same plan, less work).
			if sseY*wt+lam*bits >= node.cost {
				if !bspCopyOffset {
					continue
				}
				if max(0, sseY-sum*sum/n)*wt*(1-1e-9)+lam*(bits+copyOffBits[1]) >= node.cost {
					continue
				}
			}
			rest := 0.0
			for k, j := range c.joint {
				rest += float64(rc.sum(&c.copySatMV[m][k+1])) * c.splitT / j.splitT * wt * cwt
			}
			cost := sseY*wt + rest + lam*bits
			note(cost, sseY)
			if cost < node.cost {
				node.copy, node.copyMV, node.copyOff, node.cost = true, int8(m+1), 0, cost
			}
			offset(m, sseY, rest, bits, sum)
		}
		if VideoLog != nil {
			videoLogMu.Lock()
			videoLogPlan[[4]int32{int32(x), int32(y), int32(w), int32(h)}] = [4]float64{inner, best, bestY, lam}
			videoLogMu.Unlock()
		}
	}
	node.gen = pl.cur
	if logS != nil {
		logS.Split, logS.BTC, logS.Copy = node.split || node.splitL, node.btc, node.copy
		PlanLog(logS)
	}
	return node
}

// btcNarrowRange is where a leaf of area pixels tries a texture: its plain
// error a pixel, in lambdas. Found on a recorded call (300 frames, q50: 3.2
// million fits, 60 000 textures kept): outside these the textures kept
// were 2.5% of all, the fits 47% (video coding -10% cycles; photos -3 to
// -19% time, within 0.3% of the bytes).
func btcNarrowRange(area int) [2]float64 {
	switch {
	case area < 32:
		return [2]float64{1, 32}
	case area < 64:
		return [2]float64{0.5, 64}
	case area < 128:
		return [2]float64{0.5, 8}
	default:
		return [2]float64{0.5, 4}
	}
}

// smallSplitKAt is how much a block must err, against what a split needs,
// for the plan to weigh splitting it into a side below 4 at quality q
// (planSplit; the plan only, the stream as without it): 2^((60-q)/7.5)
// below q60 (16 at q30, 8 at 37.5, 4 at 45, 2 at 52.5), every split from
// q60 on. At the same size against weighing them all: 0.1-0.4 dB less at
// q20-50, about none from q60, the same best quality; video coding -23%
// cycles with narrow textures (btcNarrowRange), -14.5% alone. A side of 4
// at least everywhere (MinSide 4) was 40% faster but its quality stopped
// near q50 and fell after it.
func smallSplitKAt(q int) float64 {
	if q >= 60 {
		return 0
	}
	return math.Exp2(float64(60-q) / 7.5)
}

// bspCopyBits is the plan's price of copying a block of the reference
// (video): the flag, rarely more than a bit.
var bspCopyBits = 1.0

// buildCopyStats fills the tile's sums of squared differences between the
// source and the reference, per plane (video).
func (c *bspCoder) buildCopyStats(tx, ty int) {
	c.copyTile = c.ch.ref != nil && c.copyOK() && c.noisyCells == 0
	c.planMVs = c.planMVs[:0]
	c.tileStatic = false
	if !c.copyTile {
		return
	}
	if k := ty/bspTile*((c.ch.w+bspTile-1)/bspTile) + tx/bspTile; k < len(c.ch.copyOnly) && c.ch.copyOnly[k] {
		c.tileStatic = true // copied whole (Encoder.CopyOnly)
		return
	}
	defer func() {
		// A tile whose copy costs less than bspStaticBits bits of rate is
		// copied whole (any coded leaf costs more): neither searched for
		// shifts nor planned (planSplit).
		tw, th := min(64, c.ch.w-tx), min(64, c.ch.h-ty)
		cost := c.copySSE(0, tx, ty, tw, th)
		for k, j := range c.joint {
			cost += c.copySSE(k+1, tx, ty, tw, th) * c.splitT / j.splitT
		}
		if c.tileStatic = cost <= c.splitT*c.splitRate*bspStaticBits; c.tileStatic {
			return
		}
		if bspMotion {
			c.searchMVs(tx, ty)
		}
		if bspCopyOffset {
			c.buildCopySums(tx, ty)
		}
	}()
	if c.copySat == nil {
		c.copySat = new([3][65 * 65]uint32)
	}
	for p := 0; p < 1+len(c.joint); p++ {
		src, ref := c.src, c.ch.ref
		if p > 0 {
			src, ref = c.joint[p-1].src, c.joint[p-1].ch.ref
			if j := c.joint[p-1].ch; j.sub != 0 {
				ref = j.refUp
			}
		}
		copyTable(&c.copySat[p], src, ref, c.ch.w, c.ch.h, tx, ty, [2]int{})
	}
}

// bspStaticBits: a video tile copied whole for less distortion than this
// many bits' price is not planned (buildCopyStats).
const bspStaticBits = 2.0

// bspMotion lets a video tile's copies take the reference moved
// (experimental switch); bspMotionRange is how far, each way.
var (
	bspMotion      = true
	bspMotionRange = 8
)

// refAt is the reference's pixel at (x, y), the nearest edge's outside.
func refAt(ref []byte, w, h, x, y int) byte {
	return ref[min(h-1, max(0, y))*w+min(w-1, max(0, x))]
}

// searchMVs finds the tile's shifts of the reference (luma, within
// bspMotionRange each way): the whole tile's, then each quarter's where it
// matches better than no shift and the tile's by a tenth; each searched
// coarse (every other shift, every 4th row) then fine (a step each way,
// every other row), kept when it beats no shift by a tenth. It fills planMVs
// and their copySatMV.
func (c *bspCoder) searchMVs(tx, ty int) {
	W, H := c.ch.w, c.ch.h
	src, ref := c.src, c.ch.ref
	sad := func(bx, by, bw, bh, dx, dy, step int) int {
		return blockSAD(src, ref, W, H, bx, by, bw, bh, dx, dy, step)
	}
	R := bspMotionRange
	search := func(bx, by, bw, bh int) ([2]int, int, int) {
		best, bs := [2]int{}, sad(bx, by, bw, bh, 0, 0, 4)
		zero := bs
		for dy := -R; dy <= R; dy += 2 {
			for dx := -R; dx <= R; dx += 2 {
				if s := sad(bx, by, bw, bh, dx, dy, 4); s < bs {
					best, bs = [2]int{dx, dy}, s
				}
			}
		}
		c0 := best
		bs, zero = sad(bx, by, bw, bh, c0[0], c0[1], 2), sad(bx, by, bw, bh, 0, 0, 2)
		for dy := -1; dy <= 1; dy++ {
			for dx := -1; dx <= 1; dx++ {
				if d := [2]int{c0[0] + dx, c0[1] + dy}; max(abs(d[0]), abs(d[1])) <= R {
					if s := sad(bx, by, bw, bh, d[0], d[1], 2); s < bs {
						best, bs = d, s
					}
				}
			}
		}
		return best, bs, zero
	}
	add := func(mv [2]int) {
		for _, m := range c.planMVs {
			if m == mv {
				return
			}
		}
		c.planMVs = append(c.planMVs, mv)
	}
	// half is the best of the half and quarter pixels around the whole shift mv
	// and it (in quarter pixels), and its difference (bs the whole one's).
	half := func(mv [2]int, bs, bx, by, bw, bh int) ([2]int, int) {
		const unit = 4
		best := [2]int{unit * mv[0], unit * mv[1]}
		for st := unit / 2; st > 0; st /= 2 {
			o := best
			for dy := -st; dy <= st; dy += st {
				for dx := -st; dx <= st; dx += st {
					if dx == 0 && dy == 0 {
						continue
					}
					d := [2]int{o[0] + dx, o[1] + dy}
					r, whole := c.ch.shifted(d)
					if s := blockSAD(src, r, W, H, bx, by, bw, bh, whole[0], whole[1], 2); s < bs {
						best, bs = d, s
					}
				}
			}
		}
		return best, bs
	}
	tw, th := min(64, W-tx), min(64, H-ty)
	tile, bs, zero := search(tx, ty, tw, th)
	if c.ch.half != nil {
		h, hs := half(tile, bs, tx, ty, tw, th)
		if h != [2]int{} && hs*10 < zero*9 {
			add(h)
		}
		if bs*10 >= zero*9 {
			tile = [2]int{}
		}
	} else if tile != [2]int{} && bs*10 < zero*9 {
		add(tile)
	} else {
		tile = [2]int{}
	}
	if bspMotionQuarters {
		for q := range 4 {
			bx, by := tx+q%2*32, ty+q/2*32
			if bx >= W || by >= H {
				continue
			}
			bw, bh := min(32, W-bx), min(32, H-by)
			mv, s, z := search(bx, by, bw, bh)
			if c.ch.half != nil {
				h, hs := half(mv, s, bx, by, bw, bh)
				best := z
				for _, m := range c.planMVs {
					ref, whole := c.ch.shifted(m)
					best = min(best, blockSAD(src, ref, W, H, bx, by, bw, bh, whole[0], whole[1], 2))
				}
				if h != [2]int{} && hs*10 < best*9 {
					add(h)
				}
				continue
			}
			if mv == [2]int{} || mv == tile {
				continue
			}
			if t := sad(bx, by, bw, bh, tile[0], tile[1], 2); s*10 < min(z, t)*9 {
				add(mv)
			}
		}
	}
	if bspMotionSixteenths {
		// 16x16 blocks: a shift of their own where it beats every shift
		// found (and none) by a tenth.
		// Searched near the shifts found (and none), two steps each way.
		near := append([][2]int{{}}, c.planMVs...)
		if c.ch.half != nil {
			for i, m := range near {
				near[i] = [2]int{m[0] >> 2, m[1] >> 2}
			}
		}
		for q := range 16 {
			bx, by := tx+q%4*16, ty+q/4*16
			if bx >= W || by >= H {
				continue
			}
			bw, bh := min(16, W-bx), min(16, H-by)
			bestOld := -1
			for _, m := range near {
				if v := sad(bx, by, bw, bh, m[0], m[1], 2); bestOld < 0 || v < bestOld {
					bestOld = v
				}
			}
			mv, s := [2]int{}, bestOld
			for _, m := range near {
				for dy := -2; dy <= 2; dy++ {
					for dx := -2; dx <= 2; dx++ {
						d := [2]int{m[0] + dx, m[1] + dy}
						if max(abs(d[0]), abs(d[1])) > R {
							continue
						}
						if v := sad(bx, by, bw, bh, d[0], d[1], 2); v < s {
							mv, s = d, v
						}
					}
				}
			}
			if c.ch.half != nil {
				h, hs := half(mv, s, bx, by, bw, bh)
				best := bestOld
				for _, m := range c.planMVs {
					ref, whole := c.ch.shifted(m)
					best = min(best, blockSAD(src, ref, W, H, bx, by, bw, bh, whole[0], whole[1], 2))
				}
				if h != [2]int{} && hs*10 < best*9 {
					add(h)
				}
				continue
			}
			if mv != [2]int{} && s*10 < bestOld*9 {
				add(mv)
			}
		}
	}
	c.mvBits = bspCopyBits + 1 + math.Log2(float64(max(1, len(c.planMVs))))
	for len(c.copySatMV) < len(c.planMVs) {
		c.copySatMV = append(c.copySatMV, new([3][65 * 65]uint32))
	}
	for m, mv := range c.planMVs {
		c.buildCopyStatsMV(m, tx, ty, mv)
	}
}

// bspCopyOffset lets a video copy move its luma by an offset
// (experimental switch), at most bspCopyOffMax steps of copyOffStep.
var (
	bspCopyOffset = true
	bspCopyOffMax = 31.0
)

// copyOffMinAt is the least side of a video copy with a luma offset at
// quality q: below bspCopyOffMinQ bspCopyOffMin, else any. A narrow
// copy's offset left a stripe that the copies after it carried on, frame
// after frame (the call at q20: a bright stripe on the shirt, gone with 16
// as without offsets; q20 / q30 117 / 183 -> 116 / 178 B a frame at 32.12 /
// 33.80 -> 32.07 / 33.71 dB, even on the curve; q40 lost 0.25 dB for 1.5%
// fewer bytes, so not above).
func copyOffMinAt(q int) int {
	if q < bspCopyOffMinQ {
		return bspCopyOffMin
	}
	return 1
}

var (
	bspCopyOffMin  = 16
	bspCopyOffMinQ = 35
)

// SetCopyOffMin sets bspCopyOffMin (experiments).
func SetCopyOffMin(n int) { bspCopyOffMin = n }

// copyOffBits is the plan's price of a copy's luma offset of d steps.
var copyOffBits = func() (t [64]float64) {
	for d := range t {
		t[d] = 2 + 2*math.Log2(float64(d)+1)
	}
	return
}()

// copyOffStep is a copy's luma offset step: half the leaves' level step.
func copyOffStep(ch *bspChannel) int { return max(1, ch.lv.step/2) }

// buildCopySums fills copySums: the tile's luma summed (slot 0), and the
// reference's unmoved (1) and moved by each of planMVs (m+2).
func (c *bspCoder) buildCopySums(tx, ty int) {
	for len(c.copySums) < len(c.planMVs)+2 {
		c.copySums = append(c.copySums, new([65 * 65]uint32))
	}
	W, H := c.ch.w, c.ch.h
	sumTable(c.copySums[0], c.src, W, H, tx, ty, [2]int{})
	sumTable(c.copySums[1], c.ch.ref, W, H, tx, ty, [2]int{})
	for m, mv := range c.planMVs {
		ref, whole := c.ch.shifted(mv)
		sumTable(c.copySums[m+2], ref, W, H, tx, ty, whole)
	}
}

// copySum is the block's sum of luma differences from the reference,
// unmoved (m -1) or by planMVs[m].
func (c *bspCoder) copySum(m, x, y, w, h int) int64 {
	return int64(tableRect(c.copySums[0], c.tileX, c.tileY, x, y, w, h)) -
		int64(tableRect(c.copySums[m+2], c.tileX, c.tileY, x, y, w, h))
}

// bspMotionQuarters: a quarter of a tile may have its own shift
// (experimental switch).
var bspMotionQuarters = true

// bspMotionSixteenths: so may a 16x16 block (experimental switch).
var bspMotionSixteenths = true

func abs(v int) int {
	if v < 0 {
		return -v
	}
	return v
}

// buildCopyStatsMV fills copySatMV[m]: as copySat, the reference moved by mv.
func (c *bspCoder) buildCopyStatsMV(m, tx, ty int, mv [2]int) {
	for p := 0; p < 1+len(c.joint); p++ {
		src, ch := c.src, c.ch
		if p > 0 {
			src, ch = c.joint[p-1].src, c.joint[p-1].ch
		}
		ref, whole := ch.shifted(mv)
		if ch.sub != 0 {
			// The copy moves the half resolution chroma by half the
			// luma's whole pixels (in half pixels): at the luma's size
			// as those.
			ref, whole = ch.refUp, ch.subMV(mv)
		}
		copyTable(&c.copySatMV[m][p], src, ref, c.ch.w, c.ch.h, tx, ty, whole)
	}
}

// copySSEMV is copySSE with the reference moved by the tile's shift m.
func (c *bspCoder) copySSEMV(m, p, x, y, w, h int) float64 {
	return float64(tableRect(&c.copySatMV[m][p], c.tileX, c.tileY, x, y, w, h))
}

// plannedMVs sets the shifts the tile (number t) codes: those of its plan
// that a copy takes, and where each plan's shift went (encoder).
func (c *bspCoder) plannedMVs(t int) {
	mvs := c.planMVs
	if c.tilePlans != nil {
		mvs = nil
		if t < len(c.tileMVLists) {
			mvs = c.tileMVLists[t]
		}
	}
	c.tileMVs, c.mvMap = c.tileMVs[:0], c.mvMap[:0]
	if len(mvs) == 0 {
		return
	}
	var nodes tilePlan
	if c.tilePlan != nil {
		nodes = c.tilePlan
	} else {
		nodes = c.keepPlan(c.tileX, c.tileY)
	}
	used := make([]bool, len(mvs))
	for _, nd := range nodes {
		if nd.copy && nd.copyMV > 0 {
			used[nd.copyMV-1] = true
		}
	}
	for m, u := range used {
		if u {
			c.mvMap = append(c.mvMap, len(c.tileMVs))
			c.tileMVs = append(c.tileMVs, mvs[m])
		} else {
			c.mvMap = append(c.mvMap, -1)
		}
	}
}

// copySSE is plane p's squared error of copying the block from the
// reference.
func (c *bspCoder) copySSE(p, x, y, w, h int) float64 {
	return float64(tableRect(&c.copySat[p], c.tileX, c.tileY, x, y, w, h))
}

// bspChromaFlagBits is the plan's price of a chroma-here flag.
var bspChromaFlagBits = 2.0

// bspChromaInhDev bounds the smoothed chroma's deviation within a node
// that shares its chroma, in units of (luma+16)/128 (0: any).
var bspChromaInhDev = 0.0

// planChroma marks the nodes of the planned tree that code the chroma of
// their subtree and returns the subtree's chroma cost.
func (c *bspCoder) planChroma(x, y, w, h, depth int) float64 {
	if x >= c.ch.w || y >= c.ch.h {
		return 0
	}
	index := rectID(c.tileX, c.tileY, x, y, w, h)
	nd := &c.splitPlan.nodes[index]
	cw, ch := min(w, c.ch.w-x), min(h, c.ch.h-y)
	lam := c.splitT * c.splitRate
	here := lam * bspJointChromaBits
	uniform := true
	for k, j := range c.joint {
		st := c.rectStats(k+1, index, x, y, w, h, cw, ch)
		_, sse := st.level(&j.ch.lv, cw*ch)
		here += sse * c.splitT / j.splitT
		// Only chroma that is uniform over the node may be shared.
		n := float64(cw * ch)
		mean := float64(st.ssum()) / n
		dev := max(mean-float64(st.lo), float64(st.hi)-mean)
		if bspChromaInhDev > 0 && dev > bspChromaInhDev*float64(int(nd.level)+16)/128 {
			uniform = false
		}
	}
	if !nd.split {
		return here
	}
	var kids float64
	if !nd.dir {
		kids = c.planChroma(x, y, w/2, h, depth+1) + c.planChroma(x+w/2, y, w/2, h, depth+1)
	} else {
		kids = c.planChroma(x, y, w, h/2, depth+1) + c.planChroma(x, y+h/2, w, h/2, depth+1)
	}
	flag := lam * bspChromaFlagBits
	if uniform && here <= kids {
		nd.chere = true
		return here + flag
	}
	nd.chere = false
	return kids + flag
}

// bspLeafBits is the plan's estimate of a leaf's luma bits.
var bspLeafBits = 4.0

// The textured leaves' search is tried only where the plain leaf's error
// per pixel is from bspBTCTryLo to under bspBTCTryHi times lambda: over
// Kodak, GB82, GB82-SC and 200 of the user's pictures (8-24 million nodes a
// quality) the textured ones sit at 1/2 to 16; under 1/4 the plain leaf is
// good enough, from 128 on splitting wins, while the search spent a third
// of its time there at q75. 0.1% of the textured leaves lost, Kodak BD-rate
// +0.04%, GB82 0.00%; encoding -3% at q56, -7% at q75, the same below.
// Cheap features of two levels, the mask's length or halving cost as much
// as the search they would save (docs/BSP1_EXPERIMENTS.md).
const (
	bspBTCTryLo = 0.25
	bspBTCTryHi = 128
)

// Aligned rectangles of a tile, densely: bspAlignedBase[a][b] is the
// first of the 64>>a by 64>>b ones, row-major.
const bspAlignedCount = 127 * 127

var bspAlignedBase = func() (t [7][7]int) {
	n := 0
	for a := 0; a < 7; a++ {
		for b := 0; b < 7; b++ {
			t[a][b] = n
			n += 1 << (a + b)
		}
	}
	return t
}()

func alignedID(tx, ty, x, y, w, h int) int {
	a, b := 6-bits.Len(uint(w))+1, 6-bits.Len(uint(h))+1
	return bspAlignedBase[a][b] + ((y-ty)/h)<<a + (x-tx)/w
}

// bspRectTable holds a tile's statistics for the luma plane and the joint
// chroma planes: integral images of the packed sums (any rectangle in four
// reads; pixels outside the image count as zero) and the bounds of the
// smoothed pixels of every aligned rectangle of bspTableMinArea pixels and
// more, built bottom-up (a rectangle merges its two halves; shifted ones
// merge their aligned parts on demand).
type bspRectTable struct {
	tx, ty int
	sat    [3][65 * 65][2]uint64
	lo, hi [3][bspAlignedCount]byte
	cell2  [32 * 32]uint16 // luma sums of the 2x2 cells (textured leaves)
}

// Every searched rectangle is the union of one, two or four aligned
// rectangles. Its geometry depends only on the tile layout, not its pixels.
// Resolve the dense indices once instead of recursively dividing coordinates
// for every colour plane and every visited plan node.
type bspRectParts struct {
	ids [4]uint16
	n   uint8
}

var bspStatsParts = func() (out [bspRectCount]bspRectParts) {
	for a := 0; a < 7; a++ {
		for b := 0; b < 7; b++ {
			w, h := 64>>a, 64>>b
			for iy := 0; iy < bspRectPos[b]; iy++ {
				for ix := 0; ix < bspRectPos[a]; ix++ {
					x, y := ix*max(1, w/2), iy*max(1, h/2)
					pw, ph := w, h
					if x%w != 0 {
						pw /= 2
					}
					if y%h != 0 {
						ph /= 2
					}
					p := &out[rectID(0, 0, x, y, w, h)]
					for yy := y; yy < y+h; yy += ph {
						for xx := x; xx < x+w; xx += pw {
							p.ids[p.n] = uint16(alignedID(0, 0, xx, yy, pw, ph))
							p.n++
						}
					}
				}
			}
		}
	}
	return out
}()

// bspTableMinArea is the smallest rectangle area whose smoothed bounds the
// table keeps. Smaller rectangles are summed from their few pixels on
// demand; the smallest kept shapes are bounded from the pixels directly.
const bspTableMinArea = 4

// planeSrc returns plane p's source and smoothed pixels.
func (c *bspCoder) planeSrc(p int) ([]byte, []byte) {
	if p == 0 {
		return c.src, c.smooth
	}
	return c.joint[p-1].src, c.joint[p-1].smooth
}

// buildRectStats fills c.rects for the tile at (tx, ty).
func (c *bspCoder) buildRectStats(tx, ty int) {
	if c.rects == nil {
		c.rects = getBSPRects()
	}
	tab := c.rects
	tab.tx, tab.ty = tx, ty
	planes := 1 + len(c.joint)
	W, H := c.ch.w, c.ch.h
	cw, ch := min(64, W-tx), min(64, H-ty)
	for p := 0; p < planes; p++ {
		src, sm := c.planeSrc(p)
		o := ty*W + tx
		satRows(src[o:], sm[o:], W, &tab.sat[p], cw, ch)
		c.buildBounds(p, tx, ty, cw, ch)
	}
	if c.btcOn {
		cell2Sums(c.src[ty*W+tx:], W, &tab.cell2, cw, ch)
	}
}

// satRowsGo fills the summed-area table sat of a tile from its row y0 on:
// entry (y+1, x+1) sums Σv | Σsm<<32 and Σv² over the tile's pixels left of
// and above (x, y) inclusive, of which cw x ch lie inside the image (src and
// sm start at the tile's corner, stride W). Row 0 and column 0 stay zero.
func satRowsGo(src, sm []byte, W int, sat *[65 * 65][2]uint64, cw, ch, y0 int) {
	for y := y0; y < 64; y++ {
		up := sat[y*65 : y*65+65]
		row := sat[(y+1)*65 : (y+1)*65+65]
		var r1, r2 uint64
		x := 0
		if y < ch {
			o := y * W
			sv, mv := src[o:o+cw], sm[o:o+cw]
			for ; x < cw; x++ {
				v := uint32(sv[x])
				r1 += uint64(v) | uint64(mv[x])<<32
				r2 += uint64(v * v)
				row[x+1] = [2]uint64{up[x+1][0] + r1, up[x+1][1] + r2}
			}
		}
		for ; x < 64; x++ {
			row[x+1] = [2]uint64{up[x+1][0] + r1, up[x+1][1] + r2}
		}
	}
}

// cell2SumsGo fills dst with the sums of the 2x2 cells of a tile (src
// starts at its corner, stride W), of which cw x ch pixels are inside.
func cell2SumsGo(src []byte, W int, dst *[32 * 32]uint16, cw, ch int) {
	for j := 0; j < 32; j++ {
		for i := 0; i < 32; i++ {
			sum := 0
			for _, q := range [4][2]int{{0, 0}, {1, 0}, {0, 1}, {1, 1}} {
				if px, py := 2*i+q[0], 2*j+q[1]; px < cw && py < ch {
					sum += int(src[py*W+px])
				}
			}
			dst[j*32+i] = uint16(sum)
		}
	}
}

// buildBounds fills plane p's smoothed bounds of the aligned rectangles of
// the tile at (tx, ty), of which cw x ch is inside the image.
func (c *bspCoder) buildBounds(p, tx, ty, cw, ch int) {
	W := c.ch.w
	_, sm := c.planeSrc(p)
	lo, hi := &c.rects.lo[p], &c.rects.hi[p]
	b41, b14, b22 := bspAlignedBase[4][6], bspAlignedBase[6][4], bspAlignedBase[5][5]
	if cw == 64 && ch == 64 {
		o := ty*W + tx
		_ = sm[o+63*W+63]
		boundsBase64(sm[o:], W, lo[b41:b41+1024], hi[b41:b41+1024], lo[b14:b14+1024], hi[b14:b14+1024], lo[b22:b22+1024], hi[b22:b22+1024])
	} else {
		for _, sh := range [3][2]int{{4, 6}, {6, 4}, {5, 5}} {
			a, b := sh[0], sh[1]
			w, h := 64>>a, 64>>b
			base := bspAlignedBase[a][b]
			for py := 0; py < 1<<b; py++ {
				for px := 0; px < 1<<a; px++ {
					l, u := byte(255), byte(0)
					for y := py * h; y < min((py+1)*h, ch); y++ {
						for x := px * w; x < min((px+1)*w, cw); x++ {
							v := sm[(ty+y)*W+tx+x]
							l, u = min(l, v), max(u, v)
						}
					}
					lo[base+py<<a+px], hi[base+py<<a+px] = l, u
				}
			}
		}
	}
	// Larger rectangles merge their halves: the left and right ones when
	// wider than 1, else the top and bottom ones.
	for a := 6; a >= 0; a-- {
		for b := 6; b >= 0; b-- {
			w, h := 64>>a, 64>>b
			if w*h < 2*bspTableMinArea {
				continue
			}
			base := bspAlignedBase[a][b]
			n := 1 << a
			if w > 1 {
				src := bspAlignedBase[a+1][b]
				m := n << b
				boundsPairs(lo[base:base+m], hi[base:base+m], lo[src:src+2*m], hi[src:src+2*m])
			} else {
				src := bspAlignedBase[a][b+1]
				for py := 0; py < 1<<b; py++ {
					t := src + (2*py)<<a
					d := base + py<<a
					boundsRows(lo[d:d+n], hi[d:d+n], lo[t:t+n], hi[t:t+n], lo[t+n:t+2*n], hi[t+n:t+2*n])
				}
			}
		}
	}
}

// boundsBase64Go fills the bounds of a whole tile's smallest rectangles from
// its 64 rows of smoothed pixels (stride W): 4x1 rows (l41, h41), 1x4
// columns (l14, h14) and 2x2 squares (l22, h22), each row-major.
func boundsBase64Go(sm []byte, W int, l41, h41, l14, h14, l22, h22 []byte) {
	for qy := 0; qy < 16; qy++ {
		var r [4][]byte
		for k := range r {
			o := (4*qy + k) * W
			r[k] = sm[o : o+64 : o+64]
		}
		// 4x1 rows.
		for k := 0; k < 4; k++ {
			rk := r[k]
			row := (4*qy + k) << 4
			for px := 0; px < 16; px++ {
				i := 4 * px
				a, b, c2, d := rk[i], rk[i+1], rk[i+2], rk[i+3]
				l41[row+px] = min(a, b, c2, d)
				h41[row+px] = max(a, b, c2, d)
			}
		}
		// 1x4 columns.
		r0, r1, r2, r3 := r[0], r[1], r[2], r[3]
		for x := 0; x < 64; x++ {
			a, b, c2, d := r0[x], r1[x], r2[x], r3[x]
			l14[qy<<6+x] = min(a, b, c2, d)
			h14[qy<<6+x] = max(a, b, c2, d)
		}
		// 2x2 squares, two rows of them.
		for h := 0; h < 2; h++ {
			ra, rb := r[2*h], r[2*h+1]
			row := (2*qy + h) << 5
			for qx := 0; qx < 32; qx++ {
				i := 2 * qx
				a, b, c2, d := ra[i], ra[i+1], rb[i], rb[i+1]
				l22[row+qx] = min(a, b, c2, d)
				h22[row+qx] = max(a, b, c2, d)
			}
		}
	}
}

// boundsPairsGo merges neighbouring pairs: lo[i] = min(sl[2i], sl[2i+1]) and
// hi[i] = max(sh[2i], sh[2i+1]), from i0 on.
func boundsPairsGo(lo, hi, sl, sh []byte, i0 int) {
	for i := i0; i < len(lo); i++ {
		lo[i] = min(sl[2*i], sl[2*i+1])
		hi[i] = max(sh[2*i], sh[2*i+1])
	}
}

// boundsRowsGo merges two rows: lo = min(al, bl), hi = max(ah, bh), from
// i0 on.
func boundsRowsGo(lo, hi, al, ah, bl, bh []byte, i0 int) {
	for i := i0; i < len(lo); i++ {
		lo[i] = min(al[i], bl[i])
		hi[i] = max(ah[i], bh[i])
	}
}

// planeStats sums plane p over the block (x, y, w, h), inside the image.
func (c *bspCoder) planeStats(p, x, y, w, h int) splitStats {
	src, smooth := c.planeSrc(p)
	st := splitStats{lo: 255}
	if w <= 0 || h <= 0 {
		return st
	}
	W := c.ch.w
	for yy := y; yy < y+h; yy++ {
		o := yy*W + x
		row, sm, luma := src[o:o+w], smooth[o:o+w], c.src[o:o+w]
		for i, v := range row {
			st.add(v, sm[i], luma[i])
		}
	}
	return st
}

// preparePlanStats builds the statistics tables of the tile at (tx, ty)
// for planning; a tile of block cells only needs none.
func (c *bspCoder) preparePlanStats(tx, ty int) {
	c.buildCopyStats(tx, ty)
	if c.tileStatic {
		return // copied whole (planSplit): nothing to weigh
	}
	if !bspUseRectTable || c.noisyCells == ^uint64(0) && tx+bspTile <= c.ch.w && ty+bspTile <= c.ch.h {
		return
	}
	c.buildRectStats(tx, ty)
}

// rectStats returns plane p's statistics of the block (x, y, cw, ch) with
// table id index.
func (c *bspCoder) rectStats(p, index, x, y, w, h, cw, ch int) splitStats {
	if tab := c.rects; tab != nil {
		parts := &bspStatsParts[index]
		if w*h < bspTableMinArea*int(parts.n) {
			return c.planeStats(p, x, y, cw, ch)
		}
		rx, ry := x-tab.tx, y-tab.ty
		sat := &tab.sat[p]
		i0, i1 := ry*65+rx, (ry+h)*65+rx
		a, b, e, f := &sat[i0], &sat[i0+w], &sat[i1], &sat[i1+w]
		st := splitStats{s1: f[0] - b[0] - e[0] + a[0], s2: f[1] - b[1] - e[1] + a[1]}
		lo, hi := &tab.lo[p], &tab.hi[p]
		st.lo, st.hi = lo[parts.ids[0]], hi[parts.ids[0]]
		for k := 1; k < int(parts.n); k++ {
			st.lo, st.hi = min(st.lo, lo[parts.ids[k]]), max(st.hi, hi[parts.ids[k]])
		}
		return st
	}
	if p == 0 {
		return blockSplitStats(c.src, c.smooth, c.ch.w, x, y, cw, ch)
	}
	j := c.joint[p-1]
	return blockSplitStats(j.src, j.smooth, c.ch.w, x, y, cw, ch)
}

// bspUseRectTable plans from the per-tile rectangle table.
var bspUseRectTable = true

// bspJointPlan chooses the tree and the chroma sharing together.
var bspJointPlan = true

// releasePlan returns the coder's plan and rectangle table to their pools.
func (c *bspCoder) releasePlan() {
	bspFreeMu.Lock()
	defer bspFreeMu.Unlock()
	if c.splitPlan != nil && len(bspFreePlans) < 16 {
		p := c.splitPlan
		p.copySat, p.copySatMV, p.copySums = c.copySat, c.copySatMV, c.copySums
		bspFreePlans = append(bspFreePlans, p)
	}
	if c.rects != nil && len(bspFreeRects) < 16 {
		bspFreeRects = append(bspFreeRects, c.rects)
	}
	c.splitPlan, c.rects = nil, nil

}

// bspPlanPrune skips children that cannot beat the best option so far.
var bspPlanPrune = true

// bspTernary allows 1:2:1 splits of sides of at least bspTernMin.
var bspTernary = true
var bspTernMin = 8

// bspTernThin also allows ternary splits of sides of 4 on blocks at least
// this many times longer than the cut side: thin stripes such as chart
// lines (0: off).
var bspTernThin = 4

// ternaryAllowed reports whether the block may be split 1:2:1 across the
// side the direction cuts.
func ternaryAllowed(w, h int, dir bool) bool {
	dim, other := w, h
	if dir {
		dim, other = h, w
	}
	if !bspTernary {
		return false
	}
	return dim >= bspTernMin || bspTernThin > 0 && dim >= 4 && other >= bspTernThin*dim
}

// ternaryParts returns the three parts (x, y, w, h) of a 1:2:1 split.
func ternaryParts(x, y, w, h int, dir bool) [3][4]int {
	if !dir {
		q := w / 4
		return [3][4]int{{x, y, q, h}, {x + q, y, 2 * q, h}, {x + 3*q, y, q, h}}
	}
	q := h / 4
	return [3][4]int{{x, y, w, q}, {x, y + q, w, 2 * q}, {x, y + 3*q, w, q}}
}

// bspParallelPlan plans the tiles of a layer concurrently before coding;
// coding stays sequential and uses the kept decisions.
var bspParallelPlan = true

// tilePlan stores only reachable decisions, in the same preorder in which
// splitNode emits them. No rectangle-key lookup is needed while coding.
type tilePlan []bspKeptNode

// bspKeptNode is what coding reads of a planned node: its decisions
// without the costs that made them (14 bytes against the plan node's 40,
// most of a large picture's memory at high qualities).
type bspKeptNode struct {
	split bool
	chere bool // the chroma of the subtree is coded at this node
	dir   bool // split into top and bottom halves (else left and right)
	tern  bool // a 1:2:1 split instead of halves
	// The tree when the chroma is inherited from above.
	splitL, dirL, ternL bool
	level               byte
	clevel              [2]byte // joint chroma levels
	btc                 bool    // the leaf is two-tone
	copy                bool    // video: the block copies the reference frame
	copyMV              int8    // ... moved by the tile's shift copyMV-1 (0: not moved)
	copyOff             int8    // ... its luma offset, in copyOffStep
}

func (c *bspCoder) hasPlan() bool { return c.splitPlan != nil || c.tilePlan != nil }

// planNode returns the decisions of the plan's node index of the current
// tile.
func (c *bspCoder) planNode(index int) *bspKeptNode {
	if c.tilePlan != nil {
		return &c.tilePlan[index]
	}
	return &c.splitPlan.nodes[index].bspKeptNode
}

// keepPlan collects the nodes of the planned tile at (tx, ty) that coding
// visits: the full tree, and below a node that shares its chroma the
// luma-only tree.
func (c *bspCoder) keepPlan(tx, ty int) tilePlan {
	out := c.splitPlan.keep[:0]
	defer func() { c.splitPlan.keep = out }()
	var walk func(x, y, w, h, depth int, inherited bool)
	walk = func(x, y, w, h, depth int, inherited bool) {
		if x >= c.ch.w || y >= c.ch.h {
			return
		}
		id := rectID(tx, ty, x, y, w, h)
		nd := &c.splitPlan.nodes[id]
		out = append(out, nd.bspKeptNode)
		if nd.copy && !inherited {
			return // copied: nothing below
		}
		cw, ch := min(w, c.ch.w-x), min(h, c.ch.h-y)
		split, dir, tern := nd.split, nd.dir, nd.tern
		if bspJointPlan && inherited {
			split, dir, tern = nd.splitL, nd.dirL, nd.ternL
		}
		if cw*ch <= 1 || !split {
			return
		}
		kids := inherited || bspChromaInherit && len(c.joint) > 0 && nd.chere
		if tern && c.ternOK(w, h, dir) {
			for i, r := range ternaryParts(x, y, w, h, dir) {
				dd := depth + 2
				if i == 1 {
					dd = depth + 1
				}
				walk(r[0], r[1], r[2], r[3], dd, kids)
			}
			return
		}
		if !dir {
			walk(x, y, w/2, h, depth+1, kids)
			walk(x+w/2, y, w/2, h, depth+1, kids)
		} else {
			walk(x, y, w, h/2, depth+1, kids)
			walk(x, y+h/2, w, h/2, depth+1, kids)
		}
	}
	walk(tx, ty, bspTile, bspTile, 0, false)
	if a := c.planArena; a != nil {
		// Into the layer's arena (planArena), not a slice of its own.
		k := len(a.nodes)
		a.nodes = append(a.nodes, out...)
		return a.nodes[k:len(a.nodes):len(a.nodes)]
	}
	return append(tilePlan(nil), out...)
}

// planArena holds the kept plans of a layer's tiles (keepPlan), kept from
// one encoding to the next: a slice a tile, every frame, was most of
// keepPlan's time (video).
type planArena struct {
	nodes tilePlan
}

var (
	planArenaMu   sync.Mutex
	planArenaFree []*planArena
)

// planArenaKeepMax is the most nodes an arena given back is kept with (16
// MB of nodes: video frames' arenas stay, a large picture's are freed).
const planArenaKeepMax = 16 << 20 / 14

func getPlanArena() *planArena {
	planArenaMu.Lock()
	defer planArenaMu.Unlock()
	if n := len(planArenaFree); n > 0 {
		a := planArenaFree[n-1]
		planArenaFree = planArenaFree[:n-1]
		return a
	}
	return &planArena{}
}

// putPlanArenas gives arenas back, their plans no longer used.
func putPlanArenas(as []*planArena) {
	planArenaMu.Lock()
	defer planArenaMu.Unlock()
	for _, a := range as {
		if cap(a.nodes) > planArenaKeepMax {
			continue // a large picture's: not held for the next
		}
		a.nodes = a.nodes[:0]
		planArenaFree = append(planArenaFree, a)
	}
}
