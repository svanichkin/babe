package babe

import (
	"fmt"
	"math"
	"math/bits"
	"runtime"
	"slices"
	"sync"
)

// Error-split luma (BSP1 flag bit 3, experimental). Each 64x64 tile is a
// binary tree: a block is filled with one value unless filling it would
// leave too large an error, in which case it is halved across its longer
// side (64x64 -> 64x32 -> 32x32 -> ... -> 1x1) and each half is treated
// the same way. Blocks are clipped to the image. Per block the stream holds
// a split bit (unless it is a single pixel) and, for a leaf, its value as a
// correction to a prediction from the decoded pixels above and to the left.
// Leaf values use the finer gradient level step.

// A block is split when filling it would leave a mean squared error above
// A * 2^(-q/B), or a pixel of the 3x3-smoothed source further than
// DA * 2^(-q/DB) from the smoothed mean: the second test keeps small
// details in large blocks, and the smoothing keeps single noisy pixels from
// splitting them.
//
// Both limits scale with the block: by side/8 raised to bspSplitSizePow.
// It is negative, so large blocks are checked strictly and keep their
// details, while small blocks may deviate more instead of splitting further.
//
// Tuned at quality 0 for the most detail per byte (SSIM): the per-pixel test
// decides, the squared-error limit only catches broad changes.
var bspSplitA, bspSplitB = 6400.0, 12.0
var bspSplitDA, bspSplitDB = 26.0, 20.0
var bspSplitSizePow = -0.5

// bspSplitSmallCap caps that factor so that blocks under 8x8 (4x4 down to
// 2x1) are not let off much more lightly than 8x8 and keep small details;
// 0 disables the cap.
var bspSplitSmallCap = 0.0

// bspSplitStepScale scales the level step into the step of filled block
// values (stored as the header's gradient step). The vertex rendering blends
// neighbouring values, so a coarse step costs little detail.
var bspSplitStepScale = 1.0

func bspSplitStep(step int) int {
	return max(1, min(128, int(float64(step)*bspSplitStepScale+0.5)))
}

// bspChromaStepDiv divides the level step of split chroma: with the cap
// below, chroma needs fine levels to stay close to its prediction.
var bspChromaStepDiv = 2

// bspSplitStepFor is the level step of split channel k.
func bspSplitStepFor(step, k int) int {
	s := bspSplitStep(step)
	if k > 0 {
		s = max(1, s/bspChromaStepDiv)
	}
	return s
}

// bspSplitChroma scales both limits for Cb and Cr.
var bspSplitChroma = 4.0

func bspSplitThreshold(q int) float64 { return bspSplitThresholdF(float64(q)) }

func bspSplitMaxDiff(q int) float64 { return bspSplitMaxDiffF(float64(q)) }

func bspSplitThresholdF(q float64) float64 {
	return bspSplitA * math.Pow(2, -q/bspSplitB)
}

func bspSplitMaxDiffF(q float64) float64 {
	return bspSplitDA * math.Pow(2, -q/bspSplitDB)
}

// bspQuality maps the quality scale to the split tuning: q 10-100 cover
// the earlier 0-100 (slightly compressed), and q 0-10 extend it below: the
// thresholds keep growing (to -32, about 3x the earlier q0 limits, some
// 170 bytes for a 320x320 portrait) with the coarsest level steps.
func bspQuality(q int) float64 {
	if q < 10 {
		return float64(q-10) * bspLowStretch / 10
	}
	return float64(q-10) * 100 / 90
}

// bspLowStretch is how far below the earlier q0 the scale reaches.
var bspLowStretch = 32.0

const bspSplitDepths = 13 // 64x64 to 1x1 in halvings

// Experiments on the coding of error-split trees.
var (
	bspExcl = true // a leaf never repeats its leaf sibling (with a plan)
	// bspExclLuma makes joint leaf siblings differ in luma: the plan drops
	// children with equal luma, and luma excludes the sibling's.
	bspExclLuma = true
	// bspLumaRDQ is the estimated bits of a nonzero luma correction: a leaf
	// keeps the predicted luma unless the error saved pays for them.
	bspLumaRDQ = 4.0
)

// splitSib describes a coded node to its second sibling: state 0 for none
// (or not a sibling), 1 for a leaf with level indices v, 2 for a split.
type splitSib struct {
	state int
	v     [3]int
}

// splitNode codes (or decodes) the block (x, y, w, h) at depth. sib is the
// first sibling when this is the second child.
func (c *bspCoder) splitNode(x, y, w, h, depth, index int, sib splitSib) (splitSib, error) {
	statsCat = statSplit
	ch := c.ch
	if x >= ch.w || y >= ch.h {
		return splitSib{}, nil
	}
	if c.tilePlan != nil {
		index = c.tilePlanPos
		c.tilePlanPos++
	}
	// Video: the block may copy the reference frame, its chroma too (not
	// under chroma shared from above, nor in a tile with hybrid cells).
	if ch.ref != nil && !c.inherit && c.noisyCells == 0 && c.copyOK() {
		statsCat = statCopy
		ctx := min(depth, bspSplitDepths-1) * 3
		if c.avail(x-1, y) && ch.copied[y*ch.w+x-1] != 0 {
			ctx++
		}
		if c.avail(x, y-1) && ch.copied[(y-1)*ch.w+x] != 0 {
			ctx++
		}
		var v uint32
		if c.sc.e != nil && c.hasPlan() && c.planNode(index).copy {
			v = 1
		}
		if c.sc.bit(&c.m.bcopy[ctx], v) != 0 {
			// The tile's shifts, at its first copy; then whether this
			// copy takes one, and which.
			statsCat = statCopyMV
			if !c.mvCoded {
				c.mvCoded = true
				n := int(c.sc.uint(&c.m.bmvN, uint32(len(c.tileMVs))))
				if c.sc.d != nil {
					if n > 4*bspTile {
						return splitSib{}, errCtxStream
					}
					c.tileMVs = c.tileMVs[:0]
					for range n {
						c.tileMVs = append(c.tileMVs, [2]int{})
					}
				}
				for m := range c.tileMVs {
					for k := range 2 {
						c.tileMVs[m][k] = c.sc.signed(&c.m.bmvZero[k], &c.m.bmvSign[k], &c.m.bmvMag[k], c.tileMVs[m][k])
					}
				}
			}
			var mv [2]int
			statsCat = statCopyUse
			if len(c.tileMVs) > 0 {
				use, which := uint32(0), 0
				if c.sc.e != nil && c.hasPlan() {
					if m := c.planNode(index).copyMV; m > 0 {
						use, which = 1, c.mvMap[m-1]
					}
				}
				if c.sc.bit(&c.m.bmvUse[min(depth, bspSplitDepths-1)], use) != 0 {
					if len(c.tileMVs) > 1 {
						which = int(c.sc.uint(&c.m.bmvIdx, uint32(which)))
					}
					if which >= len(c.tileMVs) {
						return splitSib{}, errCtxStream
					}
					mv = c.tileMVs[which]
				}
			}
			// The luma's offset.
			statsCat = statCopyOff
			off := 0
			if c.sc.e != nil && c.hasPlan() {
				off = int(c.planNode(index).copyOff)
			}
			var has uint32
			if off != 0 {
				has = 1
			}
			if c.sc.bit(&c.m.boff[min(depth, bspSplitDepths-1)], has) != 0 {
				var neg uint32
				if off < 0 {
					neg = 1
				}
				neg = c.sc.bit(&c.m.boffSign[0], neg)
				mag := int(c.sc.uint(&c.m.boffMag, uint32(max(abs(off), 1)-1))) + 1
				if mag > 255 {
					return splitSib{}, errCtxStream
				}
				off = mag
				if neg != 0 {
					off = -mag
				}
			} else {
				off = 0
			}
			if CopyLog != nil {
				c.copyLog(x, y, w, h, mv, off)
			}
			c.copyBlock(x, y, min(w, ch.w-x), min(h, ch.h-y), depth, mv, off*copyOffStep(ch))
			if VideoLog != nil && c.sc.e != nil && c.hasPlan() {
				c.videoLog(x, y, w, h, index, true)
			}
			return splitSib{}, nil
		}
		statsCat = statSplit
	}
	forced := false
	if c.noisyCells != 0 {
		switch c.cellRel(x, y, w, h) {
		case cellExact:
			return splitSib{}, c.blockCell(x, y, depth)
		case cellPartial:
			return splitSib{}, errCtxStream
		case cellCovers:
			forced = true // it must split: no flag
		}
	}
	cw, chh := min(w, ch.w-x), min(h, ch.h-y)
	if cw*chh > 1 && c.dirs(w, h) != nil {
		ctx := 0
		if c.avail(x-1, y) && int(ch.size[y*ch.w+x-1]) > depth+1 {
			ctx++
		}
		if c.avail(x, y-1) && int(ch.size[(y-1)*ch.w+x]) > depth+1 {
			ctx++
		}
		var v uint32
		if c.sc.e != nil {
			if c.hasPlan() {
				nd := c.planNode(index)
				if bspJointPlan && c.inherit && nd.splitL || !(bspJointPlan && c.inherit) && nd.split {
					v = 1
				}
			} else {
				f := bspSplitFactor(cw * chh)
				if mse, dev := c.splitError(x, y, cw, chh); mse > c.splitT*f || dev > c.splitD*f {
					v = 1
				}
				for _, j := range c.joint {
					if bspJointChromaTest && blockSplitStats(j.src, j.smooth, ch.w, x, y, cw, chh).exceeds(cw*chh, j.splitT*f, j.splitD*f) {
						v = 1
					}
				}
			}
		}
		ctx = (min(depth, bspSplitDepths-1)*3+ctx)*4 + c.edgeActivity(x, y, cw, chh)
		if forced || c.sc.bit(&c.m.bsplit[ctx], v) != 0 {
			var a splitSib
			var err error
			dirs := c.feasibleDirs(x, y, w, h)
			dir := dirs[0]
			if len(dirs) == 2 {
				var dv uint32
				if c.sc.e != nil && c.hasPlan() {
					nd := c.planNode(index)
					if bspJointPlan && c.inherit && nd.dirL || !(bspJointPlan && c.inherit) && nd.dir {
						dv = 1
					}
				}
				dctx := min(depth, bspSplitDepths-1)
				if bspDirCtx {
					dctx = dctx*3 + blockShape(w, h)
				}
				dir = c.sc.bit(&c.m.bdir[dctx], dv) != 0
			}
			inherited := c.inherit // the plan's tree for this node
			if bspChromaInherit && len(c.joint) > 0 && !c.inherit {
				// Chroma may be coded once here for the whole subtree.
				var hv uint32
				if c.sc.e != nil && c.hasPlan() && c.planNode(index).chere {
					hv = 1
				}
				if c.sc.bit(&c.m.bchere[min(depth, bspSplitDepths-1)], hv) != 0 {
					if err := c.nodeChroma(x, y, cw, chh, depth, index); err != nil {
						return splitSib{}, err
					}
					c.inherit = true
					defer func() { c.inherit = false }()
				}
			}
			if c.ternOK(w, h, dir) {
				var tv uint32
				if c.sc.e != nil && c.hasPlan() {
					nd := c.planNode(index)
					if bspJointPlan && inherited && nd.ternL || !(bspJointPlan && inherited) && nd.tern {
						tv = 1
					}
				}
				if c.sc.bit(&c.m.btern[min(depth, bspSplitDepths-1)], tv) != 0 {
					var prev splitSib
					for i, r := range ternaryParts(x, y, w, h, dir) {
						dd := depth + 2
						if i == 1 {
							dd = depth + 1
						}
						if prev, err = c.splitNode(r[0], r[1], r[2], r[3], dd, rectID(c.tileX, c.tileY, r[0], r[1], r[2], r[3]), prev); err != nil {
							return prev, err
						}
					}
					return splitSib{state: 2}, nil
				}
			}
			x2, y2, w2, h2 := x+w/2, y, w/2, h
			if dir {
				x2, y2, w2, h2 = x, y+h/2, w, h/2
			}
			if a, err = c.splitNode(x, y, w2, h2, depth+1, rectID(c.tileX, c.tileY, x, y, w2, h2), splitSib{}); err != nil {
				return a, err
			}
			_, err = c.splitNode(x2, y2, w2, h2, depth+1, rectID(c.tileX, c.tileY, x2, y2, w2, h2), a)
			return splitSib{state: 2}, err
		}
	}
	if VideoLog != nil && ch.ref != nil && c.sc.e != nil && c.hasPlan() {
		c.videoLog(x, y, w, h, index, false)
	}
	return c.splitLeaf(x, y, cw, chh, depth, index, sib)
}

// halfCopyRow fills rec with the reference row at (sx, sy) moved by a
// further half pixel where frac is 1 (the rounded mean of the two or four
// pixels); inside: the row's pixels and the next column are within.
func halfCopyRow(rec, ref []byte, w, h, sx, sy int, frac [2]int, inside bool) {
	sy1 := sy + frac[1]
	if inside && sy >= 0 && sy1 < h {
		a := ref[sy*w+sx : sy*w+sx+len(rec)+frac[0]]
		b := ref[sy1*w+sx : sy1*w+sx+len(rec)+frac[0]]
		switch {
		case frac[1] == 0:
			avgRow(rec, a[:len(rec)], a[1:])
		case frac[0] == 0:
			avgRow(rec, a, b)
		default:
			for i := range rec {
				rec[i] = byte((int(a[i]) + int(a[i+1]) + int(b[i]) + int(b[i+1]) + 2) >> 2)
			}
		}
		return
	}
	for i := range rec {
		x := sx + i
		v := int(refAt(ref, w, h, x, sy)) + int(refAt(ref, w, h, x+frac[0], sy)) + int(refAt(ref, w, h, x, sy1)) + int(refAt(ref, w, h, x+frac[0], sy1))
		rec[i] = byte((v + 2) >> 2)
	}
}

// copyOK reports whether every channel of the tree has a reference.
func (c *bspCoder) copyOK() bool {
	for _, j := range c.joint {
		if j.ch.ref == nil {
			return false
		}
	}
	return true
}

// copyBlock fills the block of every channel of the tree from its
// reference, marked copied (the drawing leaves it as it is: it is no leaf).
func (c *bspCoder) copyBlock(x, y, w, h, depth int, mv [2]int, off int) {
	s := uint8(depth + 1)
	// A row of the copy's id, size and copied flag, copied into each row.
	var ids [bspTile]uint32
	var sizes, ones [bspTile]uint8
	tw := min(w, bspTile)
	for i := range tw {
		sizes[i], ones[i] = s, 1
	}
	copyIn := func(ch *bspChannel, off int) {
		x, y, w, h := x, y, w, h
		if ch.sub != 0 {
			if x, y, w, h = ch.own(x, y, w, h); w <= 0 || h <= 0 {
				return
			}
		}
		id := uint32(1 + y*ch.w + x)
		for i := range tw {
			ids[i] = id
		}
		// Decoding, only the block's own pixels are made.
		mv, ref := mv, ch.ref
		made := false
		if c.sc.d != nil && ch.half != nil && !ch.half.chroma && (mv[0]|mv[1])&3 != 0 {
			if c.quarter == nil {
				c.quarter = new(quarterBuf)
			}
			made = c.quarter.block(ch.ref, ch.w, ch.h, x, y, w, h, mv)
		}
		var frac [2]int // half resolution: a half pixel's shift each way
		switch {
		case made:
			mv = [2]int{mv[0] >> 2, mv[1] >> 2}
		case ch.sub != 0:
			m := ch.subMV(mv)
			mv, frac = [2]int{m[0] >> 1, m[1] >> 1}, [2]int{m[0] & 1, m[1] & 1}
		default:
			ref, mv = ch.shifted(mv)
		}
		ch.sourceMV[id-1] = [3]int16{int16(mv[0]), int16(mv[1]), int16(off)}
		sx := x + mv[0]
		// The shifted block inside the reference: its rows copied as they
		// are (else each pixel clamped to the edge, refAt).
		inside := sx >= 0 && sx+w <= ch.w
		for py := y; py < y+h; py++ {
			o := py*ch.w + x
			rec := ch.rec[o : o+w]
			if made {
				copy(rec, c.quarter.out[(py-y)*64:])
			} else if frac != [2]int{} {
				halfCopyRow(rec, ref, ch.w, ch.h, x+mv[0], py+mv[1], frac, inside && sx+w+frac[0] <= ch.w)
			} else if sy := py + mv[1]; inside && sy >= 0 && sy < ch.h {
				copy(rec, ref[sy*ch.w+sx:sy*ch.w+sx+w])
			} else {
				for i := range rec {
					rec[i] = refAt(ref, ch.w, ch.h, x+i+mv[0], py+mv[1])
				}
			}
			if off != 0 {
				for i, v := range rec {
					rec[i] = byte(max(0, min(255, int(v)+off)))
				}
			}
			copy(ch.copyVal[o:o+w], rec)
			if w <= bspTile {
				copy(ch.copyID[o:o+w], ids[:w])
				copy(ch.size[o:o+w], sizes[:w])
				copy(ch.copied[o:o+w], ones[:w])
			} else {
				cid, size, copied := ch.copyID[o:o+w], ch.size[o:o+w], ch.copied[o:o+w]
				for i := range cid {
					cid[i], size[i], copied[i] = id, s, 1
				}
			}
		}
	}
	copyIn(c.ch, off)
	for _, j := range c.joint {
		copyIn(j.ch, 0)
	}
}

// Rendering restores the mean of small filled blocks (up to
// bspSplitBumpArea pixels): the vertices average a small block with its
// neighbours and would wash out details such as an eye. The correction is a
// bump that vanishes on the block's border, so joins stay smooth; at half
// strength it keeps details without speckling isolated quantized blocks.
var bspSplitBump, bspSplitBumpArea = 0.5, 16

// edgeActivity buckets the spread of the decoded pixels along the top and
// left edges of the block in level steps (0, 1, 2+; 3 without neighbours):
// a block next to a varying edge splits more often.
func (c *bspCoder) edgeActivity(x, y, w, h int) int {
	ch := c.ch
	lo, hi := 255, 0
	if c.avail(x, y-1) {
		for _, v := range ch.rec[(y-1)*ch.w+x : (y-1)*ch.w+x+w] {
			lo, hi = min(lo, int(v)), max(hi, int(v))
		}
	}
	if c.avail(x-1, y) {
		for py := y; py < y+h; py++ {
			v := int(ch.rec[py*ch.w+x-1])
			lo, hi = min(lo, v), max(hi, v)
		}
	}
	if hi < lo {
		return 3
	}
	return min((hi-lo)/ch.lv.step, 2)
}

// splitError returns the mean squared error of filling the source block
// with its mean, and the largest distance of a smoothed pixel from the
// smoothed mean (encoder only).
func (c *bspCoder) splitError(x, y, w, h int) (float64, float64) {
	var sum, sq, ssum int64
	lo, hi := byte(255), byte(0)
	for py := y; py < y+h; py++ {
		for i, v := range c.src[py*c.ch.w+x : py*c.ch.w+x+w] {
			sum += int64(v)
			sq += int64(v) * int64(v)
			sv := c.smooth[py*c.ch.w+x+i]
			ssum += int64(sv)
			lo, hi = min(lo, sv), max(hi, sv)
		}
	}
	n := float64(w * h)
	m, sm := float64(sum)/n, float64(ssum)/n
	return float64(sq)/n - m*m, max(sm-float64(lo), float64(hi)-sm)
}

// bspSplitSmoothRadius is the radius of the window the per-pixel test
// smooths the source with (1: 3x3; 0: no smoothing).
var bspSplitSmoothRadius = 1

// boxSmooth3 writes the mean over the bspSplitSmoothRadius window of plane
// (clipped at the edges) into out.
func boxSmooth3(plane []byte, w, h int, out []byte) {
	boxSmoothRows(plane, w, h, out, 0, h)
}

// boxSmoothPar is boxSmooth3 over bands of rows in parallel.
func boxSmoothPar(plane []byte, w, h int, out []byte, parallel bool) {
	bands := 1
	if parallel {
		bands = min(runtime.NumCPU(), h/32)
	}
	if bands <= 1 {
		boxSmoothRows(plane, w, h, out, 0, h)
		return
	}
	runParallel(bands, true, func(b int) {
		boxSmoothRows(plane, w, h, out, b*h/bands, (b+1)*h/bands)
	})
}

// boxSmoothRows writes rows [y0, y1) of boxSmooth3. With the 3x3 window
// the inner rows go to the box3Row kernel (the edges keep their own
// divisors); the result is the same.
func boxSmoothRows(plane []byte, w, h int, out []byte, y0, y1 int) {
	if bspSplitSmoothRadius != 1 || w < 3 || h < 3 {
		boxSmoothRowsGen(plane, w, h, out, y0, y1)
		return
	}
	for y := y0; y < y1; y++ {
		if y == 0 || y == h-1 {
			// The top and bottom rows: 2x2 windows in the corners, 3x2
			// along the edge, rounded as boxSmoothRowsGen (no buffer).
			a, b := plane[0:w], plane[w:2*w]
			if y == h-1 {
				a, b = plane[(h-2)*w:(h-1)*w], plane[(h-1)*w:h*w]
			}
			o := out[y*w : (y+1)*w]
			o[0] = byte((int(a[0]) + int(a[1]) + int(b[0]) + int(b[1]) + 2) / 4)
			for x := 1; x < w-1; x++ {
				s := int(a[x-1]) + int(a[x]) + int(a[x+1]) + int(b[x-1]) + int(b[x]) + int(b[x+1])
				o[x] = byte((s + 3) / 6)
			}
			o[w-1] = byte((int(a[w-2]) + int(a[w-1]) + int(b[w-2]) + int(b[w-1]) + 2) / 4)
			continue
		}
		p, c, n := plane[(y-1)*w:y*w], plane[y*w:(y+1)*w], plane[(y+1)*w:(y+2)*w]
		o := out[y*w : (y+1)*w]
		box3Row(p, c, n, o, w)
		// The first and last columns: 2x3 windows.
		o[0] = byte((int(p[0]) + int(p[1]) + int(c[0]) + int(c[1]) + int(n[0]) + int(n[1]) + 3) / 6)
		o[w-1] = byte((int(p[w-2]) + int(p[w-1]) + int(c[w-2]) + int(c[w-1]) + int(n[w-2]) + int(n[w-1]) + 3) / 6)
	}
}

// box3RowGo writes o[x] = (the 3x3 sum around x + 4) / 9 for x from x0 to
// w-2, from the rows p, c, n.
func box3RowGo(p, c, n, o []byte, w, x0 int) {
	for x := max(1, x0); x < w-1; x++ {
		s := int(p[x-1]) + int(p[x]) + int(p[x+1]) + int(c[x-1]) + int(c[x]) + int(c[x+1]) + int(n[x-1]) + int(n[x]) + int(n[x+1])
		o[x] = byte((s + 4) / 9)
	}
}

// boxSmoothRowsGen writes rows [y0, y1) of boxSmooth3 for any radius.
func boxSmoothRowsGen(plane []byte, w, h int, out []byte, y0, y1 int) {
	// Separable running sums: per row the horizontal window sums, then a
	// running vertical sum of them; one rounding at the end, so the result
	// equals the direct mean. Only the 2r+2 rows of horizontal sums inside
	// the vertical window are kept, in a ring.
	r := bspSplitSmoothRadius
	k := 2*r + 2
	buf := make([]int32, (k+2)*w)
	ring, cols, acc := buf[:k*w], buf[k*w:(k+1)*w], buf[(k+1)*w:]
	hsum := func(y int) []int32 {
		row := plane[y*w : y*w+w]
		dst := ring[(y%k)*w : (y%k)*w+w]
		s := int32(0)
		for x := 0; x < min(r, w); x++ {
			s += int32(row[x])
		}
		x := 0
		for ; x < min(r+1, w); x++ {
			if j := x + r; j < w {
				s += int32(row[j])
			}
			if j := x - r - 1; j >= 0 {
				s -= int32(row[j])
			}
			dst[x] = s
		}
		for ; x < w-r; x++ {
			s += int32(row[x+r]) - int32(row[x-r-1])
			dst[x] = s
		}
		for ; x < w; x++ {
			if j := x + r; j < w {
				s += int32(row[j])
			}
			if j := x - r - 1; j >= 0 {
				s -= int32(row[j])
			}
			dst[x] = s
		}
		return dst
	}
	for x := 0; x < w; x++ {
		cols[x] = int32(min(w-1, x+r) - max(0, x-r) + 1)
	}
	first := max(0, y0-r)
	for y := first; y < min(y0+r, h); y++ {
		for x, v := range hsum(y) {
			acc[x] += v
		}
	}
	full := int32((2*r + 1) * (2*r + 1))
	for y := y0; y < y1; y++ {
		if j := y - r - 1; j >= first {
			for x, v := range ring[(j%k)*w : (j%k)*w+w] {
				acc[x] -= v
			}
		}
		if j := y + r; j < h {
			for x, v := range hsum(j) {
				acc[x] += v
			}
		}
		rows := int32(min(h-1, y+r) - max(0, y-r) + 1)
		o := out[y*w : y*w+w]
		if rows*int32(2*r+1) == full && full == 9 && w > 2 {
			// Interior rows of the 3x3 window: a constant divisor.
			o[0] = byte((acc[0] + cols[0]*rows/2) / (cols[0] * rows))
			for x := 1; x < w-1; x++ {
				o[x] = byte((acc[x] + 4) / 9)
			}
			o[w-1] = byte((acc[w-1] + cols[w-1]*rows/2) / (cols[w-1] * rows))
			continue
		}
		for x := range o {
			n := cols[x] * rows
			o[x] = byte((acc[x] + n/2) / n)
		}
	}
}

// bspJoint is a chroma channel coded in the luma tree (BSP1 flag bit 6):
// every leaf carries its value after the luma value.
type bspJoint struct {
	ch          *bspChannel
	src, smooth []byte // encoder only
	splitT      float64
	splitD      float64
	lastIdx     int
	blocks      []bspBlock // decoded leaves, in band order
}

// addBlock keeps the decoded leaf (x, y, w, h) of the luma with level v as
// the channel holds it (none at half resolution where it holds no pixel).
func (j *bspJoint) addBlock(x, y, w, h int, v byte) {
	if x, y, w, h = j.ch.own(x, y, w, h); w > 0 && h > 0 {
		j.blocks = append(j.blocks, bspBlock{x: int32(x), y: int32(y), w: uint8(w), h: uint8(h), v: v})
	}
}

// leafPredict predicts a leaf's level index in ch from the decoded pixels
// along its top and left edges: with both, the median of the top mean, the
// left mean and their planar extrapolation through the corner pixel (as in
// LOCO-I); with one, its mean; with none, last.
func (c *bspCoder) leafPredict(ch *bspChannel, x, y, w, h, last int) int {
	lv := &ch.lv
	near := func(v int) int { return int(lv.near[max(0, min(255, v))]) }
	top, left := c.avail(x, y-1), c.avail(x-1, y)
	ts, ls := 0, 0
	if ch.sub != 0 {
		// Half resolution: the pixels under the luma's neighbours.
		if top {
			for px := x; px < x+w; px++ {
				ts += int(ch.rec[ch.at(px, y-1)])
			}
		}
		if left {
			for py := y; py < y+h; py++ {
				ls += int(ch.rec[ch.at(x-1, py)])
			}
		}
		switch {
		case top && left:
			t, l := (ts+w/2)/w, (ls+h/2)/h
			g := t + l - int(ch.rec[ch.at(x-1, y-1)])
			return near(max(0, min(255, max(min(t, l), min(max(t, l), g)))))
		case top:
			return near((ts + w/2) / w)
		case left:
			return near((ls + h/2) / h)
		}
		return last
	}
	if top {
		for _, v := range ch.rec[(y-1)*ch.w+x : (y-1)*ch.w+x+w] {
			ts += int(v)
		}
	}
	if left {
		for py := y; py < y+h; py++ {
			ls += int(ch.rec[py*ch.w+x-1])
		}
	}
	switch {
	case top && left:
		t, l := (ts+w/2)/w, (ls+h/2)/h
		g := t + l - int(ch.rec[(y-1)*ch.w+x-1])
		return near(max(0, min(255, max(min(t, l), min(max(t, l), g)))))
	case top:
		return near((ts + w/2) / w)
	case left:
		return near((ls + h/2) / h)
	}
	return last
}

// temporalPredict is a video frame's leaf prediction (luma and joint
// chroma): halfway between the neighbours' (pred) and the reference's mean
// there. On a call's 300 frames (BD-rate against whole pictures) -48.8% for
// -46.8% with the neighbours' alone (luma only: -48.3%); the reference's
// alone -46.8%, a quarter of it -47.9%, three quarters -47.3%.
func temporalPredict(ch *bspChannel, x, y, w, h, pred int) int {
	if ch.sub != 0 {
		// Half resolution: the reference's pixels the block holds (the
		// one under its corner when none).
		bx, by, bw, bh := ch.own(x, y, w, h)
		if bw <= 0 || bh <= 0 {
			bx, by, bw, bh = x>>1, y>>1, 1, 1
		}
		var s int64
		for py := by; py < by+bh; py++ {
			for _, v := range ch.ref[py*ch.w+bx : py*ch.w+bx+bw] {
				s += int64(v)
			}
		}
		m := int(ch.lv.near[(s+int64(bw*bh)/2)/int64(bw*bh)])
		return (pred + m + 1) / 2
	}
	return (pred + leafMean(ch, ch.ref, x, y, w, h) + 1) / 2
}

// leafMean is the level index of the source block's mean (encoder only).
func leafMean(ch *bspChannel, src []byte, x, y, w, h int) int {
	lv := &ch.lv
	var s int64
	W := ch.w
	if ch.sub != 0 {
		W = ch.lw // the source at the luma's resolution
	}
	for py := y; py < y+h; py++ {
		for _, v := range src[py*W+x : py*W+x+w] {
			s += int64(v)
		}
	}
	return int(lv.near[(s+int64(w*h)/2)/int64(w*h)])
}

// fillLeaf draws a decoded leaf into ch.
func fillLeaf(ch *bspChannel, x, y, w, h, depth int, v byte) {
	s := uint8(depth + 1)
	if ch.sub != 0 {
		x, y, w, h = ch.own(x, y, w, h)
	}
	for py := y; py < y+h; py++ {
		row := ch.rec[py*ch.w+x : py*ch.w+x+w]
		size := ch.size[py*ch.w+x : py*ch.w+x+w]
		for i := range row {
			row[i], size[i] = v, s
		}
	}
}

// signedExcl codes v like signed, knowing that v != ex.
func (s *symCoder) signedExcl(zero, sign *bitModel, mag *uintModel, v, ex int) int {
	if ex == 0 {
		var neg uint32
		if v < 0 {
			neg, v = 1, -v
		}
		neg = s.bit(sign, neg)
		m := int(s.uint(mag, uint32(max(v, 1)-1))) + 1
		if neg != 0 {
			return -m
		}
		return m
	}
	if ex > 0 && v > ex {
		v--
	} else if ex < 0 && v < ex {
		v++
	}
	r := s.signed(zero, sign, mag, v)
	if ex > 0 && r >= ex {
		r++
	} else if ex < 0 && r <= ex {
		r--
	}
	return r
}

// splitLeaf codes a filled block's value and draws it.
func (c *bspCoder) splitLeaf(x, y, w, h, depth, index int, sib splitSib) (splitSib, error) {
	statsCat = statLuma
	ch, lv := c.ch, &c.ch.lv
	// With a plan, two leaf siblings never share their levels.
	excl := bspExcl && c.optimizeSplit && sib.state == 1
	var want [3]int
	if c.sc.e != nil {
		if c.hasPlan() {
			nd := c.planNode(index)
			want[0] = int(lv.idx[nd.level])
			for n, j := range c.joint {
				want[n+1] = int(j.ch.lv.idx[nd.clevel[n]])
			}
		} else {
			want[0] = leafMean(ch, c.src, x, y, w, h)
			for n, j := range c.joint {
				want[n+1] = leafMean(j.ch, j.src, x, y, w, h)
			}
		}
	}
	nch := 1 + len(c.joint)
	// equal reports whether the first upto levels equal the sibling's.
	equal := func(got [3]int, upto int) bool {
		for n := 0; n < upto; n++ {
			if got[n] != sib.v[n] {
				return false
			}
		}
		return true
	}
	var got [3]int
	copy(got[:], want[:])
	exclY := excl && (nch == 1 || bspExclLuma)
	var pred int
	var wpPreds [4]int
	wpOK := false
	if bspWP > 0 && c.avail(x, y-1) && c.avail(x-1, y) {
		pred, wpPreds, wpOK = c.wpPredict(x, y, w, h, c.lastIdx)
	} else {
		pred = c.leafPredict(ch, x, y, w, h, c.lastIdx)
	}
	if ch.ref != nil {
		pred = temporalPredict(ch, x, y, w, h, pred)
	}
	k := min(depth, bspSplitDepths-1)
	var res, idx int
	if c.sc.e != nil && (bspLumaRDQ > 0 && want[0] != pred || exclY && want[0] == sib.v[0]) {
		st := blockSplitStats(c.src, c.src, ch.w, x, y, w, h)
		nn := int64(w * h)
		sse := func(i int) float64 {
			v := int64(lv.lvl[i])
			return st.sse(v, nn)
		}
		if exclY && want[0] == sib.v[0] {
			// The sibling took this level by rate: take the best other.
			best, bc := -1, 0.0
			for _, i := range []int{pred, want[0] - 1, want[0] + 1} {
				if i >= 0 && i <= lv.kmax && i != sib.v[0] && (best < 0 || sse(i) < bc) {
					best, bc = i, sse(i)
				}
			}
			want[0] = best
		}
		if bspLumaRDQ > 0 && want[0] != pred && !(exclY && pred == sib.v[0]) && sse(pred)-sse(want[0]) < c.splitT*c.splitRate*bspLumaRDQ {
			want[0] = pred
		}
		got[0] = want[0]
	}
	rk := k
	if exclY {
		res = c.sc.codeRes(&c.m.bzero[rk], &c.m.bsign[rk], &c.m.bmag[rk], want[0]-pred, sib.v[0]-pred, true, -pred, lv.kmax-pred)
	} else {
		res = c.sc.codeRes(&c.m.bzero[rk], &c.m.bsign[rk], &c.m.bmag[rk], want[0]-pred, 0, false, -pred, lv.kmax-pred)
	}
	idx = pred + res
	if idx < 0 || idx > lv.kmax {
		return splitSib{}, errCtxStream
	}
	got[0] = idx
	c.lastIdx = idx
	if c.sc.d != nil || c.keepBlocks {
		c.blocks = append(c.blocks, bspBlock{x: int32(x), y: int32(y), w: uint8(w), h: uint8(h), v: lv.lvl[idx]})
	}
	// Joint chroma follows: predicted the same way in its own plane, with
	// contexts by depth and by whether the luma changed.
	jk := k * 2
	if res != 0 {
		jk++
	}
	statsCat = statChroma
	for n, j := range c.joint {
		jl := &j.ch.lv
		if c.inherit {
			ji := c.inh[n]
			got[n+1] = ji
			if c.sc.d != nil || c.keepBlocks {
				j.addBlock(x, y, w, h, jl.lvl[ji])
			}
			fillLeaf(j.ch, x, y, w, h, depth, jl.lvl[ji])
			continue
		}
		jp := c.leafPredict(j.ch, x, y, w, h, j.lastIdx)
		if j.ch.ref != nil {
			jp = temporalPredict(j.ch, x, y, w, h, jp)
		}
		if bspCfL > 0 && idx != pred {
			jp = c.cflPredict(j.ch, x, y, w, h, jp, int(lv.lvl[idx])-int(lv.lvl[pred]))
		}
		jw := want[n+1]
		if c.sc.e != nil && bspJointRDQ > 0 && jw != jp && (bspChromaCapT == 0 || float64(absInt(int(jl.lvl[jw])-int(jl.lvl[jp]))) <= bspChromaCapT*float64(int(lv.lvl[idx])+16)/128) {
			st := blockSplitStats(j.src, j.src, ch.w, x, y, w, h)
			nn := int64(w * h)
			sse := func(i int) float64 {
				v := int64(jl.lvl[i])
				return st.sse(v, nn)
			}
			trial := got
			trial[n+1] = jp
			if (sse(jp)-sse(jw))*c.splitT/j.splitT < c.splitT*c.splitRate*bspJointRDQ && !(excl && !bspExclLuma && equal(trial, nch)) {
				jw = jp
			}
		}
		jc := jk
		var ji int
		if bspCrCtx && n == 1 {
			t := 1
			if c.cbRes < 0 {
				t = 0
			} else if c.cbRes > 0 {
				t = 2
			}
			jc2 := min(depth, bspSplitDepths-1)/4*3 + t
			ji = jp + c.sc.codeRes(&c.m.czero[jc2], &c.m.csign[jc2], &c.m.cmag[jc2], jw-jp, 0, false, -jp, jl.kmax-jp)
		} else if excl && !bspExclLuma && n == nch-2 && equal(got, n+1) {
			// The last channel: the others match the sibling, so this
			// one cannot.
			ji = jp + c.sc.codeRes(&c.m.jzero[n][jc], &c.m.jsign[n][jc], &c.m.jmag[n][jc], jw-jp, sib.v[n+1]-jp, true, -jp, jl.kmax-jp)
		} else {
			ji = jp + c.sc.codeRes(&c.m.jzero[n][jc], &c.m.jsign[n][jc], &c.m.jmag[n][jc], jw-jp, 0, false, -jp, jl.kmax-jp)
		}
		if ji < 0 || ji > jl.kmax {
			return splitSib{}, errCtxStream
		}
		if n == 0 {
			c.cbRes = ji - jp
		}
		got[n+1] = ji
		j.lastIdx = ji
		if c.sc.d != nil || c.keepBlocks {
			j.addBlock(x, y, w, h, jl.lvl[ji])
		}
		fillLeaf(j.ch, x, y, w, h, depth, jl.lvl[ji])
	}
	fillLeaf(ch, x, y, w, h, depth, lv.lvl[idx])
	if c.btcOn && btcEligible(w, h) {
		btc := false
		if c.sc.e != nil && c.hasPlan() {
			btc = c.planNode(index).btc
		}
		tex, err := c.btcLeaf(x, y, w, h, lv.lvl[idx], btc)
		if err != nil {
			return splitSib{}, err
		}
		if tex && (c.sc.d != nil || c.keepBlocks) {
			c.blocks[len(c.blocks)-1].btc = true
		}
	}
	if bspWP > 0 {
		c.wpRecord(x, y, w, h, int(lv.lvl[idx]), wpPreds, wpOK)
	}
	return splitSib{state: 1, v: got}, nil
}

// checkSplitFlags rejects combinations of the luma mode bits.
func checkSplitFlags(flags byte) error {
	modes := 0
	for _, b := range []byte{2, 4, 8} {
		if flags&b != 0 {
			modes++
		}
	}
	if modes > 1 {
		return fmt.Errorf("bsp: conflicting luma modes")
	}
	return nil
}

// bspBlock is a decoded filled block of error-split luma.
type bspBlock struct {
	x, y int32
	w, h uint8 // a leaf is clipped to a tile, so each side is at most 64
	v    uint8
	btc  bool // a textured leaf: drawn as decoded
}

// renderSplitCorners redraws the filled blocks of error-split luma smoothly.
// It first builds the vertex map: junctions are the lattice points where
// block corners meet, and each takes one value, the mean of the filled
// values of the up to four pixels around it. Each side of a block runs
// piecewise linearly through the junctions on it: its own two corners and
// those of smaller neighbours meeting it, so neighbours join without seams.
// The block is the Coons patch of its four sides; between equal blocks this
// is a bilinear blend across the whole block. Single pixels stay filled.
// renderSplitCorners draws ch with the scratch planes number s.
func (d *Decoder) renderSplitCorners(ch *bspChannel, enhanced bool, s int) {
	w, h := ch.w, ch.h
	strength, bumpArea := bspSplitBump, bspSplitBumpArea
	if enhanced {
		bumpArea = bspEnhBumpArea
		strength = (0.5 + 0.5*float64(max(0, 16-ch.lv.step))/15) * bspBumpMul
		if ch.lv.step > 16 && bspBumpCoarse > 0 {
			// Coarse levels leave larger errors to restore.
			strength *= 1 + bspBumpCoarse*float64(ch.lv.step-16)/16
		}
	}
	if bspBumpOff {
		strength = 0
	}
	d.bspFlatPix[s] = grow(d.bspFlatPix[s], w*h)
	flat := d.bspFlatPix[s]
	copy(flat, ch.rec[:w*h])
	// vertex holds a junction's value in 1/64 units plus one; 0 means no
	// junction.
	d.bspVertex[s] = grow(d.bspVertex[s], (w+1)*(h+1))
	vertex := d.bspVertex[s]
	const chunk = 1 << 16
	runParallel((len(vertex)+chunk-1)/chunk, d.Parallel && len(vertex) > chunk, func(i int) {
		clear(vertex[i*chunk : min(len(vertex), (i+1)*chunk)])
	})
	// A junction on a block cell of the hybrid takes the tree's pixels
	// only: a cell's corner pixel (a letter's stroke on a light field) drew
	// the next flat leaf into a ramp, which the bump then pushed to white.
	cells := d.bspChans[0].cells
	if l := d.bspChans[0]; l.w != w || l.h != h {
		cells = nil
	}
	tilesX := (w + bspTile - 1) / bspTile
	junctions := func(blocks []bspBlock) {
		for _, b := range blocks {
			x, y, bw, bh := int(b.x), int(b.y), int(b.w), int(b.h)
			t, u := y*(w+1)+x, (y+bh)*(w+1)+x
			if vertex[t] == 0 {
				setJunction(vertex, flat, cells, tilesX, w, h, x, y)
			}
			if vertex[t+bw] == 0 {
				setJunction(vertex, flat, cells, tilesX, w, h, x+bw, y)
			}
			if vertex[u] == 0 {
				setJunction(vertex, flat, cells, tilesX, w, h, x, y+bh)
			}
			if vertex[u+bw] == 0 {
				setJunction(vertex, flat, cells, tilesX, w, h, x+bw, y+bh)
			}
		}
	}
	// The blocks come by tile row; a tile row's junctions lie on its rows
	// of the lattice, sharing only its border rows with its neighbours. Even
	// tile rows, then odd ones, run in parallel without touching the same
	// junctions. Every junction takes the same value whoever writes it.
	tileRows := (h + bspTile - 1) / bspTile
	starts := make([]int, tileRows+1)
	k := 0
	for tr := 0; tr < tileRows; tr++ {
		starts[tr] = k
		for k < len(ch.blocks) && int(ch.blocks[k].y)/bspTile == tr {
			k++
		}
	}
	starts[tileRows] = k
	if k != len(ch.blocks) || !d.Parallel || tileRows < 3 {
		junctions(ch.blocks)
	} else {
		for parity := 0; parity < 2; parity++ {
			n := (tileRows - parity + 1) / 2
			runParallel(n, true, func(i int) {
				tr := 2*i + parity
				junctions(ch.blocks[starts[tr]:starts[tr+1]])
			})
		}
	}
	draw := func(strength float64) {
		const batch = 64
		runParallel((len(ch.blocks)+batch-1)/batch, d.Parallel && len(ch.blocks) > 1024, func(job int) {
			sc := drawScratchPool.Get().(*drawScratch)
			for k := job * batch; k < min(len(ch.blocks), (job+1)*batch); k++ {
				d.drawSplitBlock(ch, k, vertex, flat, strength, bumpArea, sc)
			}
			drawScratchPool.Put(sc)
		})
	}
	draw(strength)
	if t := d.Seam; t >= 0 && !ch.ccCells {
		if t == 0 {
			t = min(bspSeamDefault, bspSeamSteps*ch.lv.step)
		}
		smoothSeams(ch, t)
	}
}

// setJunction gives the lattice point (px, py) of the w x h plane its
// value: the mean of the filled values of the up to four
// pixels around it, in 1/64 units plus one, the block cells' pixels only
// when it has no others.
func setJunction(vertex []int32, flat []uint8, cells []uint64, tilesX, w, h, px, py int) {
	i := py*(w+1) + px
	if px > 0 && py > 0 && px < w && py < h {
		// Four pixels: their mean, (sum·64+2)/4, is sum·16 when all of
		// them count, as when all are in cells or none is.
		r := (py-1)*w + px - 1
		q := flat[r : r+w+2]
		a, b, c, d := int(q[0]), int(q[1]), int(q[w]), int(q[w+1])
		if cells == nil {
			vertex[i] = int32(a+b+c+d)*16 + 1
			return
		}
		// The four share a cell but across a cell's edge.
		ia := inHybridCell(cells, tilesX, px-1, py-1)
		ib := ia
		if px%bspHybridSide == 0 {
			ib = inHybridCell(cells, tilesX, px, py-1)
		}
		ic, id := ia, ib
		if py%bspHybridSide == 0 {
			ic = inHybridCell(cells, tilesX, px-1, py)
			id = ic
			if px%bspHybridSide == 0 {
				id = inHybridCell(cells, tilesX, px, py)
			}
		}
		if ia == ib && ia == ic && ia == id {
			vertex[i] = int32(a+b+c+d)*16 + 1
			return
		}
		// The pixels outside cells (at least one).
		sum, n := 0, 0
		for k, in := range [4]bool{ia, ib, ic, id} {
			if !in {
				sum, n = sum+[4]int{a, b, c, d}[k], n+1
			}
		}
		vertex[i] = int32((sum*64+n/2)/n) + 1
		return
	}
	sum, n, csum, cnt := 0, 0, 0, 0
	for qy := max(py-1, 0); qy <= min(py, h-1); qy++ {
		for qx := max(px-1, 0); qx <= min(px, w-1); qx++ {
			v := int(flat[qy*w+qx])
			if cells != nil && inHybridCell(cells, tilesX, qx, qy) {
				csum, cnt = csum+v, cnt+1
				continue
			}
			sum, n = sum+v, n+1
		}
	}
	if n == 0 {
		sum, n = csum, cnt
	}
	vertex[i] = int32((sum*64+n/2)/n) + 1
}

// inHybridCell reports whether pixel (x, y) lies in a block cell of the
// masks cells (by tile, tilesX a row).
func inHybridCell(cells []uint64, tilesX, x, y int) bool {
	const cn = bspTile / bspHybridSide
	ux, uy := uint(x), uint(y) // not negative: shifts, not divisions
	m := cells[int(uy/bspTile)*tilesX+int(ux/bspTile)]
	return m>>(((uy%bspTile)/bspHybridSide)*cn+(ux%bspTile)/bspHybridSide)&1 != 0
}

// boxBlurPlane blurs the w x h plane p by a (2r+1)^2 box, edges clamped,
// in integers (a sum times a reciprocal, rounded): rows by their windows'
// sums (the kernels, 16 pixels a step; Go at the edges), then columns by
// running sums of whole rows in uint16 lanes, both in parallel bands.
// blurPool holds boxBlurPlane's buffers: a video blurs every frame (fresh
// memory a frame cost runtime.madvise and its clearing a third of split
// video's coding).
var blurPool sync.Pool

// blurTmp is a buffer of n bytes from blurPool (its content any: every byte
// is written before read).
func blurTmp(n int) []byte {
	if b, ok := blurPool.Get().(*[]byte); ok && cap(*b) >= n {
		return (*b)[:n]
	}
	return make([]byte, n)
}

func boxBlurPlane(p []byte, w, h, r int, parallel bool) {
	if r > 127 {
		// Sums of more than 255 bytes do not fit the kernels' uint16 lanes.
		boxBlurPlaneGo(p, w, h, r, parallel)
		return
	}
	n := 2*r + 1
	inv := (1<<16 + n/2) / n // 1/n in 1/65536
	tmp := blurTmp(w * h)
	defer blurPool.Put(&tmp)
	parallelRows(parallel, w, h, func(y0, y1 int) {
		for y := y0; y < y1; y++ {
			row, out := p[y*w:(y+1)*w], tmp[y*w:(y+1)*w]
			// The kernel takes the pixels whose window lies within the row
			// (from x = r), Go the rest.
			k := hBlurSIMD(row, out, r, inv)
			for x := 0; x < w; x++ {
				if x == r && k > 0 {
					x += k - 1
					continue
				}
				s := 0
				for i := x - r; i <= x+r; i++ {
					s += int(row[min(w-1, max(0, i))])
				}
				out[x] = byte((s*inv + 1<<15) >> 16)
			}
		}
	})
	parallelRows(parallel, w, h, func(y0, y1 int) {
		col := make([]uint16, w)
		for i := y0 - r; i <= y0+r; i++ {
			row := tmp[min(h-1, max(0, i))*w:]
			for x := range col {
				col[x] += uint16(row[x])
			}
		}
		for y := y0; y < y1; y++ {
			out := p[y*w : (y+1)*w]
			add, sub := tmp[min(h-1, y+r+1)*w:], tmp[max(0, y-r)*w:]
			for x := vBlurSIMD(col, add, sub, out, inv); x < w; x++ {
				out[x] = byte((int(col[x])*inv + 1<<15) >> 16)
				col[x] += uint16(add[x]) - uint16(sub[x])
			}
		}
	})
}

// boxBlurPlaneGo is boxBlurPlane without the kernels, for radii whose sums
// overflow their lanes.
func boxBlurPlaneGo(p []byte, w, h, r int, parallel bool) {
	n := 2*r + 1
	inv := (1<<16 + n/2) / n // 1/n in 1/65536
	tmp := make([]byte, w*h)
	parallelRows(parallel, w, h, func(y0, y1 int) {
		for y := y0; y < y1; y++ {
			row, out := p[y*w:(y+1)*w], tmp[y*w:(y+1)*w]
			s := 0
			for i := -r; i <= r; i++ {
				s += int(row[min(w-1, max(0, i))])
			}
			for x := 0; x < w; x++ {
				out[x] = byte((s*inv + 1<<15) >> 16)
				s += int(row[min(w-1, x+r+1)]) - int(row[max(0, x-r)])
			}
		}
	})
	parallelRows(parallel, w, h, func(y0, y1 int) {
		col := make([]int, w)
		for i := y0 - r; i <= y0+r; i++ {
			row := tmp[min(h-1, max(0, i))*w:]
			for x := range col {
				col[x] += int(row[x])
			}
		}
		for y := y0; y < y1; y++ {
			out := p[y*w : (y+1)*w]
			add, sub := tmp[min(h-1, y+r+1)*w:], tmp[max(0, y-r)*w:]
			for x := range out {
				out[x] = byte((col[x]*inv + 1<<15) >> 16)
				col[x] += int(add[x]) - int(sub[x])
			}
		}
	})
}

// bspSeamDefault is the largest step across the border of a block drawn
// as decoded (a textured leaf or a block cell) the decoder smooths as a
// seam by default (Decoder.Seam), at most bspSeamSteps level steps of the
// tree; larger steps are edges. With a fixed 64 the seams cost 2 dB at q90
// (split) and 8 dB with -hybrid, whose block cells are nearly exact
// there; four steps keep them at q0-13 and drop them where they hurt.
const (
	bspSeamDefault = 64
	bspSeamSteps   = 4
)

// smoothSeams softens the small steps across the borders of the blocks of
// ch drawn as decoded: the two pixels on either side move towards each
// other, by a third of the step next to the border and a sixth one pixel
// further.
func smoothSeams(ch *bspChannel, t int) {
	w, h, rec := ch.w, ch.h, ch.rec
	// pair blends the pixels a (inside, a2 further in) and b (outside, b2
	// further out) when their step is a seam.
	pair := func(a2, a, b, b2 int) {
		d := int(rec[b]) - int(rec[a])
		if d == 0 || d > t || d < -t {
			return
		}
		rec[a] = byte(int(rec[a]) + d/3)
		rec[b] = byte(int(rec[b]) - d/3)
		if a2 >= 0 {
			rec[a2] = byte(int(rec[a2]) + d/6)
		}
		if b2 >= 0 {
			rec[b2] = byte(int(rec[b2]) - d/6)
		}
	}
	for _, b := range ch.blocks {
		if !b.btc {
			continue
		}
		x, y, bw, bh := int(b.x), int(b.y), int(b.w), int(b.h)
		for py := y; py < y+bh; py++ {
			r := py * w
			if x > 0 {
				pair(ifInt(bw > 1, r+x+1, -1), r+x, r+x-1, ifInt(x > 1, r+x-2, -1))
			}
			if x+bw < w {
				pair(ifInt(bw > 1, r+x+bw-2, -1), r+x+bw-1, r+x+bw, ifInt(x+bw+1 < w, r+x+bw+1, -1))
			}
		}
		for px := x; px < x+bw; px++ {
			if y > 0 {
				pair(ifInt(bh > 1, (y+1)*w+px, -1), y*w+px, (y-1)*w+px, ifInt(y > 1, (y-2)*w+px, -1))
			}
			if y+bh < h {
				pair(ifInt(bh > 1, (y+bh-2)*w+px, -1), (y+bh-1)*w+px, (y+bh)*w+px, ifInt(y+bh+1 < h, (y+bh+1)*w+px, -1))
			}
		}
	}
}

func ifInt(c bool, a, b int) int {
	if c {
		return a
	}
	return b
}

// splitSide fills e[0..n] along a side of a block of value own from (sx,
// sy) in direction (dx, dy): junctions take their value, the points between
// them are linear. Both ends are corners, hence junctions. A stretch
// between junctions borders one neighbour, whose pixel is at (ox, oy) from
// its start; when the neighbour's value is within bspSideEqual of the
// block's, the stretch runs from each junction to their mean in its middle,
// so nearly equal neighbours do not join through a band of their
// surroundings' values.
func splitSide(vertex []int32, flat []byte, w, h, own, sx, sy, dx, dy, n int, e []int, ox, oy int) {
	stride := w + 1
	i0 := sy*stride + sx
	step := dy*stride + dx
	e[0] = 0
	if v := vertex[i0]; v != 0 {
		e[0] = int(v) - 1
	}
	last := 0
	for k := 1; k <= n; k++ {
		v := vertex[i0+k*step]
		if v == 0 {
			continue
		}
		e[k] = int(v) - 1
		if k-last > 1 {
			nb := -1000
			if px, py := sx+last*dx+ox, sy+last*dy+oy; bspSideEqual >= 0 && px >= 0 && py >= 0 && px < w && py < h {
				nb = int(flat[py*w+px])
			}
			if absInt(nb-own) <= bspSideEqual {
				if n := k - last; n&(n-1) == 0 {
					// n a power of two: j/half is exact, so the float
					// sum below is the fraction num/n exactly (not
					// negative), rounded the same in integers.
					m := (own + nb) * 32
					a, b := e[last]-m, e[k]-m
					for j := last + 1; j < k; j++ {
						num := m*n + a*max(0, n-2*(j-last)) + b*max(0, n-2*(k-j))
						e[j] = (num + n/2) / n
					}
				} else {
					m := float64((own + nb) * 32)
					half := float64(k-last) / 2
					for j := last + 1; j < k; j++ {
						f0 := max(0, 1-float64(j-last)/half)
						f1 := max(0, 1-float64(k-j)/half)
						e[j] = int(m + (float64(e[last])-m)*f0 + (float64(e[k])-m)*f1 + 0.5)
					}
				}
			} else if n := k - last; n&(n-1) == 0 {
				// The values are not negative: a shift is the division.
				sh := uint(bits.TrailingZeros(uint(n)))
				base, d := e[last]*n, e[k]-e[last]
				for j := last + 1; j < k; j++ {
					e[j] = (base + d*(j-last)) >> sh
				}
			} else {
				for j := last + 1; j < k; j++ {
					e[j] = (e[last]*(k-j) + e[k]*(j-last)) / (k - last)
				}
			}
		}
		last = k
	}
}

// drawScratch holds drawSplitBlock's sides and row terms, kept across the
// blocks of a batch: arrays declared in it were zeroed at every block (and
// row), several kilobytes for a block of a few pixels. Every entry read is
// written first for its block (a side's ends are junctions).
type drawScratch struct {
	top, bottom, left, right [65]int
	kvpu, m                  [64]float64
}

// drawScratchPool keeps the scratch of the drawing's batches.
var drawScratchPool = sync.Pool{New: func() any { return new(drawScratch) }}

// drawSplitBlock draws block k of ch through the vertex map.
func (d *Decoder) drawSplitBlock(ch *bspChannel, k int, vertex []int32, flat []uint8, strength float64, bumpArea int, sc *drawScratch) {
	w := ch.w
	{
		b := ch.blocks[k]
		x, y, bw, bh := int(b.x), int(b.y), int(b.w), int(b.h)
		if bw*bh < 2 || b.btc {
			return
		}
		own := int(b.v)
		top, bottom, left, right := &sc.top, &sc.bottom, &sc.left, &sc.right
		splitSide(vertex, flat, w, ch.h, own, x, y, 1, 0, bw, top[:], 0, -1)
		splitSide(vertex, flat, w, ch.h, own, x, y+bh, 1, 0, bw, bottom[:], 0, 0)
		splitSide(vertex, flat, w, ch.h, own, x, y, 0, 1, bh, left[:], -1, 0)
		splitSide(vertex, flat, w, ch.h, own, x+bw, y, 0, 1, bh, right[:], 0, 0)
		changed := false
		for k := 0; k <= bw && !changed; k++ {
			changed = top[k] != own*64 || bottom[k] != own*64
		}
		for k := 0; k <= bh && !changed; k++ {
			changed = left[k] != own*64 || right[k] != own*64
		}
		if !changed {
			return
		}
		// Coons patch: side values at pixel centres are means of adjacent
		// lattice points (1/128 units); corners are 1/64.
		W, H := int64(2*bw), int64(2*bh)
		c0, c1, c2, c3 := int64(top[0]), int64(top[bw]), int64(bottom[0]), int64(bottom[bw])
		den := W * H * 128
		// For dyadic block sizes the reciprocal is an exact binary power.
		// Preserve division at clipped edges with non-dyadic dimensions.
		invDen := 0.0
		if den&(den-1) == 0 {
			invDen = 1 / float64(den)
		}
		// The patch stays within the values of its sides. A Coons patch
		// need not: with a corner far from the sides beside it (a dark
		// junction among hair at the corner of a flat wall) the two sides'
		// departures from their straight lines add up, and a wall of 166
		// rose to 209 there, a light wedge. lo and hi are in num's units
		// (den/64 a 1/64 unit).
		lo, hi := top[0], top[0]
		for k := 0; k <= bw; k++ {
			lo, hi = min(lo, top[k], bottom[k]), max(hi, top[k], bottom[k])
		}
		for k := 0; k <= bh; k++ {
			lo, hi = min(lo, left[k], right[k]), max(hi, left[k], right[k])
		}
		loN, hiN := int64(lo)*W*H*2, int64(hi)*W*H*2
		bump := strength > 0 && bw*bh <= bumpArea
		var pu, pv []float64
		var k float64
		// bumpFix's correction of the bumped luma, its terms by block.
		fix := false
		var fixA0, fixAS, fixB0, fixBS, fixNorm float64
		if bump {
			// The patch's mean, as drawn (within lo and hi).
			var sum int64
			for py := 0; py < bh; py++ {
				V := int64(2*py + 1)
				L := int64(left[py] + left[py+1])
				a := H*W*L - 2*W*((H-V)*c0+V*c2)
				g := H*(int64(right[py]+right[py+1])-L) - 2*((H-V)*(c1-c0)+V*(c3-c2))
				for px := 0; px < bw; px++ {
					U := int64(2*px + 1)
					num := a + U*g + W*((H-V)*int64(top[px]+top[px+1])+V*int64(bottom[px]+bottom[px+1]))
					sum += min(hiN, max(loN, num))
				}
			}
			n := float64(bw * bh)
			delta := (float64(own) - float64(sum)/float64(den)/n) * strength
			if ch == d.bspChans[0] && !d.NoBumpFix && bumpFixClass(bw*bh) <= bumpFixMaxClass {
				// The correction (bumpFixBeta): A0 + AS·S + (B0 + BS·S)·p.
				dl := float64(own) - float64(sum)/float64(den)/n
				pm := float64(own) - dl
				be := &bumpFixBeta[bumpFixClass(bw*bh)]
				fix = true
				fixA0 = float64(be[1]*dl) - float64(be[2]*pm) + be[5]
				fixAS = float64(be[0]*float64(dl*strength)) + float64(be[3]*float64(float64(dl*math.Abs(dl))/32)) - float64(be[4]*pm)
				fixB0, fixBS = be[2], be[4]
				fixNorm = float64(bw*bh) / float64(bumpSideSum[bw]*bumpSideSum[bh])
			}
			if BumpLog != nil && ch == d.bspChans[0] {
				d.logBump(x, y, bw, bh, own, float64(sum)/float64(den)/n, strength, top[:], bottom[:], left[:], right[:], c0, c1, c2, c3, loN, hiN, den)
			}
			// Restore the block's mean with the separable bump, tabulated
			// per side length.
			pu, pv = bumpSide[bw], bumpSide[bh]
			k = delta * n / (bumpSideSum[bw] * bumpSideSum[bh])
		}
		for py := 0; py < bh; py++ {
			V := int64(2*py + 1)
			L, R := int64(left[py]+left[py+1]), int64(right[py]+right[py+1])
			// num = a + U·g + W·((H-V)·T + V·B) along the row.
			a := H*W*L - 2*W*((H-V)*c0+V*c2)
			g := H*(R-L) - 2*((H-V)*(c1-c0)+V*(c3-c2))
			row := ch.rec[(y+py)*w+x : (y+py)*w+x+bw]
			if bump {
				// The bump's products first, each rounded: a product fused
				// into the sum (arm64 does, amd64 does not) would change
				// pixels between platforms. num·invDen is exact (a power
				// of two).
				kv := k * pv[py]
				kvpu := &sc.kvpu
				if fix {
					// The pixel p + bump corrected by cA + cB·p, gathered by
					// column as p·m + ad: ad = bump + A0 + AS·S, m = 1 + B0
					// + BS·S, S = norm·pv·pu (the products rounded apart).
					m := &sc.m
					sv := float64(fixNorm * pv[py])
					aS, bS := float64(fixAS*sv), float64(fixBS*sv)
					for px := range row {
						pp := pu[px]
						kvpu[px] = float64(kv*pp) + fixA0 + float64(aS*pp)
						m[px] = 1 + fixB0 + float64(bS*pp)
					}
					if invDen != 0 {
						for px := range row {
							U := int64(2*px + 1)
							num := min(hiN, max(loN, a+U*g+W*((H-V)*int64(top[px]+top[px+1])+V*int64(bottom[px]+bottom[px+1]))))
							f := float64(float64(num)*invDen*m[px]) + kvpu[px]
							row[px] = byte(max(0, min(255, int(f+0.5))))
						}
						continue
					}
					for px := range row {
						U := int64(2*px + 1)
						num := min(hiN, max(loN, a+U*g+W*((H-V)*int64(top[px]+top[px+1])+V*int64(bottom[px]+bottom[px+1]))))
						f := float64(float64(num)/float64(den)*m[px]) + kvpu[px]
						row[px] = byte(max(0, min(255, int(f+0.5))))
					}
					continue
				}
				for px := range row {
					kvpu[px] = kv * pu[px]
				}
				if invDen != 0 {
					for px := range row {
						U := int64(2*px + 1)
						num := min(hiN, max(loN, a+U*g+W*((H-V)*int64(top[px]+top[px+1])+V*int64(bottom[px]+bottom[px+1]))))
						f := float64(num)*invDen + kvpu[px]
						row[px] = byte(max(0, min(255, int(f+0.5))))
					}
					continue
				}
				for px := range row {
					U := int64(2*px + 1)
					num := min(hiN, max(loN, a+U*g+W*((H-V)*int64(top[px]+top[px+1])+V*int64(bottom[px]+bottom[px+1]))))
					f := float64(num)/float64(den) + kvpu[px]
					row[px] = byte(max(0, min(255, int(f+0.5))))
				}
				continue
			}
			if invDen != 0 {
				// den a power of two and num not negative: a shift.
				sh := uint(bits.TrailingZeros64(uint64(den)))
				for px := range row {
					U := int64(2*px + 1)
					num := min(hiN, max(loN, a+U*g+W*((H-V)*int64(top[px]+top[px+1])+V*int64(bottom[px]+bottom[px+1]))))
					row[px] = byte(min(255, (num+den/2)>>sh))
				}
				continue
			}
			for px := range row {
				U := int64(2*px + 1)
				num := min(hiN, max(loN, a+U*g+W*((H-V)*int64(top[px]+top[px+1])+V*int64(bottom[px]+bottom[px+1]))))
				row[px] = byte(min(255, (num+den/2)/den))
			}
		}
	}
}

// bspChromaCapT, when positive, lets joint chroma keep its prediction only
// within T·(luma+16)/128 chroma units of its value: rate may not drift the
// hue of dark areas, where a chroma unit shows most.
var bspChromaCapT = 12.0

// bspChromaInherit lets a split node of the joint tree code its chroma
// once for all its leaves (a flag per node until chroma is coded).
var bspChromaInherit = true

// bspMaxAspect bounds the ratio of a block's sides (0: any).
var bspMaxAspect = 0

// splitDirs lists the split directions a w x h block may take (false:
// left and right halves, true: top and bottom).
// Read-only candidate lists avoid allocating at each searched tree node.
var splitDirChoices = [3][]bool{{false}, {true}, {false, true}}

// dirs are the split directions of the w x h block that leave no side
// below c.minSide (false: left and right halves, true: top and bottom);
// none when the block is a leaf of the least size.
func (c *bspCoder) dirs(w, h int) []bool {
	d := splitDirs(w, h)
	if c.minSide <= 1 {
		return d
	}
	lr, tb := w/2 >= c.minSide, h/2 >= c.minSide
	switch {
	case len(d) == 2 && lr && tb:
		return d
	case len(d) == 2 && lr, len(d) == 1 && !d[0] && lr:
		return splitDirChoices[0]
	case len(d) == 2 && tb, len(d) == 1 && d[0] && tb:
		return splitDirChoices[1]
	}
	return nil
}

// ternOK reports whether the 1:2:1 split of w x h in direction dir is
// allowed: its quarters keep at least c.minSide.
func (c *bspCoder) ternOK(w, h int, dir bool) bool {
	dim := w
	if dir {
		dim = h
	}
	return ternaryAllowed(w, h, dir) && (c.minSide <= 1 || dim/4 >= c.minSide)
}

func splitDirs(w, h int) []bool {
	def := splitDirChoices[0]
	if w < h {
		def = splitDirChoices[1]
	}
	if !(bspSplitDir && w == h || bspSplitDirAll && w > 1 && h > 1) {
		return def
	}
	if bspMaxAspect == 0 {
		return splitDirChoices[2]
	}
	horizontal := max(w/2, h) <= bspMaxAspect*min(w/2, h)
	vertical := max(w, h/2) <= bspMaxAspect*min(w, h/2)
	if horizontal && vertical {
		return splitDirChoices[2]
	}
	if horizontal {
		return splitDirChoices[0]
	}
	if vertical {
		return splitDirChoices[1]
	}
	return def
}

// nodeChroma codes the chroma of a split node's subtree into c.inh.
func (c *bspCoder) nodeChroma(x, y, w, h, depth, index int) error {
	k := min(depth, bspSplitDepths-1) * 2
	for n, j := range c.joint {
		jl := &j.ch.lv
		jp := c.leafPredict(j.ch, x, y, w, h, j.lastIdx)
		jw := 0
		if c.sc.e != nil {
			nd := c.planNode(index)
			jw = int(jl.idx[nd.clevel[n]])
			if bspJointRDQ > 0 && jw != jp && (bspChromaCapT == 0 || float64(absInt(int(jl.lvl[jw])-int(jl.lvl[jp]))) <= bspChromaCapT*float64(int(nd.level)+16)/128) {
				st := blockSplitStats(j.src, j.src, c.ch.w, x, y, w, h)
				nn := int64(w * h)
				sse := func(i int) float64 {
					v := int64(jl.lvl[i])
					return st.sse(v, nn)
				}
				if (sse(jp)-sse(jw))*c.splitT/j.splitT < c.splitT*c.splitRate*bspJointRDQ {
					jw = jp
				}
			}
		}
		ji := jp + c.sc.codeRes(&c.m.hzero[n][k], &c.m.hsign[n][k], &c.m.hmag[n][k], jw-jp, 0, false, -jp, jl.kmax-jp)
		if ji < 0 || ji > jl.kmax {
			return errCtxStream
		}
		c.inh[n] = ji
		j.lastIdx = ji
	}
	return nil
}

// BumpLog, when set, gets every luma block the decoder's mean-restoring
// bump corrects (studying its shape): the block, its own level, the mean of
// its patch as drawn before the bump, the bump's strength and the patch's
// pixels before the bump (row by row; reused) and the luma's level step.
// Set it only with a serial decoder.
var BumpLog func(x, y, w, h, own int, patchMean, strength float64, patch []float64, step int)

// logBump draws the block's patch before the bump into a scratch for BumpLog.
func (d *Decoder) logBump(x, y, bw, bh, own int, patchMean, strength float64, top, bottom, left, right []int, c0, c1, c2, c3, loN, hiN, den int64) {
	W, H := int64(2*bw), int64(2*bh)
	patch := make([]float64, bw*bh)
	for py := 0; py < bh; py++ {
		V := int64(2*py + 1)
		L, R := int64(left[py]+left[py+1]), int64(right[py]+right[py+1])
		a := H*W*L - 2*W*((H-V)*c0+V*c2)
		g := H*(R-L) - 2*((H-V)*(c1-c0)+V*(c3-c2))
		for px := 0; px < bw; px++ {
			U := int64(2*px + 1)
			num := min(hiN, max(loN, a+U*g+W*((H-V)*int64(top[px]+top[px+1])+V*int64(bottom[px]+bottom[px+1]))))
			patch[py*bw+px] = float64(num) / float64(den)
		}
	}
	BumpLog(x, y, bw, bh, own, patchMean, strength, patch, d.bspChans[0].lv.step)
}

// bspBumpOff disables the mean-restoring bump (diagnostics).
var bspBumpOff = false

// bspSideEqual is the largest difference between two blocks whose shared
// side runs through their mean (-1: never). Nearly equal neighbours then
// join at their value instead of a band of their surroundings', which the
// junctions (each the mean of four blocks) would draw between them.
var bspSideEqual = 16

// The mean-restoring bump is sqrt(u(1-u)v(1-v)) at pixel centres. It
// vanishes on the block border, so joins stay smooth, but is flat enough
// that a small block keeps its own value nearly up to its border instead of
// showing a rim of intermediate values (the plain product measured 3% worse
// and drew framed squares). It is separable: bumpSide[n][i] is sqrt(u(1-u))
// at pixel i of a side of n, bumpSideSum[n] their sum.
var bumpSide, bumpSideSum = func() (t [65][]float64, s [65]float64) {
	for n := 1; n <= 64; n++ {
		t[n] = make([]float64, n)
		for i := range t[n] {
			u := float64(2*i+1) / float64(2*n)
			t[n][i] = math.Sqrt(u * (1 - u))
			s[n] += t[n][i]
		}
	}
	return
}()

// The direction bit has a context by block shape (wide, square, tall);
// the enhanced bump restores the means of blocks up to bspEnhBumpArea
// pixels, at bspBumpMul times its strength.
var (
	bspDirCtx      = true
	bspEnhBumpArea = 1024
	bspBumpMul     = 1.0
)

// blockShape is 0 for wide, 1 for square and 2 for tall blocks.
func blockShape(w, h int) int {
	switch {
	case w > h:
		return 0
	case w == h:
		return 1
	}
	return 2
}

// bspCfL, when positive, predicts joint chroma from luma (as CCLM or
// CfL): the chroma prediction moves by α times the leaf luma's deviation
// from its own prediction, α fitted by least squares on the decoded pixels
// above and to the left, damped by bspCfL per pixel.
var bspCfL = 1.0

func (c *bspCoder) cflPredict(cc *bspChannel, x, y, w, h, base, dy int) int {
	ch := c.ch
	var n, sy, sc, syy, syc float64
	add := func(i int) {
		ci := i
		if cc.sub != 0 {
			ci = cc.at(i%ch.w, i/ch.w)
		}
		yv, cv := float64(ch.rec[i]), float64(cc.rec[ci])
		n++
		sy += yv
		sc += cv
		syy += yv * yv
		syc += yv * cv
	}
	if c.avail(x, y-1) {
		for i := (y-1)*ch.w + x; i < (y-1)*ch.w+x+w; i++ {
			add(i)
		}
	}
	if c.avail(x-1, y) {
		for py := y; py < y+h; py++ {
			add(py*ch.w + x - 1)
		}
	}
	if n < 2 {
		return base
	}
	vy := syy - sy*sy/n
	cov := syc - sy*sc/n
	a := cov / (vy + bspCfL*n)
	a = max(-1, min(1, a))
	v := int(cc.lv.lvl[base]) + int(math.Round(a*float64(dy)))
	return int(cc.lv.near[max(0, min(255, v))])
}

// bspWP, when positive, predicts leaf luma with a self-correcting mix (as
// JPEG XL's weighted predictor): the top mean, the left mean, their planar
// extrapolation and the median, weighted by 1/(bspWP + their errors on the
// leaves above and to the left).
var bspWP = 256.0

var bspWPWeights = makeWPWeights(256)

// makeWPWeights are the mix weights by error e, 1/(base + e²) in fixed point
// (2^24 units): integers, so every platform mixes alike (in floating point
// arm64 fuses the products into the sums and amd64 does not, which changed
// rounded predictions and so the decoded stream).
func makeWPWeights(base float64) *[511]uint64 {
	t := new([511]uint64)
	for i := range t {
		e := float64(i)
		t[i] = uint64(math.Round((1 << 24) / (base + e*e)))
	}
	return t
}

func (c *bspCoder) initWPEdges() {
	if c.wpTop[0] != nil {
		return
	}
	for k := range c.wpTop {
		c.wpTop[k] = make([]uint8, c.ch.w)
		c.wpLeft[k] = make([]uint8, c.y1-c.y0)
	}
	c.wpWeights = bspWPWeights
	if bspWP != 256 {
		c.wpWeights = makeWPWeights(bspWP)
	}
}

// wpPredict returns the mixed prediction (a level index), the four
// predictions in pixel units and whether both edges were available.
func (c *bspCoder) wpPredict(x, y, w, h, fallback int) (int, [4]int, bool) {
	ch := c.ch
	var p [4]int
	if !c.avail(x, y-1) || !c.avail(x-1, y) {
		return fallback, p, false
	}
	c.initWPEdges()
	ts, ls := 0, 0
	for _, v := range ch.rec[(y-1)*ch.w+x : (y-1)*ch.w+x+w] {
		ts += int(v)
	}
	for py := y; py < y+h; py++ {
		ls += int(ch.rec[py*ch.w+x-1])
	}
	t, l := (ts+w/2)/w, (ls+h/2)/h
	g := t + l - int(ch.rec[(y-1)*ch.w+x-1])
	p = [4]int{t, l, max(0, min(255, g)), max(min(t, l), min(max(t, l), g))}
	var sw, sv uint64
	for k := range p {
		e := int(c.wpTop[k][x]) + int(c.wpLeft[k][y-c.y0])
		wt := c.wpWeights[e]
		sw += wt
		sv += wt * uint64(p[k])
	}
	return int(ch.lv.near[min(255, (sv+sw/2)/sw)]), p, true
}

// Traversal advances left-to-right within each row and top-to-bottom within
// each column, even with ternary splits. A later leaf can only read the most
// recently coded boundary error there; interior pixel errors are never read.
func (c *bspCoder) wpRecord(x, y, w, h, v int, p [4]int, ok bool) {
	c.initWPEdges()
	for k := range p {
		e := uint8(0)
		if ok {
			e = uint8(min(255, absInt(v-p[k])))
		}
		top, left := c.wpTop[k][x:x+w], c.wpLeft[k][y-c.y0:y-c.y0+h]
		for i := range top {
			top[i] = e
		}
		for i := range left {
			left[i] = e
		}
	}
}

// bspBumpCoarse strengthens the bump for level steps above 16.
var bspBumpCoarse = 0.25

// bspRangeCode codes leaf corrections knowing their range: zero flag,
// magnitude, then a sign only where both signs are possible.
var bspRangeCode = true

// codeRes codes the correction v in [lo, hi] (lo ≤ 0 ≤ hi), never equal to
// ex when excl.
func (s *symCoder) codeRes(zero, sign *bitModel, mag *uintModel, v, ex int, excl bool, lo, hi int) int {
	if !bspRangeCode {
		if excl {
			return s.signedExcl(zero, sign, mag, v, ex)
		}
		return s.signed(zero, sign, mag, v)
	}
	if excl && ex != 0 {
		// Skip ex: values beyond it move one towards zero.
		if ex > 0 && v > ex {
			v--
		} else if ex < 0 && v < ex {
			v++
		}
		if ex > 0 && ex <= hi {
			hi--
		} else if ex < 0 && ex >= lo {
			lo++
		}
		r := s.signedRange(zero, sign, mag, v, lo, hi, true)
		if ex > 0 && r >= ex {
			r++
		} else if ex < 0 && r <= ex {
			r--
		}
		return r
	}
	return s.signedRange(zero, sign, mag, v, lo, hi, !(excl && ex == 0))
}

// signedRange codes v in [lo, hi]; zeroOK false means v != 0.
func (s *symCoder) signedRange(zero, sign *bitModel, mag *uintModel, v, lo, hi int, zeroOK bool) int {
	if zeroOK {
		if lo == 0 && hi == 0 {
			return 0
		}
		var nz uint32
		if v != 0 {
			nz = 1
		}
		if s.bit(zero, nz) == 0 {
			return 0
		}
	}
	m := int(s.uint(mag, uint32(max(absInt(v), 1)-1))) + 1
	canNeg, canPos := m <= -lo, m <= hi
	neg := canNeg && !canPos
	if canNeg && canPos {
		var b uint32
		if v < 0 {
			b = 1
		}
		neg = s.bit(sign, b) != 0
	}
	if neg {
		return -m
	}
	return m
}

// bspCrCtx codes Cr corrections in contexts of Cb's.
var bspCrCtx = true

// bspCopyDeblock smooths the seams at a video frame's copies (where a
// copy meets another block: the reference moved otherwise, or drawn),
// in the loop: the frame so filtered is the next one's reference
// (experimental switch).
var bspCopyDeblock = true

// deblockCopies smooths ch's seams at copies: across each edge between
// two blocks, at least one a copy, that steps by less than
// max(8, 3 level steps) with the pixels beside it within half that, the
// two pixels at the edge move a quarter of the way toward each other.
func deblockCopies(ch *bspChannel) {
	w, h := ch.w, ch.h
	t := max(8, 3*ch.lv.step)
	rec, id := ch.rec, ch.copyID
	edge := func(a, b, c, d int) {
		p1, p0, q0, q1 := int(rec[a]), int(rec[b]), int(rec[c]), int(rec[d])
		if abs(p0-q0) >= t || abs(p1-p0)*2 >= t || abs(q1-q0)*2 >= t {
			return
		}
		rec[b] = byte((p1 + 2*p0 + q0 + 2) / 4)
		rec[c] = byte((p0 + 2*q0 + q1 + 2) / 4)
	}
	// Two blocks' edge: their ids differ (not both drawn, as ids differ).
	for y := 0; y < h; y++ {
		row := y * w
		r := id[row : row+w]
		for x := 2; x < w-1; x++ {
			if r[x-1] != r[x] {
				edge(row+x-2, row+x-1, row+x, row+x+1)
			}
		}
	}
	for y := 2; y < h-1; y++ {
		up, r := id[(y-1)*w:y*w], id[y*w:(y+1)*w]
		if slices.Equal(up, r) {
			continue // no edge across the row (most rows)
		}
		for x, b := range r {
			if up[x] != b {
				i := y*w + x
				edge(i-2*w, i-w, i, i+w)
			}
		}
	}
}

// The correction of the bumped luma (bumpFix, drawn with the bump in
// drawSplitBlock; Decoder.NoBumpFix leaves it out): the mean-restoring bump
// knows only the block's mean, and the bumped blocks hold a third to a half
// of a picture's squared error. A linear model per block size, with S the
// bump's shape at the pixel and p the patch's value there:
//
//	β0·dl·s·S + β1·dl + β2·(p − pm) + β3·dl·|dl|/32·S + β4·(p − pm)·S + β5
//
// (dl the mean's shortfall, s the bump's strength, pm the patch's mean),
// least squares on half of 24 Kodak and 40 of the user's pictures at
// q10-70, tested on the other half: +0.14 to +0.66 dB luma on all blocks,
// used on blocks of up to 64 pixels only (bumpFixMaxClass). Twelve
// features with the pixels' slopes, the position and the pixels above and
// left gained no more than 0.003 dB.
// bumpFixClass is a block's class by its area.
func bumpFixClass(area int) int {
	switch {
	case area <= 4:
		return 0
	case area <= 16:
		return 1
	case area <= 64:
		return 2
	case area <= 256:
		return 3
	}
	return 4
}

const bumpFixF = 6

// bumpFixMaxClass is the largest block class corrected (up to 64 pixels).
// On larger blocks the correction moved the block toward its own level,
// flattening the patch: at low qualities the smooth leaves showed as flat
// squares (Kodak 23 at q10-30, 4.jpg at q10-30, the calls at q20). Up to 64
// pixels it keeps most of the gain where the blocks are small (RGB, the
// same files, Kodak and 20 photos: q10 +0.04, q30 +0.09, q50 +0.19, q70
// +0.42, q90 +0.60 dB against +0.10, +0.14, +0.22, +0.49, +0.77 on all
// blocks) and looks as smooth as without it at q10-30.
const bumpFixMaxClass = 2

// bumpFixBeta are the correction's coefficients by class (bumpo3,
// 2026-11-20).
var bumpFixBeta = [5][bumpFixF]float64{
	{-0.63907, 0.63664, 0.09609, 0.00192, -0.48297, -0.15560},
	{-0.70303, 0.70834, -0.18718, 0.00314, -0.51992, -0.04208},
	{-0.67597, 0.66664, -0.23413, 0.06363, -0.41298, -0.05492},
	{-0.52898, 0.46610, -0.26819, 0.18265, -0.37863, -0.05556},
	{-0.58278, 0.29332, -0.43666, 0.34994, -0.25427, -0.07339},
}
