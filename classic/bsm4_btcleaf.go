package classic

import (
	"math"
	"math/bits"
)

// Textured leaves (BTC, experimental; Encoder.BTCLeaves). A textured block
// would need many small smooth leaves; as one leaf it can instead carry a
// two-tone texture, as block truncation coding does, but stored small: a mask
// of cells of 2 x 2 pixels (or, with Encoder.BTCFine, also single pixels),
// at most 256 cells. The leaf is drawn flat at its value plus the mask,
// enlarged bilinearly between cell centres (soft edges) and less its mean:
// up by the mask, down elsewhere, so the leaf keeps its mean. The plan weighs
// this, as drawn, against the plain leaf and splitting; the coder sends a
// flag per leaf of 16 to 1024 pixels and, for a textured one, its cell size,
// contrast and mask.

// bsm4BTCFlagBits is the plan's estimate of the bits of a leaf's flag;
// bsm4BTCExactMin is the least share of
// its bits' cost a texture's gain at cell level must reach to be weighed as
// drawn.
const (
	bsm4BTCMinArea  = 16
	bsm4BTCMaxArea  = 1024
	bsm4BTCFlagBits = 0.15
	bsm4BTCExactMin = 0.8
)

// bsm4BTCFineArea is the greatest leaf the encoder tries one-pixel cells
// on: larger ones gain little for much search.
const bsm4BTCFineArea = 64

// bsm4Tex is the texture of a leaf: a gx x gy mask of cells of side 1<<k,
// row-major from bit 0, and the level difference of its two tones.
type bsm4Tex struct {
	x, y int32
	w, h uint8
	k    uint8
	amp  uint16
	mask texMask
}

// bsm4BTCCells is the most cells of a mask.
const bsm4BTCCells = 256

// texMask holds a mask's bits, row-major from bit 0.
type texMask [bsm4BTCCells / 64]uint64

func (m *texMask) get(t int) uint64 { return m[t>>6] >> (t & 63) & 1 }
func (m *texMask) set(t int)        { m[t>>6] |= 1 << (t & 63) }

// orBits sets the bits of the n-bit word v from bit t on.
func (m *texMask) orBits(t int, v uint64, n int) {
	o := t & 63
	m[t>>6] |= v << o
	if o+n > 64 {
		m[t>>6+1] |= v >> (64 - o)
	}
}

// bsm4BTCCtx2 codes textured leaf masks in the richer contexts (btcMask2).
const bsm4BTCCtx2 = true

// btcStepClass is the class of a level step for btcMask2Init: 1-4, 5-8,
// 9-16, more.
func btcStepClass(step int) int {
	switch {
	case step <= 4:
		return 0
	case step <= 8:
		return 1
	case step <= 16:
		return 2
	}
	return 3
}

// btcMask2Trust is how many observations the trained starting
// probabilities of btcMask2 count as.
const btcMask2Trust = 8

// btcEligible reports whether a w x h leaf may be textured.
func btcEligible(w, h int) bool {
	a := w * h
	return w >= 2 && h >= 2 && a >= bsm4BTCMinArea && a <= bsm4BTCMaxArea
}

// btcGrid is the mask grid of a w x h leaf with cells of side 1<<k, and
// whether it is allowed (4 to 256 cells).
func btcGrid(w, h, k int) (gx, gy int, ok bool) {
	s := 1 << k
	gx, gy = (w+s-1)>>k, (h+s-1)>>k
	return gx, gy, gx*gy >= 4 && gx*gy <= bsm4BTCCells
}

// btcStep is the unit of the half difference for the level step of lv.
func btcStep(step int) int { return max(2, step/2) }

// btcCtx is the size class of a leaf of area a.
func btcCtx(a int) int {
	switch {
	case a <= 64:
		return 0
	case a <= 256:
		return 1
	}
	return 2
}

// btcFit is a leaf's texture: its cell size, mask, contrast in steps and the
// squared error it removes.
type btcFit struct {
	k      int
	mask   texMask
	bits   float64 // the plan's estimate of the mask's bits
	dq     int
	gain   float64
	gainUp float64 // the gain at contrast dq+1
}

// btcCellSum is the sum of luma over (x0, y0)-(x1, y1), from the tile's
// table when sat is set.
func (c *bsm3Coder) btcCellSum(x0, y0, x1, y1 int, sat bool) float64 {
	if sat {
		tab := c.rects
		s := &tab.sat[0]
		i0, i1 := (y0-tab.ty)*65+x0-tab.tx, (y1-tab.ty)*65+x0-tab.tx
		dx := x1 - x0
		return float64(uint32(s[i1+dx][0] - s[i0+dx][0] - s[i1][0] + s[i0][0]))
	}
	W := c.ch.w
	sum := 0
	for y := y0; y < y1; y++ {
		for _, v := range c.src[y*W+x0 : y*W+x1] {
			sum += int(v)
		}
	}
	return float64(sum)
}

// btcFitK fits the texture of cells of side 1<<k to the leaf (x, y, w, h)
// of luma sum total: the mask where the cell means exceed the leaf's, and
// the contrast that best matches them. With r a cell's mean less the leaf's
// and q its bit less the share p of the leaf up, over the pixels Σr·q is
// the sum up less its share of total, Σq² is the count up times 1-p, and a
// texture of amplitude a removes 2a·Σr·q - a²·Σq².
func (c *bsm3Coder) btcFitK(x, y, w, h, k int, total int, sat bool, st float64) (btcFit, bool) {
	gx, gy, ok := btcGrid(w, h, k)
	if !ok {
		return btcFit{}, false
	}
	nn := w * h
	var rows [64]uint64 // the mask by rows, column i at bit i
	ones, sumUp := 0, 0
	if k == 0 {
		// v·nn > total exactly when v > total/nn (integer division):
		// branch-free, as the bits are a texture's (unpredictable).
		W := c.ch.w
		thr := total / nn
		for j := 0; j < h; j++ {
			var r uint64
			for i, v := range c.src[(y+j)*W+x : (y+j)*W+x+w] {
				b := uint64(thr-int(v)) >> 63
				r |= b << i
				ones += int(b)
				sumUp += int(v) & -int(b)
			}
			rows[j] = r
		}
	} else if sat && k == 1 && (x-c.rects.tx)&1 == 0 && (y-c.rects.ty)&1 == 0 {
		// 2x2 cells on the tile's grid: their sums are tabulated (the last
		// row and column of a clipped leaf are part cells, from the table
		// too: cells outside the image hold no pixels).
		tab := c.rects
		i0, j0 := (x-tab.tx)>>1, (y-tab.ty)>>1
		for j := 0; j < gy; j++ {
			ch := min(2, h-2*j)
			var r uint64
			for i, v := range tab.cell2[(j0+j)*32+i0 : (j0+j)*32+i0+gx] {
				cnt := min(2, w-2*i) * ch
				sum := int(v)
				b := uint64(total*cnt-sum*nn) >> 63
				r |= b << i
				ones += cnt & -int(b)
				sumUp += sum & -int(b)
			}
			rows[j] = r
		}
	} else {
		s := 1 << k
		for j := 0; j < gy; j++ {
			y0, y1 := y+j*s, min(y+h, y+(j+1)*s)
			var r uint64
			for i := 0; i < gx; i++ {
				x0, x1 := x+i*s, min(x+w, x+(i+1)*s)
				cnt := (x1 - x0) * (y1 - y0)
				if sum := int(c.btcCellSum(x0, y0, x1, y1, sat)); sum*nn > total*cnt {
					r |= 1 << i
					ones, sumUp = ones+cnt, sumUp+sum
				}
			}
			rows[j] = r
		}
	}
	if ones == 0 || ones == nn {
		return btcFit{}, false
	}
	n := float64(nn)
	srq := float64(sumUp) - float64(ones)*float64(total)/n
	sqq := float64(ones) * (1 - float64(ones)/n)
	dq := int(math.Round(srq / (2 * sqq) / st))
	if dq < 1 {
		return btcFit{}, false
	}
	gainAt := func(dq int) float64 {
		a := 2 * float64(dq) * st
		return 2*a*srq - a*a*sqq
	}
	var mask texMask
	for j, r := range rows[:gy] {
		mask.orBits(j*gx, r, gx)
	}
	return btcFit{k: k, mask: mask, bits: btcRowsBits(rows[:gy], gx), dq: dq, gain: gainAt(dq), gainUp: gainAt(dq + 1)}, true
}

// btcBits is the plan's estimate of the bits of a texture with mask bits mb
// and contrast dq.
func btcBits(mb float64, dq int) float64 {
	return 3 + btcLog2[min(dq, 255)] + mb
}

// The plan's estimates of a mask bit's cost given its left and top bits, as
// the coder's contexts see them: a bit repeating its one known neighbour
// (first row and column) or two agreeing neighbours is cheap; one beside
// disagreeing neighbours costs a bit. Incoherent masks (fine noise) thus cost
// about a bit a cell, coherent ones (edges, strands) much less.
var (
	btcCost1Same, btcCost1Diff = -math.Log2(0.75), -math.Log2(0.25)
	btcCost2Same, btcCost2Diff = -math.Log2(0.85), -math.Log2(0.15)
)

// btcRowsBits estimates the bits of a mask given by rows of gx bits.
func btcRowsBits(rows []uint64, gx int) float64 {
	full := ^uint64(0) >> (64 - gx)
	inner := full &^ 1
	pop := func(v uint64) float64 { return float64(bits.OnesCount64(v)) }
	b := 0.0
	for j, r := range rows {
		d := (r ^ r<<1) & inner // differs from its left neighbour
		if j == 0 {
			b += 1 + pop(inner&^d)*btcCost1Same + pop(d)*btcCost1Diff
			continue
		}
		u := rows[j-1]
		if (r^u)&1 == 0 {
			b += btcCost1Same
		} else {
			b += btcCost1Diff
		}
		agree := ^(r<<1 ^ u) & inner
		b += pop(agree&^d)*btcCost2Same + pop(agree&d)*btcCost2Diff + pop(inner&^agree)
	}
	return b
}

// btcLog2[dq] is 2·log2(dq+1), the plan's bits of contrast dq.
var btcLog2 = func() (t [256]float64) {
	for i := range t {
		t[i] = 2 * math.Log2(float64(i)+1)
	}
	return t
}()

// btcBest is the texture of the leaf (x, y, w, h) of value v of least cost
// (error removed less lam per bit) over the cell sizes, and that cost. sse,
// the leaf's error without a texture, bounds what a texture can remove.
func (c *bsm3Coder) btcBest(x, y, w, h int, v byte, sse, lam float64, sat bool) (btcFit, float64, bool) {
	st := float64(btcStep(c.ch.lv.step))
	total := int(c.btcCellSum(x, y, x+w, y+h, sat))
	var best btcFit
	bestCost := 0.0
	found := false
	for k := 1 - b2i(c.btcFine && w*h <= bsm4BTCFineArea); k <= 1; k++ {
		gx, gy, ok := btcGrid(w, h, k)
		// No mask costs less than about a quarter bit a cell.
		if !ok || sse <= lam*btcBits(0.25*float64(gx*gy), 1) {
			continue
		}
		f, ok := c.btcFitK(x, y, w, h, k, total, sat, st)
		if !ok {
			continue
		}
		n := f.bits
		switch {
		case k == 0:
			// Cells are pixels: the fit's errors are the drawn ones (but
			// for clamping). One contrast step more may pay.
			if f.dq < 255 && f.gainUp-lam*btcBits(n, f.dq+1) > f.gain-lam*btcBits(n, f.dq) {
				f.gain, f.dq = f.gainUp, f.dq+1
			}
		case found && lam*btcBits(n, 1)-1.25*max(f.gain, f.gainUp) >= bestCost:
			// Even a little more than its cell-level gain would not beat
			// the finer texture.
			continue
		case max(f.gain, f.gainUp) > bsm4BTCExactMin*lam*btcBits(n, f.dq):
			// The error of the drawn texture: the enlargement blurs the
			// mask.
			f.dq, f.gain = c.btcBlurFit(x, y, w, h, v, k, f.mask, st)
		default:
			continue
		}
		if cost := lam*btcBits(n, f.dq) - f.gain; cost < 0 && (!found || cost < bestCost) {
			best, bestCost, found = f, cost, true
		}
	}
	return best, bestCost, found
}

// btcBlurFit weighs the mask of cells of side 1<<k enlarged as drawn on the
// flat leaf (x, y, w, h) of value v: the contrast in steps of st that best
// fits it and the squared error it then removes (rounding and clamping
// aside).
func (c *bsm3Coder) btcBlurFit(x, y, w, h int, v byte, k int, mask texMask, st float64) (int, float64) {
	var ax btcAxes
	ax.init(w, h, k, &mask)
	S := int32(ax.S)
	// With A the enlarged mask in 1/S² and r = source - v: ΣA, ΣA², Σr, Σr·A.
	var sa, saa, sr, sra int64
	W := c.ch.w
	for py := 0; py < h; py++ {
		r0, r1, f := ax.pixelRow(py)
		src := c.src[(y+py)*W+x : (y+py)*W+x+w]
		for px, sv := range src {
			a := int64((S-f)*r0[px] + f*r1[px])
			r := int64(int(sv) - int(v))
			sa, saa, sr, sra = sa+a, saa+a*a, sr+r, sra+r*a
		}
	}
	// The texture adds amp·(A - mean A)/S²: the error falls by
	// 2·amp·cov - amp²·var with cov and var over S².
	n := float64(w * h)
	s2 := float64(S) * float64(S)
	cov := (float64(sra) - float64(sr)*float64(sa)/n) / s2
	vr := (float64(saa) - float64(sa)*float64(sa)/n) / (s2 * s2)
	if vr <= 0 || cov <= 0 {
		return 0, 0
	}
	dq := max(1, min(255, int(math.Round(cov/vr/(2*st)))))
	amp := 2 * float64(dq) * st
	return dq, 2*amp*cov - amp*amp*vr
}

// btcLeaf codes the flag of the leaf (x, y, w, h) of value v and, when it
// is textured (want, encoder), its cell size, contrast and mask, and draws
// it; it reports whether the leaf is textured.
func (c *bsm3Coder) btcLeaf(x, y, w, h int, v byte, want bool) (bool, error) {
	statsCat = statTexture
	var f btcFit
	if c.sc.e != nil && want {
		f, _, want = c.btcBest(x, y, w, h, v, math.Inf(1), c.splitT*c.splitRate, false)
	}
	flag := uint32(b2i(want))
	if c.sc.bit(&c.m.btcLeaf[btcCtx(w*h)], flag) == 0 {
		return false, nil
	}
	statsCat = statTexHead
	// The cell side: 1 or 2 pixels.
	k := int(c.sc.bit(&c.m.btcShift[0], uint32(f.k)))
	gx, gy, ok := btcGrid(w, h, k)
	if !ok {
		return false, errCtxStream
	}
	dq := int(c.sc.uint(&c.m.btcD, uint32(max(0, f.dq-1)))) + 1
	if dq > 255 {
		return false, errCtxStream
	}
	statsCat = statTexMask
	var mask texMask
	s := 1 << k
	// out is a cell outside the mask at cell coordinates (i, j): from the
	// coded pixel there, 1 when above the leaf's level, 2 when not coded.
	out := func(i, j int) int {
		px, py := x+i*s, y+j*s
		if !c.avail(px, py) {
			return 2
		}
		return b2i(c.ch.rec[py*c.ch.w+px] > v)
	}
	for j := 0; j < gy; j++ {
		for i := 0; i < gx; i++ {
			t := j*gx + i
			if !bsm4BTCCtx2 {
				left, top := 2, 2
				if i > 0 {
					left = int(mask.get(t - 1))
				}
				if j > 0 {
					top = int(mask.get(t - gx))
				}
				if c.sc.bit(&c.m.btcMask[left*3+top], uint32(f.mask.get(t))) != 0 {
					mask.set(t)
				}
				continue
			}
			at := func(di, dj int) int {
				ii, jj := i+di, j+dj
				if ii >= 0 && jj >= 0 && ii < gx {
					return int(mask.get(jj*gx + ii))
				}
				return out(ii, jj)
			}
			ctx := ((at(-1, 0)*3+at(0, -1))*3+at(-1, -1))*3 + at(1, -1)
			if c.sc.bit(&c.m.btcMask2[k][ctx], uint32(f.mask.get(t))) != 0 {
				mask.set(t)
			}
		}
	}
	// Drawn now, as filled leaves are: the junctions of the neighbours see
	// it, and the decoder's gradients pass the leaf by.
	drawTexture(c.ch.rec, c.ch.w, bsm4Tex{x: int32(x), y: int32(y), w: uint8(w), h: uint8(h), k: uint8(k), amp: uint16(2 * dq * btcStep(c.ch.lv.step)), mask: mask})
	return true, nil
}

// btcAxes holds the bilinear enlargement of a mask along each axis: per
// pixel its first cell and the next cell's weight, in 1/S with S twice the
// cell side, and each cell's total weight over the pixels.
type btcAxes struct {
	S            int
	gx, gy, w, h int
	ax, ay       *btcAxis
	cell         [bsm4BTCCells]uint8
	rj           [2]int       // the cell rows in rows, -1: none
	rows         [2][64]int32 // a cell row enlarged across, in 1/S
}

// All possible axes are independent of the mask and source image. Keep
// them immutable instead of rebuilding the same divisions and weights for
// every candidate leaf. k is 0 or 1 in the stream; larger cell sizes are
// retained for the generic reconstruction helpers.
type btcAxis struct {
	index, frac [64]uint8
	weight      [64]int32
}

var btcGeometry = func() (table [7][65]btcAxis) {
	for k := range table {
		S := 2 << k
		for n := 1; n <= 64; n++ {
			a := &table[k][n]
			g := (n + (1 << k) - 1) >> k
			for p := 0; p < n; p++ {
				u := 2*p + 1 - S/2
				i, f := 0, 0
				if u > 0 {
					i, f = u/S, u%S
				}
				if i >= g-1 {
					i, f = g-1, 0
				}
				a.index[p], a.frac[p] = uint8(i), uint8(f)
				a.weight[i] += int32(S - f)
				if f > 0 {
					a.weight[i+1] += int32(f)
				}
			}
		}
	}
	return
}()

// init prepares the enlargement of mask m of the w x h leaf with cells of
// side 1<<k.
func (a *btcAxes) init(w, h, k int, m *texMask) {
	gx, gy, _ := btcGrid(w, h, k)
	a.S, a.gx, a.gy, a.w, a.h = 2<<k, gx, gy, w, h
	a.ax, a.ay = &btcGeometry[k][w], &btcGeometry[k][h]
	for t := 0; t < gx*gy; t++ {
		a.cell[t] = uint8(m.get(t))
	}
	a.rj = [2]int{-1, -1}
}

// sum is the sum of the enlarged mask over the leaf, in 1/S².
func (a *btcAxes) sum() int {
	s := 0
	for j := 0; j < a.gy; j++ {
		for i := 0; i < a.gx; i++ {
			if a.cell[j*a.gx+i] != 0 {
				s += int(a.ax.weight[i]) * int(a.ay.weight[j])
			}
		}
	}
	return s
}

// row returns cell row j enlarged across the leaf.
func (a *btcAxes) row(j int) *[64]int32 {
	for b := range a.rj {
		if a.rj[b] == j {
			return &a.rows[b]
		}
	}
	// Replace the row not in use by the pixel row below.
	b := 0
	if a.rj[0] >= 0 && a.rj[0] > a.rj[1] {
		b = 1
	}
	a.rj[b] = j
	r := &a.rows[b]
	S, gx := int32(a.S), a.gx
	c := a.cell[j*gx : j*gx+gx]
	if S == 2 {
		for px := 0; px < a.w; px++ {
			r[px] = 2 * int32(c[px])
		}
		return r
	}
	if S == 4 {
		r[0] = 4 * int32(c[0])
		px := 1
		for i := 0; i+1 < gx; i++ {
			lo, hi := int32(c[i]), int32(c[i+1])
			r[px], r[px+1] = 3*lo+hi, lo+3*hi
			px += 2
		}
		if px < a.w {
			r[px] = 4 * int32(c[gx-1])
		}
		return r
	}
	for px := 0; px < a.w; px++ {
		i0, g := int(a.ax.index[px]), int32(a.ax.frac[px])
		i1 := min(i0+1, gx-1)
		r[px] = (S-g)*int32(c[i0]) + g*int32(c[i1])
	}
	return r
}

// pixelRow returns the enlarged cell rows around pixel row py and the
// weight of the lower one, in 1/S.
func (a *btcAxes) pixelRow(py int) (r0, r1 *[64]int32, f int32) {
	j0 := int(a.ay.index[py])
	j1 := min(j0+1, a.gy-1)
	r0 = a.row(j0)
	r1 = a.row(j1)
	return r0, r1, int32(a.ay.frac[py])
}

// drawTexture adds texture t around zero to the w-wide plane rec: the mask
// enlarged bilinearly between cell centres (clamped at the sides), less its
// mean, times the level difference. Integer arithmetic keeps the encoder
// and the decoder exact.
func drawTexture(rec []byte, W int, t bsm4Tex) {
	x, y, w, h := int(t.x), int(t.y), int(t.w), int(t.h)
	var ax btcAxes
	ax.init(w, h, int(t.k), &t.mask)
	S := int32(ax.S)
	n := int64(w * h)
	den := n * int64(S*S)
	amp, sum := int64(t.amp), int64(ax.sum())
	for py := 0; py < h; py++ {
		r0, r1, f := ax.pixelRow(py)
		row := rec[(y+py)*W+x : (y+py)*W+x+w]
		for px := range row {
			a := int64((S-f)*r0[px] + f*r1[px])
			num := amp*(a*n-sum) + den/2
			// Rounded to nearest, ties up, for either sign.
			d := num / den
			if num < 0 && num%den != 0 {
				d--
			}
			row[px] = byte(max(0, min(255, int(row[px])+int(d))))
		}
	}
}

// minSideBits codes the least block side.
const minSideBits = 3

// minSideCode is the code of a least block side: 0 none, k for 1<<k (2 to
// 32; others round down).
func minSideCode(side int) uint32 {
	k := uint32(0)
	for k < 5 && 2<<k <= side {
		k++
	}
	return k
}

// minSideOf is the least block side of a code.
func minSideOf(code uint32) int {
	if code == 0 {
		return 0
	}
	return 1 << code
}
