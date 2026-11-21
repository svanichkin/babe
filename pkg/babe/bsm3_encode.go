package babe

import (
	"encoding/binary"
	"math"
	"math/bits"
	"runtime"
	"slices"
	"sync"
)

// Encoder-side search for BSM3: per tile, each node's best leaf is compared
// with splitting it, by squared error plus lambda times estimated bits.

// bsm3Lambda maps quality to lambda: lambda = A * 2^(-q/B).
var bsm3LambdaA, bsm3LambdaB = 1500.0, 8.0

// bsm3Bits estimates the coded size of the decisions, in bits.
var bsm3Bits = struct {
	split, one, flat, two, maskBit, side, grad, empty float64
}{split: 1, one: 3, flat: 3.5, two: 7.5, maskBit: 0.5, side: 1, grad: 5, empty: 1}

// bsm4SmoothLambda scales lambda for the smooth luma layer of layered BSM4.
var bsm4SmoothLambda = 12.0

// bsm3MinContrast is the smallest fg-bg difference of a two-level leaf of
// 8 and larger.
var bsm3MinContrast = 32

type bsm3Params struct {
	step, gstep   int
	lambda        float64
	maxDiff       float64 // error-split luma only
	optimizeSplit bool
	splitRate     float64
	quality       int
}

func bsm3ParamsFor(q int, channel int) bsm3Params {
	ys, cs := quantStepsForQuality(q)
	step := ys
	if channel != 0 {
		step = cs
	}
	return bsm3Params{step: step, gstep: max(1, step/4), lambda: bsm3LambdaA * math.Pow(2, -float64(q)/bsm3LambdaB)}
}

const bsm3Nodes = (1<<(2*bsm3Levels) - 1) / 3 // 5461 nodes in a 64x64 tile

func bsm3NodeIndex(lev, ix, iy int) int { return ((1<<(2*lev))-1)/3 + iy<<lev + ix }

type bsm3Search struct {
	kind  int
	zero  byte // the detail layer's zero level
	plane []byte
	w, h  int
	p     bsm3Params
	split [bsm3Nodes]bool
	leaf  [bsm3Nodes]bsm3Leaf
	block [4096]byte
}

// sse returns the squared error of the rendered block at (x, y), stopping
// early once it exceeds limit.
func (s *bsm3Search) sse(x, y, n int, block []byte, limit float64) float64 {
	var e int64
	lim := int64(math.Min(limit, 1<<62))
	for py := 0; py < n; py++ {
		row := s.plane[(y+py)*s.w+x : (y+py)*s.w+x+n]
		b := block[py*n : py*n+n]
		for i, v := range row {
			d := int64(v) - int64(b[i])
			e += d * d
		}
		if e > lim {
			return math.Inf(1)
		}
	}
	return float64(e)
}

// bestLeaf returns the cheapest leaf for the node and its cost.
func (s *bsm3Search) bestLeaf(x, y, n int) (best bsm3Leaf, bestJ float64) {
	p, lam, B := &s.p, s.p.lambda, &bsm3Bits
	area := n * n
	var sum, sq int64
	lo, hi := byte(255), byte(0)
	for py := 0; py < n; py++ {
		for _, v := range s.plane[(y+py)*s.w+x : (y+py)*s.w+x+n] {
			sum += int64(v)
			sq += int64(v) * int64(v)
			lo, hi = min(lo, v), max(hi, v)
		}
	}
	if n == 1 && s.kind == bsm4Detail {
		d := float64(int(s.plane[y*s.w+x]) - int(s.zero))
		return bsm3Leaf{mode: bsm3Flat, fg: s.zero}, d * d // empty, not coded
	}
	if n == 1 && s.kind != bsm4Chroma {
		v := int64(quantizeLevel(s.plane[y*s.w+x], p.step))
		d := float64(int64(s.plane[y*s.w+x]) - v)
		return bsm3Leaf{mode: bsm3Flat, fg: byte(v)}, d*d + lam*B.one
	}
	flag := B.split
	if (s.kind == bsm4Chroma || s.kind == bsm4Detail) && n <= 2 || n == 1 {
		flag = 0 // no split flag at the smallest leaves
	}
	block := s.block[:area]
	if s.kind == bsm4Detail {
		// An empty detail leaf adds nothing to the smooth layer.
		z := int64(s.zero)
		best = bsm3Leaf{mode: bsm3Flat, fg: s.zero}
		bestJ = float64(sq-2*z*sum+int64(area)*z*z) + lam*(flag+B.empty)
	} else if s.kind == bsm4Glyph {
		// Glyph-only luma: a flat leaf instead of a smooth one.
		q := int64(quantizeLevel(byte((sum+int64(area)/2)/int64(area)), p.step))
		best = bsm3Leaf{mode: bsm3Flat, fg: byte(q)}
		bestJ = float64(sq-2*q*sum+int64(area)*q*q) + lam*(flag+B.flat)
	} else {
		// A smooth leaf from the mesh vertices at its corners.
		best = bsm3Leaf{mode: bsm3Grad}
		for i, v := range [4][2]int{{x, y}, {x + n, y}, {x, y + n}, {x + n, y + n}} {
			best.c[i] = bsm3MeshVertex(s.plane, s.w, s.h, v[0], v[1], p.gstep)
		}
		renderLeaf(n, &best, block)
		bestJ = s.sse(x, y, n, block, math.Inf(1)) + lam*(flag+B.grad)
	}
	if int(hi)-int(lo) <= 1 || s.kind == bsm4Chroma {
		return best, bestJ
	}
	if s.kind == bsm4Detail {
		return s.bestDetailGlyph(x, y, n, best, bestJ, flag)
	}
	// Two levels: split at the mean.
	var fs, fn, bs, bn int64
	for py := 0; py < n; py++ {
		for _, v := range s.plane[(y+py)*s.w+x : (y+py)*s.w+x+n] {
			if int64(v)*int64(area) >= sum {
				fs, fn = fs+int64(v), fn+1
			} else {
				bs, bn = bs+int64(v), bn+1
			}
		}
	}
	if fn > 0 && bn > 0 {
		fg := quantizeLevel(byte((fs+fn/2)/fn), p.step)
		bg := quantizeLevel(byte((bs+bn/2)/bn), p.step)
		// Two levels stand for an edge. A small contrast in a larger leaf is
		// a shallow gradient, which a smooth leaf joins to its neighbours.
		if fg > bg && (n < 8 || int(fg)-int(bg) >= bsm3MinContrast || s.kind == bsm4Glyph || s.kind == bsm4Detail) {
			mid := int(fg) + int(bg)
			var mask8 uint64
			cells8 := 0
			for si, side := range bsm3MaskSides(n) {
				f := n / side
				var mb uint64
				for cy := 0; cy < side; cy++ {
					for cx := 0; cx < side; cx++ {
						cs := 0
						for yy := y + cy*f; yy < y+cy*f+f; yy++ {
							for _, v := range s.plane[yy*s.w+x+cx*f : yy*s.w+x+cx*f+f] {
								cs += int(v)
							}
						}
						mb <<= 1
						if 2*cs >= mid*f*f {
							mb |= 1
						}
					}
				}
				if side == min(n, 8) {
					mask8, cells8 = mb, side
				}
				if mb == 0 || side < 8 && mb == 1<<(side*side)-1 || side == 8 && mb == ^uint64(0) {
					continue
				}
				l := bsm3Leaf{mode: bsm3Mask, side: uint8(side), fg: fg, bg: bg, bits: mb}
				bitsJ := lam * (flag + B.two + B.side*float64(min(si+1, len(bsm3MaskSides(n))-1)) + B.maskBit*float64(side*side))
				if bitsJ >= bestJ {
					continue
				}
				renderLeaf(n, &l, block)
				if e := s.sse(x, y, n, block, bestJ-bitsJ); e+bitsJ < bestJ {
					best, bestJ = l, e+bitsJ
				}
			}
			if n >= 4 && cells8 > 0 {
				if l, j, ok := s.bestLine(x, y, n, fg, bg, mask8, cells8, flag, bestJ); ok {
					best, bestJ = l, j
				}
			}
		}
	}
	return best, bestJ
}

// bestLine tries lines near the two places where the cells x cells mask's
// border changes value; candidates are ranked by mask mismatches and the
// best two are rendered.
func (s *bsm3Search) bestLine(x, y, n int, fg, bg byte, mask uint64, cells int, flag, bestJ float64) (bsm3Leaf, float64, bool) {
	bitsJ := s.p.lambda * (flag + bsm3Bits.two + 1 + 2*float64(log2Int(4*n)))
	if bitsJ >= bestJ {
		return bsm3Leaf{}, 0, false
	}
	var cross [64]int
	if borderTransitions(mask, cells, &cross) != 2 {
		return bsm3Leaf{}, 0, false
	}
	top, nTop := bsm3LineCandidates(n, mask, cells, &cross)
	var best bsm3Leaf
	found := false
	block := s.block[:n*n]
	for t := 0; t < nTop; t++ {
		l := bsm3Leaf{mode: bsm3Line, fg: fg, bg: bg, la: uint8(top[t][0]), lb: uint8(top[t][1])}
		renderLeaf(n, &l, block)
		if e := s.sse(x, y, n, block, bestJ-bitsJ); e+bitsJ < bestJ {
			best, bestJ, found = l, e+bitsJ, true
		}
	}
	return best, bestJ, found
}

// node searches the subtree at local level lev and index, returning its cost.
func (s *bsm3Search) node(x, y, lev, ix, iy int) float64 {
	n := bsm3Tile >> lev
	if x >= s.w || y >= s.h {
		return 0
	}
	i := bsm3NodeIndex(lev, ix, iy)
	children := func() float64 {
		var j float64
		for k := 0; k < 4; k++ {
			dx, dy := k&1, k>>1
			j += s.node(x+dx*n/2, y+dy*n/2, lev+1, 2*ix+dx, 2*iy+dy)
		}
		return j
	}
	if x+n > s.w || y+n > s.h {
		return children() // forced split, not coded
	}
	l, j := s.bestLeaf(x, y, n)
	s.leaf[i], s.split[i] = l, false
	if n == 1 || (s.kind == bsm4Chroma || s.kind == bsm4Detail) && n == 2 {
		return j
	}
	// Splitting costs at least its flag and four minimal leaves.
	minChild := bsm3Bits.one
	if n > 2 {
		minChild = bsm3Bits.split + bsm3Bits.flat
	}
	if j <= s.p.lambda*(bsm3Bits.split+4*minChild) {
		return j
	}
	if js := s.p.lambda*bsm3Bits.split + children(); js < j {
		s.split[i] = true
		return js
	}
	return j
}

// emit appends the tile's decisions in coding order.
func (s *bsm3Search) emit(x, y, lev, ix, iy int, out []bsm3Token) []bsm3Token {
	n := bsm3Tile >> lev
	if x >= s.w || y >= s.h {
		return out
	}
	recurse := func() []bsm3Token {
		for k := 0; k < 4; k++ {
			dx, dy := k&1, k>>1
			out = s.emit(x+dx*n/2, y+dy*n/2, lev+1, 2*ix+dx, 2*iy+dy, out)
		}
		return out
	}
	if x+n > s.w || y+n > s.h {
		return recurse()
	}
	i := bsm3NodeIndex(lev, ix, iy)
	if s.split[i] {
		out = append(out, bsm3Token{split: true})
		return recurse()
	}
	return append(out, bsm3Token{leaf: s.leaf[i]})
}

// encodeBSM3 encodes the extracted planes as BSM3.
func (e *Encoder) encodeBSM3(w, h, quality int, color bool, magic string) ([]byte, error) {
	if magic == bsm4Magic && e.Blend {
		defer e.applyBlend(quality)()
		if quality >= 100 {
			// Lossless: our cells take everything; the tree at its top.
			e.lossless = true
			defer func() { e.lossless = false }()
		}
		quality = min(99, blendTreeQ(quality))
	}
	// BSM4 extends the low end of the scale (see bsm4Quality): sq drives
	// the split thresholds, qi the level steps.
	sq := float64(quality)
	if magic == bsm4Magic {
		sq = bsm4Quality(quality)
	}
	qi := int(math.Round(max(0, sq)))
	e.bsm4Hyb = nil
	e.fgOrig = [3][]byte{}
	if magic == bsm4Magic && e.FilmGrain && e.Denoise > 0 {
		// Noise as grain: the grain measured on the source as it was.
		planes := [][]byte{e.yPlane[:w*h], e.cbPlane[:w*h], e.crPlane[:w*h]}
		for k, p := range planes {
			if k > 0 && !color {
				break
			}
			e.fgOrig[k] = slices.Clone(p)
			sm := make([]byte, w*h)
			boxSmoothPar(p, w, h, sm, e.Parallel)
			denoisePlane(p, w, h, e.Denoise*noiseSigma(p, sm), e.Parallel)
		}
	}
	if magic == bsm4Magic && (e.blendCurves || e.blendGrain) && e.isScreen(e.yPlane[:w*h], w, h) {
		// The blend's curves and grain: none on screen content.
		if e.blendCurves {
			e.Curves = 0
		}
		if e.blendGrain {
			e.FilmGrain = false
		}
	}
	var curveSearch *crvPrepared
	var curveDone chan struct{}
	if magic == bsm4Magic && e.Curves > 0 && e.CurveLost <= 0 && e.Parallel {
		curveDone = make(chan struct{})
		go func() {
			var cb, cr []byte
			if color {
				cb, cr = e.cbPlane[:w*h], e.crPlane[:w*h]
			}
			curveSearch = prepareCurves(min(4, e.Curves), e.CurveOuter, e.curveMin, e.curveCalm, e.yPlane[:w*h], cb, cr, w, h)
			c := curveSearch
			c.p.parallel = true
			c.curves = findCurves(&c.p, c.yp, c.cb, c.cr, c.w, c.h)
			close(curveDone)
		}()
		// Source planes cannot be reused while the search is still reading.
		defer func() { <-curveDone }()
	}
	var flags byte
	if color {
		flags |= 1
	}
	if magic == bsm4Magic && e.LumaGlyphsOnly {
		flags |= 2
	} else if magic == bsm4Magic && e.LumaSplit {
		flags |= 8
	} else if magic == bsm4Magic && e.LumaLayers {
		flags |= 4
	}
	if magic == bsm4Magic && e.ChromaSplit && color {
		flags |= 16
	}
	if flags&24 != 0 && !e.LegacySplit {
		flags |= 32
	}
	if e.JointSplit && flags&25 == 25 {
		flags |= 64
	}
	var hsteps [3]int
	for c := 0; c < 3; c++ {
		p := bsm3ParamsFor(qi, c)
		hsteps[c] = p.step
		if bsmKind(magic, flags, c) == bsm4Split {
			hsteps[c] = bsm4SplitStepFor(p.step, c)
		}
	}
	bands := bsm3Bands(w, h)
	// A single BSM4 layer chooses its bands after planning, by its
	// expected size (see bsmCodeLayer).
	autoBands := len(bsmSlots(flags)) == 1 && bsmKind(magic, flags, 0) == bsm4Split && flags&32 != 0 && bsm4ParallelPlan
	var chans [4]*bsm3Channel
	var streams [][]byte
	// A single band codes every layer into one stream, saving the stream
	// ends and lengths that matter in small files.
	var shared *ctxEncoder
	if bands == 1 && !autoBands {
		shared = newCtxEncoder(nil)
	}
	// params returns the parameters of channel slot c.
	params := func(c int) bsm3Params {
		k := c % 3
		p := bsm3ParamsFor(qi, k)
		if bsmKind(magic, flags, c) == bsm4Split {
			p.gstep = bsm4SplitStepFor(p.step, k)
			p.step = p.gstep
			p.lambda = bsm4SplitThresholdF(sq) // the split thresholds
			p.optimizeSplit = flags&32 != 0
			p.quality = quality
			p.splitRate = bsm4SplitRate * math.Pow(2, -max(0, sq-50)/15)
			p.maxDiff = bsm4SplitMaxDiffF(sq)
			if p.optimizeSplit && sq < 10 {
				p.maxDiff *= 0.9375 + 0.0625*max(0, sq)/10
			}
			if bsm4SplitK > 0 {
				// The plan's price of a bit follows the per-pixel limit:
				// K·DA², in squared error.
				p.splitRate = bsm4SplitK * p.maxDiff * p.maxDiff * math.Pow(2, -max(0, sq-50)/15) / p.lambda
			}
			if k > 0 {
				p.lambda *= bsm4SplitChroma
				p.maxDiff *= bsm4SplitChroma
			}
		}
		return p
	}
	var palBytes []byte
	var pals [3]*levelMap
	if magic == bsm4Magic && bsm4Palette && flags&8 != 0 {
		flags |= 128
		use := paletteChans(magic, flags, hsteps)
		planes := [3][]byte{e.yPlane[:w*h], e.cbPlane[:w*h], e.crPlane[:w*h]}
		any := false
		for k := 0; k < 3; k++ {
			if use[k] {
				off := fitPalettePar(planes[k], hsteps[k], e.Parallel)
				m := newPaletteMap(hsteps[k], off)
				pals[k] = &m
				palBytes = append(palBytes, packPalette(off)...)
				any = true
			}
		}
		if !any {
			flags &^= 128
		}
	}
	for _, c := range bsmSlots(flags) {
		k := c % 3
		p := params(c)
		chans[c] = newBSM3Channel(w, h, p.step, p.gstep, e.bsm3Chans[c])
		e.bsm3Chans[c] = chans[c]
		e.setRef(chans[c], c, w, h)
		if c < 3 && pals[c] != nil {
			chans[c].lv = *pals[c]
		}
		plane := [][]byte{e.yPlane, e.cbPlane, e.crPlane}[k][:w*h]
		switch {
		case c == 0 && flags&4 != 0:
			p.lambda *= bsm4SmoothLambda
		case c == 3:
			// The detail layer codes what the smooth layer left.
			smooth, z := chans[0].rec, int(chans[3].zero)
			e.bsm4Detail = grow(e.bsm4Detail, w*h)
			for i, v := range plane {
				e.bsm4Detail[i] = byte(max(0, min(255, int(v)-int(smooth[i])+z)))
			}
			plane = e.bsm4Detail
		}
		var joint []*bsm4Joint
		if c == 0 && flags&64 != 0 {
			// Joint chroma: Cb and Cr are coded in the luma tree.
			for k := 1; k <= 2; k++ {
				pk := params(k)
				chans[k] = newBSM3Channel(w, h, pk.step, pk.gstep, e.bsm3Chans[k])
				e.bsm3Chans[k] = chans[k]
				e.setRef(chans[k], k, w, h)
				if pals[k] != nil {
					chans[k].lv = *pals[k]
				}
				src := [][]byte{e.cbPlane, e.crPlane}[k-1][:w*h]
				e.bsm4Smooth[k] = grow(e.bsm4Smooth[k], w*h)
				smooth := e.bsm4Smooth[k][:w*h]
				boxSmoothPar(src, w, h, smooth, e.Parallel)
				joint = append(joint, &bsm4Joint{ch: chans[k], src: src, smooth: smooth, splitT: pk.lambda, splitD: pk.maxDiff})
			}
		}
		e.bsm3Luma = chans[0]
		layer, nb, err := e.bsmCodeLayer(plane, w, h, bands, autoBands, bsmKind(magic, flags, c), p, chans[c], shared, joint)
		bands = nb
		if err != nil {
			return nil, err
		}
		streams = append(streams, layer...)
	}
	if shared != nil {
		streams = [][]byte{shared.finishShort()}
	}
	if flags&4 != 0 {
		addDetail(chans[0], chans[3], e.Parallel)
	}
	e.bsm3Rec = e.bsm3Rec[:0]
	for _, ch := range chans[:3] {
		if ch != nil {
			e.bsm3Rec = append(e.bsm3Rec, ch)
		}
	}
	// All stream sizes are known. In hybrid mode growing after appending
	// the block layer would copy almost the entire file once more.
	capacity := bsm3HeaderSize + len(palBytes) + 4*len(streams)
	if magic == bsm4Magic {
		capacity += binary.MaxVarintLen64 + len(e.bsm4Hyb)
	}
	for _, stream := range streams {
		capacity += len(stream)
	}
	out := make([]byte, bsm3HeaderSize, capacity)
	copy(out, magic)
	binary.BigEndian.PutUint32(out[4:], uint32(w))
	binary.BigEndian.PutUint32(out[8:], uint32(h))
	out[12] = flags
	for c := 0; c < 3; c++ {
		p := bsm3ParamsFor(qi, c)
		if bsmKind(magic, flags, c) == bsm4Split {
			p.gstep = bsm4SplitStepFor(p.step, c)
		}
		out[13+c], out[16+c] = byte(p.step), byte(p.gstep)
	}
	out[19] = byte(bands)
	out = append(out, palBytes...)
	head := out
	// build completes the file after head with the curves' section crv.
	build := func(crv []byte) []byte {
		out := append([]byte(nil), head...)
		statSection("header", bsm3HeaderSize)
		statSection("palettes", len(palBytes))
		if magic == bsm4Magic {
			// The low bit of the block layer's length: edge curves follow it.
			n0 := len(out)
			out = binary.AppendUvarint(out, uint64(len(e.bsm4Hyb))<<1|uint64(b2i(crv != nil)))
			statSection("lengths", len(out)-n0)
			out = append(out, e.bsm4Hyb...)
			if len(e.bsm4Hyb) > 0 {
				statSection("glyph layer (hybrid)", len(e.bsm4Hyb))
			}
			if crv != nil {
				n0 = len(out)
				out = binary.AppendUvarint(out, uint64(len(crv)))
				statSection("lengths", len(out)-n0)
				out = append(out, crv...)
				statSection("curves", len(crv))
			}
		}
		if bands > 1 {
			for _, s := range streams {
				out = binary.BigEndian.AppendUint32(out, uint32(len(s)))
			}
			statSection("lengths", 4*len(streams))
		}
		for _, s := range streams {
			out = append(out, s...)
			statSection("tree streams", len(s))
		}
		binary.BigEndian.PutUint32(out[20:], bsm3Checksum(out))
		return out
	}
	statsOn0 := statsOn
	if e.Curves > 0 {
		// The first build is decoded only: no statistics.
		statsOn = false
	}
	out = build(nil)
	statsOn = statsOn0
	if magic == bsm4Magic && e.Curves > 0 {
		// The curves' colours are predicted from the planes as coded.
		var cb, cr []byte
		pl := &crvPlanes{y: e.bsm3Rec[0].rec[:w*h]}
		if color {
			cb, cr = e.cbPlane[:w*h], e.crPlane[:w*h]
			pl.cb, pl.cr = e.bsm3Rec[1].rec[:w*h], e.bsm3Rec[2].rec[:w*h]
		}
		var pix []byte
		stride := 0
		if e.CurveLost > 0 {
			// -curvelost keeps the edges the decoded image lost.
			if e.curveDecoder == nil {
				e.curveDecoder = &Decoder{} // decodeBSM3 does not use Zstd
			}
			d := e.curveDecoder
			d.Parallel = e.Parallel
			img, err := d.decodeBSM3(out)
			if err != nil {
				return nil, err
			}
			pix, stride = img.Pix, img.Stride
		}
		if curveDone != nil {
			<-curveDone
		}
		out = build(encodeCurves(min(4, e.Curves), e.CurveOuter, e.CurveLuma, e.curveBudget, e.CurveLost, e.curveMin, e.curveCalm, e.yPlane[:w*h], cb, cr, pix, stride, w, h, pl, curveSearch))
	}
	return out, nil
}

// bsm4BandBytes is the expected stream per band when the encoder chooses
// the bands, bsm4BytesPerNode the bytes per kept plan node it expects
// (0.4-1.2 measured, about 0.6), bsm4MaxBands their most.
const (
	bsm4BandBytes    = 8000.0
	bsm4BytesPerNode = 0.6
	bsm4MaxBands     = 16
)

// bsmCodeLayer chooses the tree of one layer plane, tile by tile, and codes
// it into ch, returning one stream per band.
// With shared (one band only), the layer is coded into shared and no
// streams are returned. With autoBands it chooses the number of bands after
// planning (at least bands); it returns the number used.
func (e *Encoder) bsmCodeLayer(plane []byte, w, h, bands int, autoBands bool, kind int, p bsm3Params, ch *bsm3Channel, shared *ctxEncoder, joint []*bsm4Joint) ([][]byte, int, error) {
	tilesX, tilesY := (w+bsm3Tile-1)/bsm3Tile, (h+bsm3Tile-1)/bsm3Tile
	tokens := make([][]bsm3Token, tilesX*tilesY)
	runParallel(len(tokens), e.Parallel && kind != bsm4Split, func(t int) {
		if kind == bsm4Split {
			return // decided while coding
		}
		tx, ty := t%tilesX, t/tilesX
		s := &bsm3Search{kind: kind, zero: ch.zero, plane: plane, w: w, h: h, p: p}
		s.node(tx*bsm3Tile, ty*bsm3Tile, 0, 0, 0)
		tokens[t] = s.emit(tx*bsm3Tile, ty*bsm3Tile, 0, 0, 0, nil)
	})
	var smooth []byte
	if kind == bsm4Split {
		e.bsm4Smooth[0] = grow(e.bsm4Smooth[0], w*h)
		smooth = e.bsm4Smooth[0][:w*h]
		boxSmoothPar(plane, w, h, smooth, e.Parallel)
	}
	// CurveWeight: the cells on edge curves, where errors weigh more.
	var curveMasks []uint64
	if kind == bsm4Split && ch == e.bsm3Luma && e.CurveWeight > 1 {
		lvl := e.CurveWeightLevel
		if lvl <= 0 || lvl > 4 {
			lvl = 4
		}
		curveMasks = curveCellMasks(lvl, e.CurveOuter, plane, w, h)
	}
	// Hybrid: the noisy cells are coded first, by the block mode itself;
	// the tree pastes them.
	var masks []uint64
	if kind == bsm4Split && ch == e.bsm3Luma && (e.Hybrid || e.CurveCells > 0 || e.TextNN) {
		var m []uint64
		screenTol, screenCC := -1, false
		// The text network marks the cells below blendTop; from there (the
		// block cells on photos, screens up to lossless at q99) our
		// detector does: its cells stop at the letters, so screens top out
		// about 46 dB with it (GB82-SC q93) against 57.
		nq := p.quality
		if e.hybridQ > 0 {
			nq = e.hybridQ
		}
		useNN := e.TextNN && (!e.Blend || nq < blendTop)
		if e.lossless {
			// split q100: every cell ours, exact.
			screenTol, screenCC = 0, true
			m = allCells(w, h)
		} else if labelForce == 1 {
			// Labelling (TextNNCellCosts): every cell ours, the quality's
			// tolerance.
			hq := p.quality
			if e.hybridQ > 0 {
				hq = e.hybridQ
			}
			t := blendScreenTol(hq)
			screenTol, screenCC = t|t<<8, true
			m = allCells(w, h)
		} else if labelForce == 2 {
			// Labelling: no cells.
		} else if useNN {
			var err error
			m, err = e.neuralTextCells(plane, w, h)
			if err != nil {
				return nil, bands, err
			}
			// The network only marks the cells; our cell colour coder codes
			// them within the tolerance of the quality, as it does the
			// screen tiles (-screen=T sets it; without the blend exact).
			screenCC = true
			screenTol = e.ScreenTol - 1
			if screenTol < 0 {
				screenTol = 0
				if e.Blend {
					hq := p.quality
					if e.hybridQ > 0 {
						hq = e.hybridQ
					}
					t := blendScreenTol(hq)
					screenTol = t | t<<8
				}
			}
		} else if e.Hybrid {
			hq := p.quality
			if e.hybridQ > 0 {
				hq = e.hybridQ
			}
			hf := e.hybridHF
			if e.blendScreen && hq >= blendScreenQS && e.isScreen(plane, w, h) {
				// The blend's cells start at blendTop, on screen content at
				// blendScreenQS.
				hf[3] = blendScreenQS
			}
			// Our cell colour coder over all cells: -screen, or the blend's
			// screen content from blendScreenCC on.
			screenTol = e.ScreenTol - 1
			if screenTol < 0 && e.blendScreen && hq >= blendScreenCC && e.isScreen(plane, w, h) {
				t := blendScreenTol(hq)
				screenTol = t | t<<8
			}
			screenCC = screenTol >= 0 && e.isScreen(plane, w, h)
			if screenCC {
				// The screen-like tiles; photo-like ones stay with the tree.
				if screenTol == 0 {
					// Lossless: every cell, photo-like ones too.
					m = allCells(w, h)
				} else {
					if e.Segment {
						m = e.cells(plane, w, h).segment()
					} else {
						m = e.cells(plane, w, h).tiles(screenTileFlat, screenTileFew)
					}
				}
			} else if qs, sp := hf[3], e.HybridShare; sp != 0 && hf[2] > 0 {
				// The share of the cells, t^|P| on the way from QS to q99;
				// P < 0: the calmest cells first.
				if t := (float64(hq) - qs) / max(1, 99-qs); t > 0 {
					m = hybridMasksShare(plane, smooth, w, h, p.lambda, p.maxDiff, math.Pow(min(1, t), math.Abs(sp)), sp < 0, e.Parallel)
				}
			} else if hf := bsm4HybridAt(hq, hf); !math.IsInf(hf, 1) {
				m = hybridMasks(plane, smooth, w, h, p.lambda, p.maxDiff, hf, e.Parallel)
			}
		}
		if e.CurveCells > 0 {
			// The cells the edge curves pass through.
			cm := curveCellMasks(min(4, e.CurveCells), e.CurveOuter, plane, w, h)
			if m == nil {
				m = cm
			} else {
				for i := range m {
					m[i] |= cm[i]
				}
			}
		}
		for _, v := range m {
			if v != 0 {
				masks = m
				break
			}
		}
		if e.CellMapOut != "" && e.srcImg != nil {
			if err := writeCellMapPNG(e.CellMapOut, e.srcImg, e.cells(plane, w, h), masks); err != nil {
				return nil, bands, err
			}
		}
		if masks != nil {
			planes, recs := [][]byte{plane}, [][]byte{nil}
			for _, j := range joint {
				planes, recs = append(planes, j.src), append(recs, nil)
			}
			chs := []*bsm3Channel{ch}
			for _, j := range joint {
				chs = append(chs, j.ch)
			}
			for k, c := range chs {
				recs[k] = c.rec
			}
			if screenCC {
				if len(recs) == 3 && e.srcImg != nil {
					// In RGB, exact: the colour transform's rounding
					// capped Y, Cb, Cr at ~47.9 dB.
					rgb := rgbPlanes(e.srcImg, w, h)
					out := [][]byte{make([]byte, w*h), make([]byte, w*h), make([]byte, w*h)}
					e.bsm4Hyb = encodeCellColours(masks, rgb[:], out, w, h, screenTol&255, screenTol>>8&255, true, e.lossless, e.Parallel)
					cellsRGBToYCC(out, recs, masks, w, h)
				} else {
					e.bsm4Hyb = encodeCellColours(masks, planes, recs, w, h, screenTol&255, screenTol>>8&255, false, e.lossless, e.Parallel)
				}
			} else {
				e.bsm4Hyb = encodeHybridLayer(masks, planes, recs, w, h, p.quality, e.BlockSolidLuma, e.HybridHalfMask, e.HybridFlatChroma, e.HybridCompact, e.HybridCtxSecond, e.HybridBlocks, e.Parallel)
			}
			if e.PalTest {
				reportPalTest(masks, recs, planes, w, h, len(e.bsm4Hyb))
			}
		}
	}
	var fgDone chan struct{}
	if kind == bsm4Split && ch == e.bsm3Luma && e.FilmGrain && bsm4FilmGrain > 0 {
		var csrc, csm [2][]byte
		for k, j := range joint {
			csrc[k], csm[k] = j.src, j.smooth
		}
		// Estimated beside the planning: the bands need it to start.
		fgDone = make(chan struct{})
		go func() {
			if o := e.fgOrig; o[0] != nil {
				// Denoise: measured on the source before the filter.
				sm := func(p []byte) []byte {
					s := make([]byte, w*h)
					boxSmoothPar(p, w, h, s, false)
					return s
				}
				var cs, cm [2][]byte
				for k := range csrc {
					if o[k+1] != nil && csrc[k] != nil {
						cs[k], cm[k] = o[k+1], sm(o[k+1])
					}
				}
				ch.fg = estimateFilmGrain(o[0], sm(o[0]), cs, cm, w, h, e.Parallel)
				ch.fg.all = true
			} else {
				ch.fg = estimateFilmGrain(plane, smooth, csrc, csm, w, h, e.Parallel)
			}
			if e.grainScale > 0 && e.grainScale < 1 {
				scaleGrain(&ch.fg, e.grainScale)
			}
			close(fgDone)
		}()
	}
	// Textured leaves at every quality: each leaf weighs its texture.
	btcOn := e.BTCLeaves && ch == e.bsm3Luma
	var plans []tilePlan
	var mvLists [][][2]int // video: each tile's shifts of the reference
	// ready[t] closes when tile t is planned: with parallel planning the
	// coding below follows the planners instead of waiting for all tiles.
	var ready []chan struct{}
	// The planners' arenas of kept plans, given back when the layer is
	// coded (this defer runs after the planners have ended: wg.Wait).
	var arenas []*planArena
	var arenasMu sync.Mutex
	defer func() { putPlanArenas(arenas) }()
	var wg sync.WaitGroup
	defer wg.Wait()
	if kind == bsm4Split && p.optimizeSplit && bsm4ParallelPlan {
		// Plan every tile concurrently; coding below stays sequential.
		plans = make([]tilePlan, tilesX*tilesY)
		mvLists = make([][][2]int, tilesX*tilesY)
		workers := 1
		if e.Parallel {
			workers = runtime.NumCPU()
			ready = make([]chan struct{}, len(plans))
			for t := range ready {
				ready[t] = make(chan struct{})
			}
		}
		next := make(chan int)
		if !e.Parallel {
			// One planner in this goroutine: the tiles queued up front, no
			// handing over (each hand-over woke a thread: most of a small
			// frame's CPU, as video's).
			next = make(chan int, len(plans))
		}
		work := func() {
			pc := newBSM3Coder(&symCoder{}, ch, 0, h, kind)
			pc.src, pc.smooth, pc.splitT, pc.splitD, pc.splitRate = plane, smooth, p.lambda, p.maxDiff, p.splitRate
			pc.optimizeSplit = true
			pc.ternSide8 = !e.TernaryThin
			pc.dirQ = dirQBucket(p.quality)
			pc.dirLimit, pc.dirMinArea = bsm4DirLimit, bsm4DirMinArea
			pc.btcOn, pc.btcFine = btcOn, e.BTCFine
			pc.curveW, pc.curveMasks = e.CurveWeight, curveMasks
			pc.fast = e.Fast
			pc.smallK = smallSplitKAt(p.quality)
			pc.copyOffMin = copyOffMinAt(p.quality)
			if ch == e.bsm3Luma {
				// As the band flag below (luma only).
				pc.minSide = minSideOf(minSideCode(e.MinSide))
			}
			for _, j := range joint {
				pc.joint = append(pc.joint, j)
			}
			pc.usePlan(getBSM4Plan())
			pc.planArena = getPlanArena()
			arenasMu.Lock()
			arenas = append(arenas, pc.planArena)
			arenasMu.Unlock()
			for t := range next {
				tx, ty := (t%tilesX)*bsm3Tile, (t/tilesX)*bsm3Tile
				pc.splitPlan.cur++
				pc.tileX, pc.tileY = tx, ty
				pc.noisyCells = 0
				if masks != nil {
					pc.noisyCells = masks[t]
				}
				pc.preparePlanStats(tx, ty)
				pc.planSplit(tx, ty, bsm3Tile, bsm3Tile, 0, 0)
				plans[t] = pc.keepPlan(tx, ty)
				if len(pc.planMVs) > 0 {
					mvLists[t] = append([][2]int(nil), pc.planMVs...)
				}
				if ready != nil {
					close(ready[t])
				}
			}
			pc.releasePlan()
			pc.releaseModels()
		}
		if e.Parallel {
			for w := 0; w < workers; w++ {
				wg.Add(1)
				go func() {
					defer wg.Done()
					work()
				}()
			}
		}
		feed := func() {
			if autoBands {
				// Every eighth tile first: the sample the bands are
				// chosen by.
				for t := 0; t < len(plans); t += 8 {
					next <- t
				}
				for t := range plans {
					if t%8 != 0 {
						next <- t
					}
				}
			} else {
				for t := range plans {
					next <- t
				}
			}
			close(next)
		}
		switch {
		case !e.Parallel:
			feed()
			work()
		case ready != nil:
			go feed()
		default:
			feed()
			wg.Wait()
		}
	}
	if fgDone != nil {
		<-fgDone
	}
	if autoBands && plans != nil {
		// Bands parse in parallel but each starts its models afresh (about
		// 100 bytes): one band per bsm4BandBytes of the expected stream,
		// at about bsm4BytesPerNode per kept plan node, and at least the
		// one per half megapixel that filling the leaves wants. Every
		// eighth tile (planned first) stands for the image, so the coding
		// still follows the planners.
		k, nodes := 0, 0
		for t := 0; t < len(plans); t += 8 {
			if ready != nil {
				<-ready[t]
			}
			k, nodes = k+1, nodes+len(plans[t])
		}
		if ready == nil {
			wg.Wait()
		}
		rows := (h + bsm3Tile - 1) / bsm3Tile
		want := int(float64(nodes) * float64(len(plans)) / float64(k) * bsm4BytesPerNode / bsm4BandBytes)
		bands = max(1, min(rows, min(bsm4MaxBands, max(bands, want))))
	}
	streams := make([][]byte, bands)
	errs := make([]error, bands)
	runParallel(bands, e.Parallel, func(b int) {
		r0, r1 := bsm3BandRows(h, bands, b)
		var toks []bsm3Token
		for ty := r0; ty < r1; ty++ {
			for tx := 0; tx < tilesX; tx++ {
				toks = append(toks, tokens[ty*tilesX+tx]...)
			}
		}
		enc := shared
		if enc == nil {
			enc = newCtxEncoder(nil)
		}
		cd := newBSM3Coder(&symCoder{e: enc}, ch, r0*bsm3Tile, min(h, r1*bsm3Tile), kind)
		cd.tokens = toks
		if kind == bsm4Split && ch == e.bsm3Luma {
			applyPrior(cd.m, ch.lv.step)
			if bsm4TrainHook != nil {
				defer bsm4TrainHook(ch.lv.step, cd.m)
			}
		}
		if kind == bsm4Split {
			cd.src, cd.smooth, cd.splitT, cd.splitD = plane, smooth, p.lambda, p.maxDiff
			cd.optimizeSplit = p.optimizeSplit
			cd.ternSide8 = !e.TernaryThin
			cd.dirQ = dirQBucket(p.quality)
			cd.dirLimit, cd.dirMinArea = bsm4DirLimit, bsm4DirMinArea
			cd.splitRate = p.splitRate
			cd.tilePlans, cd.tileMVLists = plans, mvLists
			cd.grainOn = bsm4Grain > 0 && ch == e.bsm3Luma
			for _, j := range joint {
				jc := *j
				jc.lastIdx = jc.ch.lv.kmax / 2
				cd.joint = append(cd.joint, &jc)
			}
		}
		if kind == bsm4Split && ch == e.bsm3Luma {
			// Every band says whether there is grain; the first holds the
			// model.
			cd.fgOn = cd.sc.codeFilmGrainOn(ch.fg.on)
			cd.btcOn = cd.sc.direct(uint32(b2i(btcOn)), 1) != 0
			cd.minSide = minSideOf(cd.sc.direct(minSideCode(e.MinSide), minSideBits))
			cd.noisyMasks = masks
			cd.btcFine = e.BTCFine
			cd.curveW, cd.curveMasks = e.CurveWeight, curveMasks
			cd.fast = e.Fast
			if cd.fgOn && b == 0 {
				g := ch.fg
				cd.sc.codeFilmGrainParams(&g)
			}
		}
		for ty := r0; ty < r1; ty++ {
			for tx := 0; tx < tilesX; tx++ {
				if ready != nil {
					<-ready[ty*tilesX+tx]
				}
				if err := cd.codeTile(tx*bsm3Tile, ty*bsm3Tile); err != nil {
					errs[b] = err
					return
				}
			}
		}
		cd.releasePlan()
		cd.releaseModels()
		if shared == nil {
			streams[b] = enc.finishShort()
		}
	})
	for _, err := range errs {
		if err != nil {
			return nil, 0, err
		}
	}
	if shared != nil {
		return nil, bands, nil
	}
	return streams, bands, nil
}

// setRef gives channel slot c the reference plane of a frame of video
// (Encoder.Ref; the detail layer, slot 3, has none).
func (e *Encoder) setRef(ch *bsm3Channel, c, w, h int) {
	var ref []byte
	if c < 3 && len(e.Ref[c]) >= w*h {
		ref = e.Ref[c]
	}
	ch.startFrame(ref, w*h)
	ch.sourceRef = nil
	if ref != nil && c < 3 && len(e.sourceRef[c]) >= w*h {
		ch.sourceRef = e.sourceRef[c][:w*h]
	}
}

// bsm3MeshVertex is the value of the lattice point (vx, vy): the rounded mean
// of the up to four source pixels around it, quantized to step.
func bsm3MeshVertex(plane []byte, w, h, vx, vy, step int) byte {
	sum, n := 0, 0
	for y := max(0, vy-1); y <= min(h-1, vy); y++ {
		for x := max(0, vx-1); x <= min(w-1, vx); x++ {
			sum += int(plane[y*w+x])
			n++
		}
	}
	return quantizeLevel(byte((sum+n/2)/n), step)
}

// bsm3LineCandidates ranks lines near the two border crossings of a
// cells x cells mask by how many cells they get wrong, choosing each line's
// orientation, and returns the best two point pairs.
func bsm3LineCandidates(n int, mask uint64, cells int, cross *[64]int) ([2][2]int, int) {
	scale := n / cells
	stepK := max(1, scale/2)
	full := uint64(1)<<(cells*cells) - 1
	if cells == 8 {
		full = ^uint64(0)
	}
	type cand struct{ a, b, miss int }
	var top [2]cand
	nTop := 0
	for da := -2; da <= 2; da++ {
		for db := -2; db <= 2; db++ {
			pa := ((cross[0]*scale+da*stepK)%(4*n) + 4*n) % (4 * n)
			pb := ((cross[1]*scale+db*stepK)%(4*n) + 4*n) % (4 * n)
			if !validLine(n, pa, pb) {
				continue
			}
			m := lineMaskCells(n, pa, pb, cells)
			if m == 0 || m == full {
				continue
			}
			c := cand{pa, pb, bits.OnesCount64(m ^ mask)}
			if flip := cells*cells - c.miss; flip < c.miss {
				// Swapping the points inverts the mask except at samples
				// exactly on the line, so check the swapped mask itself.
				m2 := lineMaskCells(n, pb, pa, cells)
				if m2 == 0 || m2 == full {
					continue
				}
				c = cand{pb, pa, bits.OnesCount64(m2 ^ mask)}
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
	var out [2][2]int
	for t := 0; t < nTop; t++ {
		out[t] = [2]int{top[t].a, top[t].b}
	}
	return out, nTop
}

// bsm4DetailMinContrast is the smallest offset, in sample values, of a
// detail glyph of 8 and larger: weaker changes belong to the smooth layer.
var bsm4DetailMinContrast = 24

// bestDetailGlyph tries detail glyphs: a signed offset over the zero where a
// mask or line covers, fitted to the brighter or the darker part of the leaf.
func (s *bsm3Search) bestDetailGlyph(x, y, n int, empty bsm3Leaf, emptyJ, flag float64) (bsm3Leaf, float64) {
	p, lam, B := &s.p, s.p.lambda, &bsm3Bits
	area, step, z := n*n, p.step, int(s.zero)
	var res [4096]int32
	var sum int64
	for py := 0; py < n; py++ {
		for px, v := range s.plane[(y+py)*s.w+x : (y+py)*s.w+x+n] {
			r := int32(v) - int32(z)
			res[py*n+px] = r
			sum += int64(r)
		}
	}
	var fs, fn, bs, bn int64
	for _, r := range res[:area] {
		if int64(r)*int64(area) >= sum {
			fs, fn = fs+int64(r), fn+1
		} else {
			bs, bn = bs+int64(r), bn+1
		}
	}
	if fn == 0 || bn == 0 {
		return empty, emptyJ
	}
	round := func(v, d int64) int {
		if v >= 0 {
			return int((v + d/2) / d)
		}
		return -int((-v + d/2) / d)
	}
	best, bestJ := empty, emptyJ
	block := s.block[:area]
	try := func(l bsm3Leaf, bitsJ float64) {
		if bitsJ >= bestJ {
			return
		}
		detailBlock(n, &l, z, step, block)
		if e := s.sse(x, y, n, block, bestJ-bitsJ); e+bitsJ < bestJ {
			best, bestJ = l, e+bitsJ
		}
	}
	// The detail is the brighter part over a zero darker part, or the
	// darker part over a zero brighter part.
	for _, od := range [2]int{round(fs, fn*int64(step)), round(bs, bn*int64(step))} {
		od = max(-127, min(127, od))
		for od != 0 && absInt(od)*step > 255 {
			od -= od / absInt(od)
		}
		if od == 0 || n >= 8 && absInt(od)*step < bsm4DetailMinContrast {
			continue
		}
		half := od * step // twice the threshold
		var mask8 uint64
		cells8 := 0
		sides := bsm3MaskSides(n)
		for si, side := range sides {
			f := n / side
			var mb uint64
			for cy := 0; cy < side; cy++ {
				for cx := 0; cx < side; cx++ {
					cs := 0
					for yy := cy * f; yy < cy*f+f; yy++ {
						for xx := cx * f; xx < cx*f+f; xx++ {
							cs += int(res[yy*n+xx])
						}
					}
					mb <<= 1
					if od > 0 && 2*cs >= half*f*f || od < 0 && 2*cs <= half*f*f {
						mb |= 1
					}
				}
			}
			if side == min(n, 8) {
				mask8, cells8 = mb, side
			}
			if mb == 0 || side < 8 && mb == 1<<(side*side)-1 || side == 8 && mb == ^uint64(0) {
				continue
			}
			l := bsm3Leaf{mode: bsm3Mask, side: uint8(side), bits: mb, od: int8(od)}
			try(l, lam*(flag+B.two+B.side*float64(min(si+1, len(sides)-1))+B.maskBit*float64(side*side)))
		}
		if n >= 4 && cells8 > 0 {
			var cross [64]int
			if borderTransitions(mask8, cells8, &cross) == 2 {
				top, nTop := bsm3LineCandidates(n, mask8, cells8, &cross)
				for t := 0; t < nTop; t++ {
					l := bsm3Leaf{mode: bsm3Line, la: uint8(top[t][0]), lb: uint8(top[t][1]), od: int8(od)}
					try(l, lam*(flag+B.two+1+2*float64(log2Int(4*n))))
				}
			}
		}
	}
	return best, bestJ
}
