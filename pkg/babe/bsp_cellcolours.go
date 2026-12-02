package babe

import (
	"errors"
	"image"
	"math"
	"math/bits"
	"sync"
)

// Our coder of the cells' colours (the block layer's flag 64): the pixels
// of the layer's cells, Y, Cb and Cr together, in the image's raster order,
// coded within a tolerance of the source (0: without loss) in the context
// coder:
//
//   - a backward reference: the next pixels as those a distance back in the
//     cells' pixel stream (the last distance again cheaply), taken when it
//     is long and at least ccHard of its pixels are not the left or the top
//     one;
//   - else the left, top, top-right or top-left colour (each once), then
//     one of the ccRecent most recent colours, each a flag in the context
//     of which neighbours agree;
//   - else a hit in a cache of recent colours by hash;
//   - else the channels exactly, as residuals from the median prediction,
//     chroma in the context of luma's (without loss also of the local
//     activity, R and B by their difference from green, and a cache hit
//     only when cheaper: ccPixel).
//
// A candidate is taken when every channel is within the tolerance of the
// source; a pixel coded outright is exact (residuals quantized as JPEG-LS
// near-lossless lost 4 dB and more: a flat area took its first pixel's
// error whole). Everything is predicted from the pixels as reconstructed,
// so the decoder follows. On screens this codes the cells in about half the bytes of the
// block mode's blocks at the same quality, and with a tolerance beats lowering
// the tree's quality by several dB (docs/BSP1_EXPERIMENTS.md).

const (
	ccCacheBits = 8
	ccRecent    = 8
	ccMinLen    = 8
	ccChain     = 16
	ccHard      = 3
	ccMaxLen    = 1 << 12
	ccHashBits  = 16
	ccProbe     = 64 // how far a backward reference's candidates are compared
)

// ccRunMin is the shortest run above that starts run mode: between letters
// a run's length cost more than a flag a pixel (GB82-SC, by the shortest
// run above 1/8/32/64/256: q30 0.1327/0.1276/0.1233/0.1220/0.1210 bits a
// pixel, the same quality; decoding a 4.3 MP screen at q55 24/-/26/30/41
// ms; without runs 2.9 s).
const ccRunMin = 32

// ccActBuckets is how many contexts of the local activity the residuals of
// the pixels coded outright have (ccActBucket).
const ccActBuckets = 8

type ccModels struct {
	cand   [5][1024]bitModel
	hit    [2]bitModel
	recent [16]bitModel
	idx    [2 << ccCacheBits]bitModel
	z, sg  [3][5 * ccActBuckets]bitModel
	mag    [3][5 * ccActBuckets]uintModel
	lz     [8]bitModel
	rep    [1]bitModel
	dist   uintModel
	ln     uintModel
	run    [2]uintModel
	runEq  [2]bitModel
}

func newCCModels() *ccModels {
	m := &ccModels{}
	for k := range m.cand {
		resetBitModels(m.cand[k][:])
	}
	resetBitModels(m.hit[:])
	resetBitModels(m.recent[:])
	resetBitModels(m.idx[:])
	for k := 0; k < 3; k++ {
		resetBitModels(m.z[k][:])
		resetBitModels(m.sg[k][:])
		for j := range m.mag[k] {
			resetBitModels(m.mag[k][j][:])
		}
	}
	resetBitModels(m.lz[:])
	resetBitModels(m.rep[:])
	resetBitModels(m.dist[:])
	resetBitModels(m.ln[:])
	for k := range m.run {
		resetBitModels(m.run[k][:])
	}
	resetBitModels(m.runEq[:])
	return m
}

func ccKey(c [3]byte) uint32 { return uint32(c[0])<<16 | uint32(c[1])<<8 | uint32(c[2]) }

func ccColour(k uint32) [3]byte { return [3]byte{byte(k >> 16), byte(k >> 8), byte(k)} }

func ccHash(k uint32) int { return int(k * 0x1e35a7bd >> (32 - ccCacheBits)) }

var errCellColours = errors.New("bsp: invalid cell colours")

// ccScratch is a band's working arrays, kept between codings (afresh they
// cost page commits of tens of megabytes on large screens).
type ccScratch struct {
	grid       []bool
	pos        []int32
	head, link []int32
	act        []uint8
}

var ccPool sync.Pool

func ccGrow[T any](b []T, n int) []T {
	if cap(b) < n {
		return make([]T, n)
	}
	return b[:n]
}

// ccState is a band's planes and cells (methods, so they inline).
type ccState struct {
	out           [3][]byte
	tgt           [3][]byte // the encoder's source
	n             int
	grid          []bool
	cw, w         int
	yLo, yHi, xHi int
	tol           [3]int
	rgb           bool    // the planes are R, G, B: residuals green first, R and B less G's, mod 256
	actMap        []uint8 // encoder: act of the band's rows, from yLo
	lossless      bool    // the lossless coding of the pixels coded outright (the stream's flag 64: q100)
}

// ccActBucket is the context of a residual by the local activity a (the
// sum of the neighbours' differences), as JPEG-LS's gradients.
func ccActBucket(a int) int {
	switch {
	case a == 0:
		return 0
	case a <= 2:
		return 1
	case a <= 5:
		return 2
	case a <= 10:
		return 3
	case a <= 20:
		return 4
	case a <= 40:
		return 5
	case a <= 80:
		return 6
	}
	return 7
}

// in reports whether (x, y) is a cell pixel of the band.
func (c *ccState) in(x, y int) bool {
	return x >= 0 && y >= c.yLo && x < c.xHi && y < c.yHi && c.grid[(y>>3)*c.cw+x>>3]
}

// get is the colour at offset o as reconstructed.
func (c *ccState) get(o int) [3]byte {
	if c.n == 3 {
		return [3]byte{c.out[0][o], c.out[1][o], c.out[2][o]}
	}
	return [3]byte{c.out[0][o]}
}

// tc is the source's colour at offset o (encoder).
func (c *ccState) tc(o int) [3]byte {
	if c.n == 3 {
		return [3]byte{c.tgt[0][o], c.tgt[1][o], c.tgt[2][o]}
	}
	return [3]byte{c.tgt[0][o]}
}

// easy reports whether the source at offset o is within the tolerance of
// its left or top neighbour's (encoder).
func (c *ccState) easy(o int) bool {
	x, y := o%c.w, o/c.w
	t := c.tc(o)
	return c.in(x-1, y) && c.nearAt(c.tc(o-1), t, o) || c.in(x, y-1) && c.nearAt(c.tc(o-c.w), t, o)
}

// act is the source's largest range over the 3x3 pixels about offset o
// (every channel, at most 254), worked out once a pixel when first asked
// (the band's map holds it plus one; 0: not yet).
func (c *ccState) act(o int) int {
	i := o - c.yLo*c.w
	if v := c.actMap[i]; v != 0 {
		return int(v) - 1
	}
	x, y := o%c.w, o/c.w
	x0, x1 := max(0, x-1), min(c.w-1, x+1)
	y0, y1 := max(0, y-1), min(len(c.tgt[0])/c.w-1, y+1)
	r := 0
	for k := 0; k < c.n; k++ {
		lo, hi := byte(255), byte(0)
		p := c.tgt[k]
		for yy := y0; yy <= y1; yy++ {
			for _, v := range p[yy*c.w+x0 : yy*c.w+x1+1] {
				lo, hi = min(lo, v), max(hi, v)
			}
		}
		r = max(r, int(hi-lo))
	}
	r = min(r, 254)
	c.actMap[i] = uint8(r + 1)
	return r
}

// nearAt is near with the tolerance at the source's offset o: at most the
// source's local range there, so full on edges (antialiased letters snap
// to a neighbour) and small on gradients, where a full one made steps over
// the whole area (GB82-SC at q99: tolerance 6 0.251 bits a pixel at 53.9
// dB instead of 0.256 at 49.7 for 4 without it, 24 0.192 at 43.4 instead
// of 0.194 at 38.0 for 16; half the range is too strict, twice it the same).
func (c *ccState) nearAt(a, b [3]byte, o int) bool {
	if a == b || c.tol == [3]int{} {
		return a == b
	}
	t := c.act(o)
	for k := 0; k < c.n; k++ {
		tk := min(c.tol[k], t)
		if d := int(a[k]) - int(b[k]); d > tk || -d > tk {
			return false
		}
	}
	return true
}

// ccTol is a pixel's tolerance, a channel each (nearAt's), once known.
type ccTol struct {
	t   [3]int
	set bool
}

// dist is a's squared error from the source b at offset o when within the
// tolerance there (nearAt), else -1; tk holds the tolerance once worked out.
func (c *ccState) dist(a, b [3]byte, tk *ccTol, o int) int {
	if a == b {
		return 0
	}
	if c.tol == [3]int{} {
		return -1
	}
	if !tk.set {
		t := c.act(o)
		for k := 0; k < c.n; k++ {
			tk.t[k] = min(c.tol[k], t)
		}
		tk.set = true
	}
	d := 0
	for k := 0; k < c.n; k++ {
		e := int(a[k]) - int(b[k])
		if e > tk.t[k] || -e > tk.t[k] {
			return -1
		}
		d += e * e
	}
	return d
}

// near reports whether a is within the tolerance of b in every channel.
func (c *ccState) near(a, b [3]byte) bool {
	for k := 0; k < c.n; k++ {
		if d := int(a[k]) - int(b[k]); d > c.tol[k] || -d > c.tol[k] {
			return false
		}
	}
	return true
}

// ccCode codes the pixels of the cells of masks: with s.e set it encodes
// tgt (len(out) planes) and draws the reconstruction into out, else it
// decodes into out. tol is each channel's tolerance for the candidates and
// references; pixels coded outright are exact. Only the cell rows cy0
// to cy1 are coded, as if alone (a band: the bands go in parallel).
func ccCode(s *symCoder, masks []uint64, tgt, out [][]byte, w, h int, tol [3]int, rgb, border, lossless, priors bool, cy0, cy1 int) error {
	n := len(out)
	enc := s.e != nil
	cw, ch := ccGridSize(w, h, border)
	ch = min(ch, cy1)
	wholeX, wholeY := w/bspHybridSide, h/bspHybridSide
	tilesX := (w + bspTile - 1) / bspTile
	const cn = bspTile / bspHybridSide
	sc, _ := ccPool.Get().(*ccScratch)
	if sc == nil {
		sc = &ccScratch{}
	}
	defer ccPool.Put(sc)
	sc.grid = ccGrow(sc.grid, cw*ch)
	grid := sc.grid
	clear(grid)
	cells := 0
	for cy := cy0; cy < ch; cy++ {
		for cx := 0; cx < cw; cx++ {
			if cx >= wholeX || cy >= wholeY {
				// A part cell at the border (border: all of them).
				grid[cy*cw+cx] = true
				cells++
				continue
			}
			t := (cy/cn)*tilesX + cx/cn
			if masks[t]>>(cy%cn*cn+cx%cn)&1 != 0 {
				grid[cy*cw+cx] = true
				cells++
			}
		}
	}
	yLo := cy0 * bspHybridSide
	cs := &ccState{n: n, grid: grid, cw: cw, w: w, yLo: yLo, yHi: min(h, ch*bspHybridSide), xHi: min(w, cw*bspHybridSide), tol: tol, rgb: rgb && n == 3, lossless: lossless}
	copy(cs.out[:], out)
	copy(cs.tgt[:], tgt)
	if enc && tol != [3]int{} {
		sc.act = ccGrow(sc.act, (cs.yHi-cs.yLo)*w)
		clear(sc.act)
		cs.actMap = sc.act
	}
	// The cells' pixels in raster order.
	pos := ccGrow(sc.pos, cells*bspHybridSide*bspHybridSide)[:0]
	defer func() { sc.pos = pos }()
	for y := yLo; y < cs.yHi; y++ {
		row := grid[(y>>3)*cw : (y>>3)*cw+cw]
		for cx, on := range row {
			if on {
				for x := cx * bspHybridSide; x < min(w, cx*bspHybridSide+bspHybridSide); x++ {
					pos = append(pos, int32(y*w+x))
				}
			}
		}
	}
	defer func() { labelCurCell = -1 }()
	m := newCCModels()
	if priors {
		m.setPriors()
	}
	if enc && ccTrain != nil {
		defer ccTrain.add(m)
	}
	var cache [1 << ccCacheBits]uint32
	var cacheOK [1 << ccCacheBits]bool
	var recent [ccRecent][3]byte
	nRecent, lastHit := 0, 0
	var prev [3]byte

	// The encoder's search: the source's keys, a hash chain of three keys
	// and how many pixels from the start are hard (neither the left nor
	// the top one, within tol).
	var head, link []int32
	if enc {
		sc.head, sc.link = ccGrow(sc.head, 1<<ccHashBits), ccGrow(sc.link, len(pos))
		head, link = sc.head, sc.link
		for i := range head {
			head[i] = -1
		}
	}
	h3 := func(i int) int {
		v := uint64(ccKey(cs.tc(int(pos[i]))))*0x9E3779B1 ^ uint64(ccKey(cs.tc(int(pos[i+1]))))*0x85EBCA77 ^ uint64(ccKey(cs.tc(int(pos[i+2]))))*0xC2B2AE3D
		return int(v>>13) & (1<<ccHashBits - 1)
	}
	// srcRun is how many pixels from i copy within tol from d back (the
	// copy repeats with period d past i).
	srcRun := func(i, d, limit int) int {
		l := 0
		for i+l < len(pos) && l < limit {
			j := i - d + l%d
			if !cs.nearAt(cs.get(int(pos[j])), cs.tc(int(pos[i+l])), int(pos[i+l])) {
				break
			}
			l++
		}
		return l
	}
	left, dist, wasMatch := 0, 0, 0
	lastRun := 0
	for i := 0; i < len(pos); i++ {
		o := pos[i]
		x, y := int(o)%w, int(o)/w
		if labelCellBits != nil {
			labelCurCell = (y>>3)*((w+7)>>3) + x>>3
		}
		// Run mode: where the left, top and top-left colours agree, how
		// many pixels on along the row are that colour (within tol).
		if left == 0 && cs.in(x-1, y) && cs.in(x, y-1) && cs.in(x-1, y-1) {
			l := cs.get(int(o) - 1)
			// The run above: how far that colour goes in the row above.
			ra, ab, ok := 0, int(o)-w, true
			if l == cs.get(int(o)-w) && l == cs.get(int(o)-w-1) {
				for x+ra < w {
					if ra == 0 || (x+ra)&7 == 0 {
						// Cells change only every 8 pixels.
						ok = cs.in(x+ra, y-1) && cs.in(x+ra, y)
					}
					if !ok || cs.get(ab+ra) != l {
						break
					}
					ra++
				}
			}
			// Only beside a long run above: between letters a length
			// costs more than a flag a pixel.
			if ra >= ccRunMin {
				statsCat = statCCRun
				r := 0
				if enc {
					for i+r < len(pos) && x+r < w && int(pos[i+r]) == int(o)+r && cs.nearAt(cs.tc(int(pos[i+r])), l, int(pos[i+r])) {
						r++
					}
				}
				eq := uint32(0)
				if r == ra {
					eq = 1
				}
				if s.bit(&m.runEq[lastRun], eq) == 1 {
					r = ra
				} else {
					r = int(s.uint(&m.run[lastRun], uint32(r)))
				}
				if r < 0 || x+r > w || i+r > len(pos) || r > 0 && int(pos[i+r-1]) != int(o)+r-1 {
					return errCellColours
				}
				lastRun = min(1, r)
				if r > 0 {
					// The run at once; the loop goes on after it.
					for k := 0; k < n; k++ {
						row := out[k][int(o) : int(o)+r]
						for j := range row {
							row[j] = l[k]
						}
					}
					i += r - 1
					continue
				}
			}
		}
		hard := enc && !cs.easy(int(o))
		h3k := -1 // the hash of the three pixels from i (h3), once
		if hard && i+3 <= len(pos) {
			h3k = h3(i)
		}
		if left == 0 {
			bestL, bestD, rep := 0, 0, false
			// Only from a hard pixel: an easy one costs a flag anyway.
			if hard {
				// Candidates compared over ccProbe pixels, the best then
				// followed to its end; a probe-long match ends the search.
				if dist > 0 && i >= dist {
					if l := srcRun(i, dist, ccProbe); l >= ccMinLen {
						bestL, bestD, rep = l, dist, true
					}
				}
				if i+3 <= len(pos) && bestL < ccProbe {
					j := head[h3k]
					for k := 0; k < ccChain && j >= 0 && bestL < ccProbe; k++ {
						if l := srcRun(i, i-int(j), ccProbe); l > bestL+2 {
							bestL, bestD, rep = l, i-int(j), false
						}
						j = link[j]
					}
				}
				if bestL == ccProbe {
					bestL = srcRun(i, bestD, ccMaxLen)
				}
				if bestL >= ccMinLen {
					hardN := 0
					for k := i; k < i+min(bestL, 512) && hardN < ccHard; k++ {
						if !cs.easy(int(pos[k])) {
							hardN++
						}
					}
					if hardN < ccHard {
						bestL = 0
					}
				} else {
					bestL = 0
				}
			}
			lc := 0
			if cs.in(x-1, y) && cs.in(x, y-1) {
				if cs.get(int(o)-1) == cs.get(int(o)-w) {
					lc = 1
				} else {
					lc = 2
				}
			}
			v := uint32(0)
			if bestL > 0 {
				v = 1
			}
			statsCat = statCCRef
			v = s.bit(&m.lz[wasMatch*4+lc], v)
			wasMatch = int(v)
			if v == 1 {
				r := uint32(0)
				if rep {
					r = 1
				}
				if s.bit(&m.rep[0], r) == 0 {
					d := uint32(bestD - 1)
					d = s.uint(&m.dist, d>>12)<<12 | s.direct(d&4095, 12)
					bestD = int(d) + 1
				} else {
					bestD = dist
				}
				bestL = int(s.uint(&m.ln, uint32(bestL-ccMinLen))) + ccMinLen
				if bestD <= 0 || bestD > i || bestL > ccMaxLen {
					return errCellColours
				}
				left, dist = bestL, bestD
			}
		}
		if h3k >= 0 {
			link[i], head[h3k] = head[h3k], int32(i)
		}
		var c [3]byte
		if enc {
			c = cs.tc(int(o))
		}
		var got [3]byte
		if left > 0 {
			left--
			got = cs.get(int(pos[i-dist]))
		} else {
			got = ccPixel(s, m, cs, c, x, y, w, n, &recent, nRecent, &cache, &cacheOK, &lastHit, prev)
		}
		for k := 0; k < n; k++ {
			out[k][o] = got[k]
		}
		// The cache, the recent colours (moved to the front), prev.
		kk := ccKey(got)
		hk := ccHash(kk)
		cache[hk], cacheOK[hk] = kk, true
		at := nRecent
		for r := 0; r < nRecent; r++ {
			if recent[r] == got {
				at = r
				break
			}
		}
		if at == nRecent && nRecent < ccRecent {
			nRecent++
		}
		at = min(at, ccRecent-1)
		copy(recent[1:at+1], recent[:at])
		recent[0], prev = got, got
	}
	if left != 0 {
		return errCellColours
	}
	return nil
}

// ccPixel codes one pixel c at (x, y) without a backward reference and
// returns it as reconstructed.
func ccPixel(s *symCoder, m *ccModels, cs *ccState, c [3]byte, x, y, w, n int, recent *[ccRecent][3]byte, nRecent int, cache *[1 << ccCacheBits]uint32, cacheOK *[1 << ccCacheBits]bool, lastHit *int, prev [3]byte) [3]byte {
	enc := s.e != nil
	statsCat = statCCCand
	var nb [4][3]byte
	var ok [4]bool
	for k, d := range [4][2]int{{-1, 0}, {0, -1}, {1, -1}, {-1, -1}} {
		if cs.in(x+d[0], y+d[1]) {
			ok[k], nb[k] = true, cs.get((y+d[1])*w+x+d[0])
		}
	}
	ctx := 0
	if ok[0] && ok[1] && nb[0] == nb[1] {
		ctx |= 1
	}
	if ok[1] && ok[2] && nb[1] == nb[2] {
		ctx |= 2
	}
	if ok[0] && ok[3] && nb[0] == nb[3] {
		ctx |= 4
	}
	if ok[1] && ok[3] && nb[1] == nb[3] {
		ctx |= 8
	}
	// Two pixels away: the left one's left, the top one's top, the top-right
	// one's right, the top-left one's left, and above the top-left and the
	// top-right ones (the shapes of letters, as the templates of JBIG2). On
	// screens at low qualities these flags are most of the bytes (55-74% at
	// q22); the first four bits cut GB82-SC by 5-7% at every quality, the
	// last two by 0.5-2.3% more, at about the same time. Snapping each cell to its two commonest colours first
	// (a palette with losses) added only 0.1-0.4 dB for 12-25% more time.
	if ok[0] && cs.in(x-2, y) && cs.get(y*w+x-2) == nb[0] {
		ctx |= 16
	}
	if ok[1] && cs.in(x, y-2) && cs.get((y-2)*w+x) == nb[1] {
		ctx |= 32
	}
	if ok[2] && cs.in(x+2, y-1) && cs.get((y-1)*w+x+2) == nb[2] {
		ctx |= 64
	}
	if ok[3] && cs.in(x-2, y-1) && cs.get((y-1)*w+x-2) == nb[3] {
		ctx |= 128
	}
	if ok[3] && cs.in(x-1, y-2) && cs.get((y-2)*w+x-1) == nb[3] {
		ctx |= 256
	}
	if ok[2] && cs.in(x+1, y-2) && cs.get((y-2)*w+x+1) == nb[2] {
		ctx |= 512
	}
	// The candidates' distance from the source within the tolerance at
	// this pixel (nearAt's; -1 outside it), the tolerance worked out once,
	// when first needed.
	var tk ccTol
	var tried [4][3]byte
	nt := 0
	isTried := func(v [3]byte) bool {
		for _, t := range tried[:nt] {
			if t == v {
				return true
			}
		}
		return false
	}
	// Of the neighbours within the tolerance the one nearest the source,
	// not the first in their order: the letters' strokes kept their
	// tones instead of sliding to an antialiased neighbour's (GB82-SC and
	// a text screenshot: 0 to -14% bytes at the same quality, none more;
	// +1.5% coding time at the same size). A later duplicate is never
	// nearer; an exact one ends the search.
	pick := -1
	if enc {
		best := 1 << 30
		for k := 0; k < 4; k++ {
			if ok[k] {
				if d := cs.dist(nb[k], c, &tk, y*w+x); d >= 0 && d < best {
					best, pick = d, k
					if d == 0 {
						break
					}
				}
			}
		}
	}
	for k := 0; k < 4; k++ {
		if !ok[k] || isTried(nb[k]) {
			continue
		}
		tried[nt] = nb[k]
		nt++
		v := uint32(0)
		if enc && k == pick {
			v = 1
		}
		if s.bit(&m.cand[k][ctx], v) == 1 {
			return nb[k]
		}
	}
	var list [ccRecent][3]byte
	nl := 0
	for r := 0; r < nRecent; r++ {
		if !isTried(recent[r]) {
			list[nl] = recent[r]
			nl++
		}
	}
	if nl > 0 {
		at := -1
		if enc {
			// The first within the tolerance (the nearest instead moved the
			// list's order about: +0.4 to +11% bytes).
			for r := 0; r < nl; r++ {
				if cs.dist(list[r], c, &tk, y*w+x) >= 0 {
					at = r
					break
				}
			}
		}
		v := uint32(0)
		if at >= 0 {
			v = 1
		}
		if s.bit(&m.cand[4][ctx], v) == 1 {
			node := 1
			for b := 2; b >= 0; b-- {
				bit := uint32(max(at, 0)>>b) & 1
				bit = s.bit(&m.recent[node], bit)
				node = node<<1 | int(bit)
			}
			at = node - 8
			if at >= nl {
				at = nl - 1
			}
			return list[at]
		}
	}
	// The pixel coded outright: each channel as its residual from the
	// median prediction (JPEG-LS's), in contexts of the channel and of the
	// first channel's residual; in RGB green first.
	//
	// Lossless (the stream's flag 64: split q100) also in contexts of
	// the local activity, R and B as green as coded plus the
	// median prediction of their difference from green, mod 256 (as the
	// block mode's planes G, B-G and R-G), and a cache hit only when
	// cheaper: lossless 8-48% smaller than the block mode's (23% over
	// Kodak and photos) but 15-30 times slower, kept for lossless only.
	// Otherwise R and B are their own residuals less green's, as before:
	// the new coding made call video 1-2% larger and screens at q99
	// (tolerance 0) 5-7% slower.
	exact := cs.lossless
	order := [3]int{0, 1, 2}
	if cs.rgb {
		order = [3]int{1, 0, 2} // green first
	}
	// val is neighbour j's value of channel k as predicted from: in RGB R's
	// and B's difference from green.
	val := func(j, k int) int {
		if exact && cs.rgb && k != 1 {
			return int(nb[j][k]) - int(nb[j][1])
		}
		return int(nb[j][k])
	}
	// predict is channel k's prediction, g green as coded (RGB).
	predict := func(k, g int) int {
		var p int
		switch {
		case ok[0] && ok[1] && ok[3]:
			l, t, d := val(0, k), val(1, k), val(3, k)
			switch {
			case d >= max(l, t):
				p = min(l, t)
			case d <= min(l, t):
				p = max(l, t)
			default:
				p = l + t - d
			}
		case ok[0]:
			p = val(0, k)
		case ok[1]:
			p = val(1, k)
		default:
			p = int(prev[k])
			if exact && cs.rgb && k != 1 {
				p -= int(prev[1])
			}
		}
		if exact && cs.rgb && k != 1 {
			p += g
		}
		return p
	}
	// ctxOf is the residual's context: the channel's local activity (as
	// JPEG-LS's gradients) and, after the first, the first's residual.
	ctxOf := func(i, k, yz int) int {
		if !exact {
			if i > 0 {
				return (1 + min(1, yz)) * ccActBuckets
			}
			return 0
		}
		a := 0
		switch {
		case ok[0] && ok[1] && ok[3]:
			l, t, d := val(0, k), val(1, k), val(3, k)
			a = absInt(l-d) + absInt(t-d)
			if ok[2] {
				a += absInt(val(2, k) - t)
			}
		case ok[0] && ok[1]:
			a = 2 * absInt(val(0, k)-val(1, k))
		}
		cx := 0
		if i > 0 {
			cx = 1 + min(3, ccActBucket(yz))
		}
		return cx*ccActBuckets + ccActBucket(a)
	}
	residual := func(i, k, p, r0 int) int {
		q := int(c[k]) - p
		if cs.rgb {
			if !exact && i > 0 {
				q -= r0 // less green's residual
			}
			q = int(int8(q)) // exact mod 256
		}
		return q
	}

	hk := 0
	hitV := uint32(0)
	hm := &m.hit[*lastHit]
	if enc {
		kc := ccKey(c)
		hk = ccHash(kc)
		if cacheOK[hk] && cache[hk] == kc {
			hitV = 1
		}
		if hitV == 1 && exact {
			// A hit only when it costs less than the pixel outright (on
			// grey photos the cache catches almost every level, at 8 bits
			// of index each).
			hit := bitCost(hm, 1)
			node := 1
			for b := ccCacheBits - 1; b >= 0; b-- {
				bit := uint32(hk>>b) & 1
				hit += bitCost(&m.idx[node], bit)
				node = node<<1 | int(bit)
			}
			lit := bitCost(hm, 0)
			yz := 0
			for i := 0; i < n; i++ {
				k := order[i]
				cx := ctxOf(i, k, yz)
				q := residual(i, k, predict(k, int(c[1])), 0)
				lit += signedCost(&m.z[i][cx], &m.sg[i][cx], &m.mag[i][cx], q)
				if i == 0 {
					yz = absInt(q)
				}
			}
			if lit < hit {
				hitV = 0
			}
		}
	}
	statsCat = statCCCache
	if s.bit(hm, hitV) == 1 {
		*lastHit = 1
		node := 1
		for b := ccCacheBits - 1; b >= 0; b-- {
			bit := uint32(hk>>b) & 1
			bit = s.bit(&m.idx[node], bit)
			node = node<<1 | int(bit)
		}
		return ccColour(cache[node-1<<ccCacheBits])
	}
	*lastHit = 0
	statsCat = statCCLit
	var o [3]byte
	yz, r0 := 0, 0
	for i := 0; i < n; i++ {
		k := order[i]
		cx := ctxOf(i, k, yz)
		p := predict(k, int(o[1]))
		q := 0
		if enc {
			q = residual(i, k, p, r0)
		}
		q = s.signed(&m.z[i][cx], &m.sg[i][cx], &m.mag[i][cx], q)
		if i == 0 {
			yz, r0 = absInt(q), q
		} else if cs.rgb && !exact {
			q += r0
		}
		o[k] = byte(p + q)
	}
	return o
}

// bitCostTab is -log2 of a bit model's probability (by its top 12 bits) in
// 1/256 bits: the encoder's estimates of what a choice costs.
var bitCostTab = func() [4096]uint16 {
	var t [4096]uint16
	for i := range t {
		t[i] = uint16(math.Round(-256 * math.Log2((float64(i)+0.5)/4096)))
	}
	return t
}()

// bitCost is what coding bit in m costs, in 1/256 bits.
func bitCost(m *bitModel, bit uint32) int {
	p := m.p()
	if bit == 0 {
		p = 65536 - p
	}
	return int(bitCostTab[min(p, 65535)>>4])
}

// uintCost is what coding v in m costs (encodeUint's bits), in 1/256 bits.
func uintCost(m *uintModel, v uint32) int {
	k := uintClass(v)
	c := 0
	for i := 0; i < k; i++ {
		c += bitCost(&m[i], 1)
	}
	if k < uintClasses-1 {
		c += bitCost(&m[k], 0)
	}
	if k < 2 {
		return c
	}
	bits := k - 1
	c += bitCost(&m[uintClasses+2*k], (v>>(bits-1))&1)
	if bits >= 2 {
		c += bitCost(&m[uintClasses+2*k+1], (v>>(bits-2))&1)
		c += 256 * (bits - 2)
	}
	return c
}

// signedCost is what symCoder.signed costs for v, in 1/256 bits.
func signedCost(zero, sign *bitModel, mag *uintModel, v int) int {
	if v == 0 {
		return bitCost(zero, 0)
	}
	c := bitCost(zero, 1)
	if v < 0 {
		c += bitCost(sign, 1)
	} else {
		c += bitCost(sign, 0)
	}
	return c + uintCost(mag, uint32(absInt(v)-1))
}

// encodeCellColours codes the cells of masks of the planes src (drawn into
// recs) with our colour coder, candidates within tolY (luma) and tolC
// (chroma), each 0 to 255, pixels coded outright exact: the block layer
// with flag 64.
func encodeCellColours(masks []uint64, src, recs [][]byte, w, h int, tolY, tolC int, rgb, lossless, parallel bool) []byte {
	// In RGB the part cells along the border are ours too (so lossless is
	// lossless at any size); the tree still codes them, a strip.
	border := rgb
	tol := [3]int{tolY, tolC, tolC}
	if rgb {
		tol = [3]int{tolY, tolY, tolY}
	}
	cellMap := encodeCellFlags(masks, w, h)
	statsCat = statGlyphVal
	priors := ccUsePriors && len(ccPriors) > 0
	nb := ccBands(w, h)
	bands := make([][]byte, nb)
	runParallel(nb, parallel, func(b int) {
		e := newCtxEncoder(nil)
		_, gh := ccGridSize(w, h, border)
		cy0, cy1 := ccBandRows(gh, nb, b)
		_ = ccCode(&symCoder{e: e}, masks, src, recs, w, h, tol, rgb, border, lossless, priors, cy0, cy1)
		bands[b] = e.finishShort()
	})
	// Flags: planes, 16 RGB, 32 the border's part cells, 64 lossless, 128
	// the bands start from the trained models (ccPriors).
	out := []byte{byte(tolY), byte(len(recs) | int(b2u(rgb))<<4 | int(b2u(border))<<5 | int(b2u(lossless))<<6 | int(b2u(priors))<<7), 64, byte(tolC)}
	out = appendUvarintBytes(out, cellMap)
	statPart("cell map", len(cellMap))
	for _, b := range bands {
		out = appendUvarintBytes(out, b)
		statPart("cell colours", len(b))
	}
	return out
}

// ccBands is how many bands an image's cells are coded in, in parallel: one
// a megapixel, at most 16. Each band learns its models afresh: on GB82-SC
// bands of half a megapixel cost 6% of the bytes, of one 3%, of two 1%
// (encoding 47, 59, 82 ms on a 4.3 MP screen).
func ccBands(w, h int) int {
	return max(1, min(16, h/bspHybridSide, w*h>>20))
}

// ccBandRows is band b's cell rows of nb.
func ccBandRows(ch, nb, b int) (int, int) {
	return b * ch / nb, (b + 1) * ch / nb
}

// ccGridSize is the coder's grid of cells: whole cells, or with border the
// part cells along the right and bottom sides too.
func ccGridSize(w, h int, border bool) (int, int) {
	if border {
		return (w + bspHybridSide - 1) / bspHybridSide, (h + bspHybridSide - 1) / bspHybridSide
	}
	return w / bspHybridSide, h / bspHybridSide
}

func appendUvarintBytes(out, b []byte) []byte {
	var buf [10]byte
	k := 0
	v := uint64(len(b))
	for v >= 0x80 {
		buf[k] = byte(v) | 0x80
		v >>= 7
		k++
	}
	buf[k] = byte(v)
	out = append(out, buf[:k+1]...)
	return append(out, b...)
}

// decodeCellColours decodes a block layer with flag 64 into recs and
// returns the cells.
func decodeCellColours(data []byte, recs [][]byte, w, h int, parallel bool, rgbOut *[3][]byte, space byte) ([]uint64, error) {
	if len(data) < 4 {
		return nil, errCellColours
	}
	tol := [3]int{int(data[0]), int(data[3]), int(data[3])}
	rgb, border, lossless, priors := data[1]&16 != 0, data[1]&32 != 0, data[1]&64 != 0, data[1]&128 != 0
	if priors && len(ccPriors) == 0 {
		return nil, errCellColours
	}
	if int(data[1]&15) != len(recs) || lossless && tol != [3]int{} || rgb && (len(recs) != 3 || rgbOut == nil) || border && !rgb {
		return nil, errCellColours
	}
	if rgb {
		tol[1], tol[2] = tol[0], tol[0]
	}
	planes := recs
	if rgb {
		for k := range rgbOut {
			rgbOut[k] = make([]byte, w*h)
		}
		planes = rgbOut[:]
	}
	pos := 4
	next := func() ([]byte, error) {
		var v uint64
		var sh uint
		for {
			if pos >= len(data) || sh > 35 {
				return nil, errCellColours
			}
			b := data[pos]
			pos++
			v |= uint64(b&0x7f) << sh
			if b < 0x80 {
				break
			}
			sh += 7
		}
		if v > uint64(len(data)-pos) {
			return nil, errCellColours
		}
		b := data[pos : pos+int(v)]
		pos += int(v)
		return b, nil
	}
	cm, err := next()
	if err != nil {
		return nil, err
	}
	nb := ccBands(w, h)
	bands := make([][]byte, nb)
	for b := range bands {
		if bands[b], err = next(); err != nil {
			return nil, err
		}
	}
	if pos != len(data) {
		return nil, errCellColours
	}
	masks, err := decodeCellFlags(cm, w, h)
	if err != nil {
		return nil, err
	}
	errs := make([]error, nb)
	runParallel(nb, parallel, func(b int) {
		d := newCtxDecoder(bands[b])
		_, gh := ccGridSize(w, h, border)
		cy0, cy1 := ccBandRows(gh, nb, b)
		if errs[b] = ccCode(&symCoder{d: d}, masks, nil, planes, w, h, tol, rgb, border, lossless, priors, cy0, cy1); errs[b] == nil {
			errs[b] = d.err()
		}
	})
	for _, err := range errs {
		if err != nil {
			return nil, err
		}
	}
	if rgb {
		cellsRGBToYCC(rgbOut[:], recs, masks, w, h, space)
	}
	return masks, nil
}

// cellsRGBToYCC writes the cells' colours of the planes rgb (R, G, B) into
// ycc (Y, Cb, Cr) as the encoder converts its source.
func cellsRGBToYCC(rgb, ycc [][]byte, masks []uint64, w, h int, space byte) {
	tilesX := (w + bspTile - 1) / bspTile
	const n = bspTile / bspHybridSide
	runParallel((len(masks)+tilesX-1)/tilesX, true, func(tr int) {
		cellsRGBToYCCRow(rgb, ycc, masks, w, h, tr, space)
	})
}

func cellsRGBToYCCRow(rgb, ycc [][]byte, masks []uint64, w, h, tr int, space byte) {
	tilesX := (w + bspTile - 1) / bspTile
	const n = bspTile / bspHybridSide
	var buf []byte
	for y := tr * bspTile; y < min(h, (tr+1)*bspTile); y++ {
		j := (y % bspTile) / bspHybridSide
		// Spans of neighbouring cells along the row, at once by the
		// colour kernel.
		x := 0
		for x < w {
			t := tr*tilesX + x/bspTile
			on := masks[t]>>(j*n+(x%bspTile)/bspHybridSide)&1 != 0
			if !on {
				x = (x/bspHybridSide + 1) * bspHybridSide
				continue
			}
			x1 := x
			for x1 < w {
				t1 := tr*tilesX + x1/bspTile
				if masks[t1]>>(j*n+(x1%bspTile)/bspHybridSide)&1 == 0 {
					break
				}
				x1 = min(w, (x1/bspHybridSide+1)*bspHybridSide)
			}
			o0, o1 := y*w+x, y*w+x1
			if cap(buf) < 4*(x1-x) {
				buf = make([]byte, 4*(x1-x))
			}
			b := buf[:4*(x1-x)]
			for i, o := 0, o0; o < o1; i, o = i+4, o+1 {
				b[i], b[i+1], b[i+2], b[i+3] = rgb[0][o], rgb[1][o], rgb[2][o], 255
			}
			if space != bspSpaceYCbCr {
				for i, o := 0, o0; o < o1; i, o = i+4, o+1 {
					ycc[0][o], ycc[1][o], ycc[2][o] = toPlanes(space, b[i], b[i+1], b[i+2])
				}
			} else {
				rgba2ycc(b, ycc[0][o0:o1], ycc[1][o0:o1], ycc[2][o0:o1])
			}
			x = x1
		}
	}
}

// pasteCellRGB writes the cells' exact colours rgb over the RGBA pixels.
func pasteCellRGB(pix []byte, stride int, rgb [3][]byte, masks []uint64, w, h int, border bool) {
	tilesX := (w + bspTile - 1) / bspTile
	runParallel((len(masks)+tilesX-1)/tilesX, true, func(tr int) {
		pasteCellRGBRow(pix, stride, rgb, masks, w, h, tr)
	})
	if !border {
		return
	}
	// The part cells along the right and bottom sides.
	wx, wy := w/bspHybridSide*bspHybridSide, h/bspHybridSide*bspHybridSide
	put := func(x, y int) {
		o := y*w + x
		p := pix[y*stride+x*4 : y*stride+x*4+4 : y*stride+x*4+4]
		p[0], p[1], p[2], p[3] = rgb[0][o], rgb[1][o], rgb[2][o], 255
	}
	for y := 0; y < h; y++ {
		x0 := wx
		if y >= wy {
			x0 = 0
		}
		for x := x0; x < w; x++ {
			put(x, y)
		}
	}
}

func pasteCellRGBRow(pix []byte, stride int, rgb [3][]byte, masks []uint64, w, h, tr int) {
	tilesX := (w + bspTile - 1) / bspTile
	const n = bspTile / bspHybridSide
	for t := tr * tilesX; t < min(len(masks), (tr+1)*tilesX); t++ {
		m := masks[t]
		tx, ty := (t%tilesX)*bspTile, (t/tilesX)*bspTile
		for ; m != 0; m &= m - 1 {
			c := bits.TrailingZeros64(m)
			x, y := tx+(c%n)*bspHybridSide, ty+(c/n)*bspHybridSide
			for yy := y; yy < min(h, y+bspHybridSide); yy++ {
				row := pix[yy*stride:]
				for xx := x; xx < min(w, x+bspHybridSide); xx++ {
					o := yy*w + xx
					p := row[xx*4 : xx*4+4 : xx*4+4]
					p[0], p[1], p[2], p[3] = rgb[0][o], rgb[1][o], rgb[2][o], 255
				}
			}
		}
	}
}

// pasteCellYCC is pasteCellRGB into Y, Cb, Cr planes (w a row): each
// cell pixel's RGB as rgba2ycc turns it.
func pasteCellYCC(y, cb, cr []byte, rgb [3][]byte, masks []uint64, w, h int, border bool) {
	put := func(o int) {
		r, g, b := int32(rgb[0][o]), int32(rgb[1][o]), int32(rgb[2][o])
		y[o] = uint8((77*r + 150*g + 29*b + 128) >> 8)
		cb[o] = uint8(((128*b - 43*r - 85*g + 127) >> 8) + 128)
		cr[o] = uint8(((128*r - 107*g - 21*b + 127) >> 8) + 128)
	}
	tilesX := (w + bspTile - 1) / bspTile
	const n = bspTile / bspHybridSide
	for t, m := range masks {
		tx, ty := (t%tilesX)*bspTile, (t/tilesX)*bspTile
		for ; m != 0; m &= m - 1 {
			c := bits.TrailingZeros64(m)
			x, yy0 := tx+(c%n)*bspHybridSide, ty+(c/n)*bspHybridSide
			for yy := yy0; yy < min(h, yy0+bspHybridSide); yy++ {
				for xx := x; xx < min(w, x+bspHybridSide); xx++ {
					put(yy*w + xx)
				}
			}
		}
	}
	if !border {
		return
	}
	// The part cells along the right and bottom sides.
	wx, wy := w/bspHybridSide*bspHybridSide, h/bspHybridSide*bspHybridSide
	for yy := 0; yy < h; yy++ {
		x0 := wx
		if yy >= wy {
			x0 = 0
		}
		for xx := x0; xx < w; xx++ {
			put(yy*w + xx)
		}
	}
}

// rgbPlanes splits img into its R, G and B planes.
func rgbPlanes(img image.Image, w, h int) [3][]byte {
	var p [3][]byte
	for k := range p {
		p[k] = make([]byte, w*h)
	}
	b := img.Bounds()
	switch src := img.(type) {
	case *image.RGBA:
		parallelRows(true, w, h, func(y0, y1 int) {
			for y := y0; y < y1; y++ {
				row := src.Pix[y*src.Stride : y*src.Stride+4*w]
				for x := 0; x < w; x++ {
					p[0][y*w+x], p[1][y*w+x], p[2][y*w+x] = row[4*x], row[4*x+1], row[4*x+2]
				}
			}
		})
	case *image.NRGBA:
		parallelRows(true, w, h, func(y0, y1 int) {
			for y := y0; y < y1; y++ {
				row := src.Pix[y*src.Stride : y*src.Stride+4*w]
				for x := 0; x < w; x++ {
					p[0][y*w+x], p[1][y*w+x], p[2][y*w+x] = row[4*x], row[4*x+1], row[4*x+2]
				}
			}
		})
	default:
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				r, g, bb, _ := img.At(b.Min.X+x, b.Min.Y+y).RGBA()
				p[0][y*w+x], p[1][y*w+x], p[2][y*w+x] = byte(r>>8), byte(g>>8), byte(bb>>8)
			}
		}
	}
	return p
}

// A 64x64 tile of screen content is coded by our cell colour coder when at
// least screenTileFlat of its cells are flat or screenTileFew of the rest
// hold at most four luma values or a plain ground (cellMap.tiles); other
// tiles (photos in a page, wallpaper) stay with the tree. GB82-SC against
// every tile: -6.2% bytes at -0.08 dB at q99, -3.6% at -0.02 dB at q55;
// stricter rules give the tree too much (0.5/0.3: +15% bytes at -4.1 dB at
// q99), single cells too (8 values: +26% at -4.7 dB). The plain ground
// keeps dense lines of text in a JPEG ours (at q0 the tree drew them as
// blurred letters on grey squares) for +0.4% on GB82-SC.
const (
	screenTileFlat = 0.15
	screenTileFew  = 0.10
)

// allCells marks every whole 8x8 cell of a w x h image.
func allCells(w, h int) []uint64 {
	const s, n = bspHybridSide, bspTile / bspHybridSide
	tilesX, tilesY := (w+bspTile-1)/bspTile, (h+bspTile-1)/bspTile
	masks := make([]uint64, tilesX*tilesY)
	for cy := 0; cy < h/s; cy++ {
		for cx := 0; cx < w/s; cx++ {
			masks[(cy/n)*tilesX+cx/n] |= 1 << (cy%n*n + cx%n)
		}
	}
	return masks
}
