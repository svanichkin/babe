package babe

import (
	"encoding/binary"
	"fmt"
	"image"
	"math/bits"
	"sort"
)

// Babe exp (experimental; the user's idea, 2026-11-22): video as coloured
// shapes. A frame is cut into regions, pixels joined while their colour is
// within the quality's threshold of the region's mean (any shape: hair,
// the background, a cheek); only regions the receiver does not already
// show near enough are sent. A region whose shape and colour the shapes'
// palette holds goes as its index and its move from where it was last; any
// other as its box, its mask and its colour, and the palette takes it on
// both sides (nothing of the palette sent). Regions are drawn largest
// first over the frame shown. The palette starts empty; a shape counts
// its hits (halved every expAlive frames); room is made by the fewest
// hits, the oldest of those (one-off shapes go first); the capacity grows
// when every shape has hits, and the dead go (expPalette.next).
//
// The regions are sought on the frame expScale(q) times smaller (the
// box's mean: the coarser, the larger and fewer); then every pixel of the
// full frame goes to its cell's region, so the shapes, kept and drawn, are
// at full resolution with the pixels of the frame.
//
// A frame: expMagic, the frame's width and height and the region count
// (uvarints), the quality (a byte), then the regions by adaptive binary
// models.

const expMagic = "BX2"

// expEntry is a shape of the palette: its box's size, its mask (raster),
// its colour (Y, Cb, Cr), where it was drawn last and when.
type expEntry struct {
	w, h int
	mask []uint64
	col  [3]byte   // the mean (the coder's, to look up)
	pix  [3][]byte // the pixels inside the mask, raster order
	area int
	x, y int
	used int
	hits uint32 // drawn from the palette (halved every expAlive frames)
}

// expPalette is the shapes' palette, the same on both sides.
type expPalette struct {
	e     []expEntry
	cap   int
	byWH  map[[2]int][]int
	frame int
}

const (
	expSlots  = 256
	expGrow   = 64
	expAlive  = 300  // frames between the hits' halving
	expDead   = 3000 // a shape never hit and unused this long is removed
	expMaxCap = 65536
)

// next starts a frame on both sides alike: every expAlive frames the hits
// halve, the shapes dead (no hit left, unused for expDead frames) go and
// the capacity follows the living (a quarter more).
func (p *expPalette) next() {
	p.init()
	p.frame++
	if p.frame%expAlive != 0 {
		return
	}
	live := p.e[:0]
	for _, e := range p.e {
		e.hits >>= 1
		if e.hits == 0 && p.frame-e.used > expDead {
			continue
		}
		live = append(live, e)
	}
	p.e = live
	p.byWH = map[[2]int][]int{}
	for i, e := range p.e {
		k := [2]int{e.w, e.h}
		p.byWH[k] = append(p.byWH[k], i)
	}
	p.cap = max(expSlots, len(p.e)+len(p.e)/4)
}

func (p *expPalette) init() {
	if p.byWH == nil {
		p.byWH, p.cap = map[[2]int][]int{}, expSlots
	}
}

// add takes a shape on (both sides alike).
func (p *expPalette) add(e expEntry) {
	p.init()
	e.used = p.frame
	// The one to make room: the fewest hits, the oldest of those (the
	// smallest of those instead, tried 2026-11-22: fewer hits, more bytes).
	s := -1
	if len(p.e) >= p.cap {
		s = 0
		for i, x := range p.e {
			if x.hits < p.e[s].hits || x.hits == p.e[s].hits && x.used < p.e[s].used {
				s = i
			}
		}
		// None without hits: all are worth keeping, grow.
		if p.e[s].hits > 0 && p.cap < expMaxCap {
			p.cap = min(expMaxCap, p.cap+expGrow)
		}
	}
	if len(p.e) < p.cap {
		p.e = append(p.e, e)
		k := [2]int{e.w, e.h}
		p.byWH[k] = append(p.byWH[k], len(p.e)-1)
		return
	}
	old := [2]int{p.e[s].w, p.e[s].h}
	list := p.byWH[old]
	for i, j := range list {
		if j == s {
			p.byWH[old] = append(list[:i:i], list[i+1:]...)
			break
		}
	}
	p.e[s] = e
	k := [2]int{e.w, e.h}
	p.byWH[k] = append(p.byWH[k], s)
}

// expRegion is a region of a frame: its box, mask (raster) and colour.
type expRegion struct {
	x, y, w, h, area int
	mask             []uint64
	col              [3]byte
}

func expBit(m []uint64, i int) bool { return m[i>>6]>>(i&63)&1 != 0 }
func expSet(m []uint64, i int)      { m[i>>6] |= 1 << (i & 63) }

// The regions are sought on the frame made smaller (the coarser, the
// larger and fewer they come): expScale times at quality q (1 at q100, 2 at q86-99,
// up to 8 at q0-10). The colour threshold (|dY|+|dCb|+|dCr|) and the share
// of a shape's pixels (percent) that may differ are the same at all q.
const expThreshold = 20

// The tolerances grow as q falls: the mean distance of pixels (|dY|+|dCb|+
// |dCr|) within which a region is left as shown (expSame) or stands for
// the palette's shape (expNear), and the share of the mask (percent)
// that may differ (expMismatch). At q100 almost exact.
func expSame(q int) int     { return 1 + (100-max(0, min(100, q)))*12/100 }
func expNear(q int) int     { return 1 + (100-max(0, min(100, q)))*24/100 }
func expMismatch(q int) int { return 1 + (100-max(0, min(100, q)))*25/100 }

func expScale(q int) int {
	if q >= 100 {
		return 1
	}
	return 2 + (99-max(0, q))/14
}

func colDist(a, b [3]byte) int {
	return absInt(int(a[0])-int(b[0])) + absInt(int(a[1])-int(b[1])) + absInt(int(a[2])-int(b[2]))
}

// wideModel codes a signed number as signedModel does, its tail past 15
// in 16 bits (coordinates up to a frame's size).
type wideModel struct {
	zero, sign bitModel
	unary      [16]bitModel
}

func (s *wideModel) encode(e *ctxEncoder, v int) {
	e.encode(&s.zero, b2u(v == 0))
	if v == 0 {
		return
	}
	e.encode(&s.sign, b2u(v < 0))
	a := absInt(v) - 1
	for i := 0; i < 16; i++ {
		if i == 15 {
			e.encodeDirect(uint32(a-15), 16)
			return
		}
		e.encode(&s.unary[i], b2u(a == i))
		if a == i {
			return
		}
	}
}

func (s *wideModel) decode(d *ctxDecoder) int {
	if d.decode(&s.zero) == 1 {
		return 0
	}
	neg := d.decode(&s.sign) == 1
	a := 15
	for i := 0; i < 15; i++ {
		if d.decode(&s.unary[i]) == 1 {
			a = i
			break
		}
	}
	if a == 15 {
		a = 15 + int(d.decodeDirect(16))
	}
	if neg {
		return -(a + 1)
	}
	return a + 1
}

// expModels are the frame's models.
type expModels struct {
	hit      [2]bitModel
	idx      [17][2]bitModel
	dx, dy   wideModel
	x, y     wideModel
	w, h     wideModel
	mask     [16]bitModel
	moved    [1]bitModel      // a palette shape moved this time
	jlen     [4][256]bitModel // a new shape\'s length (Babe block, JPEG), by byte
	jbyte    [256]bitModel    // its bytes
	pix      [3][3]wideModel  // a channel's difference by the neighbours' spread
	lastHit  int
	prevPos  [2]int
	prevSize [2]int
}

func newExpModels() *expModels {
	m := &expModels{}
	resetBitModels(m.hit[:])
	for i := range m.idx {
		resetBitModels(m.idx[i][:])
	}
	resetBitModels(m.mask[:])
	resetBitModels(m.moved[:])
	resetBitModels(m.jbyte[:])
	for i := range m.jlen {
		resetBitModels(m.jlen[i][:])
	}
	ws := []*wideModel{&m.dx, &m.dy, &m.x, &m.y, &m.w, &m.h}
	for c := range m.pix {
		for k := range m.pix[c] {
			ws = append(ws, &m.pix[c][k])
		}
	}
	for _, s := range ws {
		s.zero, s.sign = bitModel{prob: 1 << 15}, bitModel{prob: 1 << 15}
		resetBitModels(s.unary[:])
	}
	return m
}

// maskCtx is a mask bit's context: its left, up, up-left, up-right.
func maskCtx(m []uint64, w, x, y int) int {
	c := 0
	at := func(xx, yy int) bool { return xx >= 0 && xx < w && yy >= 0 && expBit(m, yy*w+xx) }
	if at(x-1, y) {
		c |= 1
	}
	if at(x, y-1) {
		c |= 2
	}
	if at(x-1, y-1) {
		c |= 4
	}
	if at(x+1, y-1) {
		c |= 8
	}
	return c
}

// ExpEncoder codes frames as Babe exp.
type ExpEncoder struct {
	// The grid the regions are sought on follows the picture: its origin
	// moves by the frame's shift, tracked by points (expTrack).
	prevY  []byte
	ox, oy int
	// Shift is the last frame's shift found (pixels), Tracked the points
	// that found it.
	Shift   [2]int
	Tracked int
	// FixedGrid keeps the grid where it is (to compare).
	FixedGrid bool
	// Codec codes new shapes' pixels (ExpAuto, ExpLossless, ExpJPEG).
	Codec   int
	coders  expCoders
	pal     expPalette
	canvas  [3][]byte // what the receiver shows (Y, Cb, Cr)
	full    [3][]byte // the frame's planes (4:4:4)
	small   [3][]byte // the frame made small, where the regions are sought
	w, h    int
	slabels []int32
	labels  []int32
	// Stats: the last frame's regions sent, as indices, and the palette's size.
	Sent, Hits, Shapes int
}

// ExpDecoder decodes Babe exp.
type ExpDecoder struct {
	coders expCoders
	pal    expPalette
	canvas [3][]byte
	w, h   int
	img    *image.RGBA
	// For the outlines (Outlined): the paint that drew each pixel last and
	// what it was (expOld, expHit, expNew).
	own    expOwner
	serial uint32
	out    *image.RGBA
}

// What drew a pixel last: a shape of a frame before, one from the palette
// this frame, a new one this frame.
const (
	expOld = iota
	expHit
	expNew
)

type expOwner struct {
	id   []uint32
	kind []byte
}

// Encode codes frame at quality q (0-100).
func (v *ExpEncoder) Encode(frame *image.YCbCr, q int) ([]byte, error) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	s := expScale(q)
	if v.w != w || v.h != h {
		v.w, v.h = w, h
		for c := range v.canvas {
			v.canvas[c] = make([]byte, w*h)
			for i := range v.canvas[c] {
				v.canvas[c][i] = 128
			}
			v.full[c] = make([]byte, w*h)
		}
		v.labels = make([]int32, w*h)
	}
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			ci := frame.COffset(frame.Rect.Min.X+x, frame.Rect.Min.Y+y)
			v.full[0][y*w+x] = frame.Y[frame.YOffset(frame.Rect.Min.X+x, frame.Rect.Min.Y+y)]
			v.full[1][y*w+x], v.full[2][y*w+x] = frame.Cb[ci], frame.Cr[ci]
		}
	}
	// The grid follows the picture: its origin moved by the shift the
	// points found since the frame before.
	v.Shift, v.Tracked = [2]int{}, 0
	if len(v.prevY) == w*h && !v.FixedGrid {
		dx, dy, n := expTrack(v.prevY, v.full[0], w, h, 8*s)
		v.Shift, v.Tracked = [2]int{dx, dy}, n
		v.ox, v.oy = v.ox+dx, v.oy+dy
	}
	v.prevY = append(v.prevY[:0], v.full[0]...)
	v.ox, v.oy = ((v.ox%s)+s)%s, ((v.oy%s)+s)%s
	offx, offy := (s-v.ox)%s, (s-v.oy)%s // a pixel's cell: (x+offx)/s
	sw, sh := (w-1+offx)/s+1, (h-1+offy)/s+1
	// The frame s times smaller: each cell its box's mean.
	for c := range v.small {
		if len(v.small[c]) != sw*sh {
			v.small[c] = make([]byte, sw*sh)
		}
	}
	sums := make([][4]int, sw*sh)
	for y := 0; y < h; y++ {
		row := (y + offy) / s * sw
		for x := 0; x < w; x++ {
			c := &sums[row+(x+offx)/s]
			i := y*w + x
			c[0] += int(v.full[0][i])
			c[1] += int(v.full[1][i])
			c[2] += int(v.full[2][i])
			c[3]++
		}
	}
	for k, c := range sums {
		for ch := 0; ch < 3; ch++ {
			v.small[ch][k] = byte((c[ch] + c[3]/2) / c[3])
		}
	}
	v.pal.next()
	t, mis, same, near := expThreshold, expMismatch(q), expSame(q), expNear(q)
	spx := func(i int) [3]byte { return [3]byte{v.small[0][i], v.small[1][i], v.small[2][i]} }
	px := func(i int) [3]byte { return [3]byte{v.full[0][i], v.full[1][i], v.full[2][i]} }
	// The regions sought on the small frame: grown from each cell not
	// taken while the colour stays within t of the region's mean.
	if len(v.slabels) != sw*sh {
		v.slabels = make([]int32, sw*sh)
	}
	for i := range v.slabels {
		v.slabels[i] = -1
	}
	var means [][3]byte
	stack := make([]int, 0, 1024)
	for seed := range v.slabels {
		if v.slabels[seed] >= 0 {
			continue
		}
		id := int32(len(means))
		var sum [3]int
		n := 0
		stack = append(stack[:0], seed)
		v.slabels[seed] = id
		for len(stack) > 0 {
			i := stack[len(stack)-1]
			stack = stack[:len(stack)-1]
			p := spx(i)
			n++
			for c := range sum {
				sum[c] += int(p[c])
			}
			x := i % sw
			mean := [3]byte{byte(sum[0] / n), byte(sum[1] / n), byte(sum[2] / n)}
			for _, j := range [4]int{i - 1, i + 1, i - sw, i + sw} {
				if j < 0 || j >= sw*sh || (j == i-1 && x == 0) || (j == i+1 && x == sw-1) || v.slabels[j] >= 0 {
					continue
				}
				if colDist(spx(j), mean) <= t {
					v.slabels[j] = id
					stack = append(stack, j)
				}
			}
		}
		means = append(means, [3]byte{byte((sum[0] + n/2) / n), byte((sum[1] + n/2) / n), byte((sum[2] + n/2) / n)})
	}
	// Every pixel of the full frame to its cell's region: the shapes are
	// the small frame's regions at full size, their pixels the frame's.
	type acc struct {
		x0, y0, x1, y1, n int
		sum               [3]int
	}
	accs := make([]acc, len(means))
	for k := range accs {
		accs[k] = acc{x0: w, y0: h, x1: -1, y1: -1}
	}
	for y := 0; y < h; y++ {
		cy := (y + offy) / s
		for x := 0; x < w; x++ {
			i := y*w + x
			cx := (x + offx) / s
			l := v.slabels[cy*sw+cx]
			p := px(i)
			v.labels[i] = l
			a := &accs[l]
			a.x0, a.y0, a.x1, a.y1 = min(a.x0, x), min(a.y0, y), max(a.x1, x), max(a.y1, y)
			a.n++
			for c := range p {
				a.sum[c] += int(p[c])
			}
		}
	}
	all := make([]expRegion, len(means))
	for k, a := range accs {
		if a.n == 0 {
			continue
		}
		r := expRegion{x: a.x0, y: a.y0, w: a.x1 - a.x0 + 1, h: a.y1 - a.y0 + 1, area: a.n}
		r.col = [3]byte{byte((a.sum[0] + a.n/2) / a.n), byte((a.sum[1] + a.n/2) / a.n), byte((a.sum[2] + a.n/2) / a.n)}
		r.mask = make([]uint64, (r.w*r.h+63)/64)
		all[k] = r
	}
	changed := make([]int, len(means))
	for i, l := range v.labels {
		r := &all[l]
		x, y := i%w, i/w
		expSet(r.mask, (y-r.y)*r.w+(x-r.x))
		changed[l] += colDist([3]byte{v.canvas[0][i], v.canvas[1][i], v.canvas[2][i]}, px(i))
	}
	var regions []expRegion
	for k, r := range all {
		// Empty, or shown near enough already: not sent.
		if r.area > 0 && changed[k] > same*r.area {
			regions = append(regions, r)
		}
	}
	sort.SliceStable(regions, func(a, b int) bool { return regions[a].area > regions[b].area })
	e := newCtxEncoder(make([]byte, 0, 4096))
	m := newExpModels()
	v.Sent, v.Hits = len(regions), 0
	for _, r := range regions {
		// The palette's nearest shape of the same box: the mean colour
		// within t, at most mis percent of the mask unlike, its pixels
		// within expNear of the frame's where it would be drawn.
		// A shape moves in steps of s pixels (the coarser, the fewer bits).
		best, bestD, bestX, bestY := -1, 0, 0, 0
		for _, j := range v.pal.byWH[[2]int{r.w, r.h}] {
			en := &v.pal.e[j]
			if colDist(en.col, r.col) > t {
				continue
			}
			dm := 0
			for k := range r.mask {
				dm += bits.OnesCount64(r.mask[k] ^ en.mask[k])
			}
			if dm > r.w*r.h*mis/100 {
				continue
			}
			nx := en.x + expSnap(r.x-en.x, s)*s
			ny := en.y + expSnap(r.y-en.y, s)*s
			if nx < 0 || ny < 0 || nx+en.w > w || ny+en.h > h {
				continue
			}
			d, k := 0, 0
			for y := 0; y < en.h; y++ {
				for x := 0; x < en.w; x++ {
					if expBit(en.mask, y*en.w+x) {
						d += colDist([3]byte{en.pix[0][k], en.pix[1][k], en.pix[2][k]}, px((ny+y)*w+nx+x))
						k++
					}
				}
			}
			if d <= near*en.area && (best < 0 || d < bestD) {
				best, bestD, bestX, bestY = j, d, nx, ny
			}
		}
		hit := best >= 0 && len(v.pal.e) > 0
		e.encode(&m.hit[m.lastHit], b2u(hit))
		m.lastHit = int(b2u(hit))
		if hit {
			v.Hits++
			expEncodeIdx(e, m, best, len(v.pal.e))
			en := &v.pal.e[best]
			kx, ky := expSnap(bestX-en.x, s), expSnap(bestY-en.y, s)
			mv := kx != 0 || ky != 0
			e.encode(&m.moved[0], b2u(mv))
			if mv {
				m.dx.encode(e, kx)
				m.dy.encode(e, ky)
			}
			en.x, en.y, en.used = en.x+kx*s, en.y+ky*s, v.pal.frame
			en.hits++
			expPaint(v.canvas, w, h, en.x, en.y, en.w, en.h, en.mask, en.pix)
			continue
		}
		m.x.encode(e, r.x-m.prevPos[0])
		m.y.encode(e, r.y-m.prevPos[1])
		m.w.encode(e, r.w-m.prevSize[0])
		m.h.encode(e, r.h-m.prevSize[1])
		m.prevPos, m.prevSize = [2]int{r.x, r.y}, [2]int{r.w, r.h}
		for y := 0; y < r.h; y++ {
			for x := 0; x < r.w; x++ {
				e.encode(&m.mask[maskCtx(r.mask, r.w, x, y)], b2u(expBit(r.mask, y*r.w+x)))
			}
		}
		var pix [3][]byte
		for y := 0; y < r.h; y++ {
			for x := 0; x < r.w; x++ {
				if expBit(r.mask, y*r.w+x) {
					i := (r.y+y)*w + r.x + x
					for c := range pix {
						pix[c] = append(pix[c], v.full[c][i])
					}
				}
			}
		}
		if err := expShape(e, nil, m, r.w, r.h, r.mask, &pix, q, expCodec(v.Codec, q), &v.coders); err != nil {
			return nil, err
		}
		v.pal.add(expEntry{w: r.w, h: r.h, mask: r.mask, col: r.col, pix: pix, area: r.area, x: r.x, y: r.y})
		expPaint(v.canvas, w, h, r.x, r.y, r.w, r.h, r.mask, pix)
	}
	v.Shapes = len(v.pal.e)
	out := []byte(expMagic)
	out = binary.AppendUvarint(out, uint64(w))
	out = binary.AppendUvarint(out, uint64(h))
	out = binary.AppendUvarint(out, uint64(len(regions)))
	out = append(out, byte(q), byte(expCodec(v.Codec, q)))
	return append(out, e.finishShort()...), nil
}

func expEncodeIdx(e *ctxEncoder, m *expModels, idx, n int) {
	wd := bits.Len(uint(n - 1))
	prev := 0
	for b := wd - 1; b >= 0; b-- {
		bit := (idx >> b) & 1
		e.encode(&m.idx[min(b, 16)][prev], uint32(bit))
		prev = bit
	}
}

func expDecodeIdx(d *ctxDecoder, m *expModels, n int) int {
	wd := bits.Len(uint(n - 1))
	prev, idx := 0, 0
	for b := wd - 1; b >= 0; b-- {
		bit := int(d.decode(&m.idx[min(b, 16)][prev]))
		idx = idx<<1 | bit
		prev = bit
	}
	return idx
}

// expPaint draws a shape's pixels (inside its mask, raster order) at (x, y).
func expPaint(canvas [3][]byte, w, h, x0, y0, sw, sh int, mask []uint64, pix [3][]byte) {
	expPaintOwn(canvas, nil, 0, 0, w, h, x0, y0, sw, sh, mask, pix)
}

// expShapeLossless codes a new shape's pixels inside its mask, raster order,
// without loss: each channel's prediction from the neighbours inside the
// mask (left, up, up-left: the median edge detector; two: their mean; one:
// it; none: the last pixel's) and the difference, by the neighbours' spread.
// Decoding fills pix with the shape's pixels.
func expShapeLossless(e *ctxEncoder, d *ctxDecoder, m *expModels, sw, sh int, mask []uint64, pix *[3][]byte) error {
	var buf [3][]byte
	for c := range buf {
		buf[c] = make([]byte, sw*sh)
	}
	last := [3]int{128, 128, 128}
	k := 0
	for y := 0; y < sh; y++ {
		for x := 0; x < sw; x++ {
			i := y*sw + x
			if !expBit(mask, i) {
				continue
			}
			hasA := x > 0 && expBit(mask, i-1)
			hasB := y > 0 && expBit(mask, i-sw)
			hasC := x > 0 && y > 0 && expBit(mask, i-sw-1)
			for c := 0; c < 3; c++ {
				pl := buf[c]
				pred, ctx := last[c], 2
				switch {
				case hasA && hasB && hasC:
					a, b, cc := int(pl[i-1]), int(pl[i-sw]), int(pl[i-sw-1])
					switch {
					case cc >= max(a, b):
						pred = min(a, b)
					case cc <= min(a, b):
						pred = max(a, b)
					default:
						pred = a + b - cc
					}
					ctx = min(2, (absInt(a-cc)+absInt(b-cc))/8)
				case hasA && hasB:
					a, b := int(pl[i-1]), int(pl[i-sw])
					pred, ctx = (a+b+1)/2, min(2, absInt(a-b)/8)
				case hasA:
					pred, ctx = int(pl[i-1]), 1
				case hasB:
					pred, ctx = int(pl[i-sw]), 1
				}
				var val int
				if e != nil {
					val = int((*pix)[c][k])
					m.pix[c][ctx].encode(e, val-pred)
				} else {
					val = pred + m.pix[c][ctx].decode(d)
					if val < 0 || val > 255 {
						return fmt.Errorf("exp: a bad pixel")
					}
				}
				pl[i], last[c] = byte(val), val
			}
			k++
		}
	}
	if d != nil {
		for c := range buf {
			out := make([]byte, 0, k)
			for i := range buf[c] {
				if expBit(mask, i) {
					out = append(out, buf[c][i])
				}
			}
			(*pix)[c] = out
		}
	}
	return nil
}

// expPaintOwn is expPaint marking the owner (when own is not nil).
func expPaintOwn(canvas [3][]byte, own *expOwner, id uint32, kind byte, w, h, x0, y0, sw, sh int, mask []uint64, pix [3][]byte) {
	k := -1
	for y := 0; y < sh; y++ {
		yy := y0 + y
		for x := 0; x < sw; x++ {
			if !expBit(mask, y*sw+x) {
				continue
			}
			k++
			xx := x0 + x
			if yy < 0 || yy >= h || xx < 0 || xx >= w {
				continue
			}
			i := yy*w + xx
			canvas[0][i], canvas[1][i], canvas[2][i] = pix[0][k], pix[1][k], pix[2][k]
			if own != nil {
				own.id[i], own.kind[i] = id, kind
			}
		}
	}
}

// Decode decodes a frame over the one shown and returns the picture (the
// decoder's own, used again).
func (v *ExpDecoder) Decode(data []byte) (*image.RGBA, error) {
	if len(data) < len(expMagic) || string(data[:len(expMagic)]) != expMagic {
		return nil, fmt.Errorf("exp: not a Babe exp frame")
	}
	p := len(expMagic)
	uv := func() (int, error) {
		x, k := binary.Uvarint(data[p:])
		if k <= 0 || x > 1<<24 {
			return 0, fmt.Errorf("exp: a bad header")
		}
		p += k
		return int(x), nil
	}
	w, err := uv()
	if err != nil {
		return nil, err
	}
	h, err := uv()
	if err != nil {
		return nil, err
	}
	n, err := uv()
	if err != nil || p >= len(data) || w*h == 0 || w*h > 1<<24 {
		return nil, fmt.Errorf("exp: a bad header")
	}
	if p+1 >= len(data) {
		return nil, fmt.Errorf("exp: a bad header")
	}
	fq, codec := int(data[p]), int(data[p+1])
	g := expScale(fq) // the steps shapes move in
	p += 2
	if v.w != w || v.h != h {
		v.w, v.h = w, h
		for c := range v.canvas {
			v.canvas[c] = make([]byte, w*h)
			for i := range v.canvas[c] {
				v.canvas[c][i] = 128
			}
		}
		v.img = image.NewRGBA(image.Rect(0, 0, w, h))
		v.own = expOwner{id: make([]uint32, w*h), kind: make([]byte, w*h)}
	}
	for i := range v.own.kind {
		v.own.kind[i] = expOld
	}
	v.pal.next()
	d := newCtxDecoder(data[p:])
	m := newExpModels()
	for range n {
		hit := d.decode(&m.hit[m.lastHit]) == 1 && len(v.pal.e) > 0
		m.lastHit = int(b2u(hit))
		if hit {
			j := expDecodeIdx(d, m, len(v.pal.e))
			if j >= len(v.pal.e) {
				return nil, fmt.Errorf("exp: a shape out of range")
			}
			en := &v.pal.e[j]
			if d.decode(&m.moved[0]) == 1 {
				en.x += m.dx.decode(d) * g
				en.y += m.dy.decode(d) * g
			}
			en.used = v.pal.frame
			en.hits++
			v.serial++
			expPaintOwn(v.canvas, &v.own, v.serial, expHit, w, h, en.x, en.y, en.w, en.h, en.mask, en.pix)
			continue
		}
		x := m.prevPos[0] + m.x.decode(d)
		y := m.prevPos[1] + m.y.decode(d)
		sw := m.prevSize[0] + m.w.decode(d)
		sh := m.prevSize[1] + m.h.decode(d)
		if sw <= 0 || sh <= 0 || sw > w || sh > h || x < 0 || y < 0 || x+sw > w || y+sh > h {
			return nil, fmt.Errorf("exp: a bad region")
		}
		m.prevPos, m.prevSize = [2]int{x, y}, [2]int{sw, sh}
		mask := make([]uint64, (sw*sh+63)/64)
		for yy := 0; yy < sh; yy++ {
			for xx := 0; xx < sw; xx++ {
				if d.decode(&m.mask[maskCtx(mask, sw, xx, yy)]) == 1 {
					expSet(mask, yy*sw+xx)
				}
			}
		}
		var pix [3][]byte
		if err := expShape(nil, d, m, sw, sh, mask, &pix, fq, codec, &v.coders); err != nil {
			return nil, err
		}
		v.pal.add(expEntry{w: sw, h: sh, mask: mask, pix: pix, area: len(pix[0]), x: x, y: y})
		v.serial++
		expPaintOwn(v.canvas, &v.own, v.serial, expNew, w, h, x, y, sw, sh, mask, pix)
	}
	if err := d.err(); err != nil {
		return nil, err
	}
	for row := 0; row < h; row++ {
		ycc2rgba(v.canvas[0][row*w:(row+1)*w], v.canvas[1][row*w:(row+1)*w], v.canvas[2][row*w:(row+1)*w], v.img.Pix[row*v.img.Stride:row*v.img.Stride+4*w])
	}
	return v.img, nil
}

// Shown is the picture the receiver shows after the last frame coded.
func (v *ExpEncoder) Shown() [3][]byte { return v.canvas }

// Outlined is the last picture k times larger with the shapes' outlines
// drawn on the seams between pixels (a line of one pixel): green a shape
// from the palette this frame, magenta a new one, yellow one of a frame
// before.
// Display only; the decoder's own, used again.
func (v *ExpDecoder) Outlined(k int) *image.RGBA {
	if v.img == nil || k < 1 {
		return v.img
	}
	fw, fh := v.img.Rect.Dx(), v.img.Rect.Dy()
	ow, oh := fw*k, fh*k
	if v.out == nil || v.out.Rect.Dx() != ow || v.out.Rect.Dy() != oh {
		v.out = image.NewRGBA(image.Rect(0, 0, ow, oh))
	}
	o, src := v.out, v.img
	for y := 0; y < fh; y++ {
		for x := 0; x < fw; x++ {
			c := src.Pix[y*src.Stride+4*x : y*src.Stride+4*x+4]
			for dy := 0; dy < k; dy++ {
				row := o.Pix[(y*k+dy)*o.Stride+4*x*k:]
				for dx := 0; dx < k; dx++ {
					copy(row[4*dx:4*dx+4], c)
				}
			}
		}
	}
	line := func(i, j int) [4]byte {
		switch max(v.own.kind[i], v.own.kind[j]) {
		case expNew:
			return [4]byte{255, 0, 255, 255}
		case expHit:
			return [4]byte{0, 255, 0, 255}
		}
		return [4]byte{255, 255, 0, 255}
	}
	// The seams between the pixels (each z of o's).
	w, h, z := v.w, v.h, k
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			i := y*w + x
			if x+1 < w && v.own.id[i+1] != v.own.id[i] {
				c := line(i, i+1)
				for dy := 0; dy < z && y*z+dy < oh; dy++ {
					p := (y*z+dy)*o.Stride + 4*(x*z+z-1)
					copy(o.Pix[p:p+4], c[:])
				}
			}
			if y+1 < h && v.own.id[i+w] != v.own.id[i] {
				c := line(i, i+w)
				p := (y*z+z-1)*o.Stride + 4*x*z
				for dx := 0; dx < z && x*z+dx < ow; dx++ {
					copy(o.Pix[p+4*dx:p+4*dx+4], c[:])
				}
			}
		}
	}
	return o
}

// expSnap is the distance d in steps of s, to the nearest.
func expSnap(d, s int) int {
	if d >= 0 {
		return (d + s/2) / s
	}
	return -((-d + s/2) / s)
}

// expTrack is the shift of the picture from prev to cur (lumas, w x h):
// points on a grid of step pixels (the coarser the quality, the sparser),
// each but the flat (the least of its 5 x 5 window's |dx| and |dy| sums)
// found again in cur by its 9 x 9 patch within 12 pixels (the least sum
// of differences); the median of the points found well, and how many
// there were (fewer than 5: no shift).
func expTrack(prev, cur []byte, w, h, step int) (dx, dy, n int) {
	const r, R = 4, 12
	m := R + r + 3
	var xs, ys []int
	for by := m + step/2; by < h-m; by += step {
		for bx := m + step/2; bx < w-m; bx += step {
			sx, sy := 0, 0
			for yy := by - 2; yy <= by+2; yy++ {
				for xx := bx - 2; xx <= bx+2; xx++ {
					i := yy*w + xx
					sx += absInt(int(prev[i+1]) - int(prev[i-1]))
					sy += absInt(int(prev[i+w]) - int(prev[i-w]))
				}
			}
			if min(sx, sy) < 25*6 {
				continue // flat or a mere edge: nothing to follow
			}
			best, second, fx, fy := 1<<30, 1<<30, 0, 0
			for oy := -R; oy <= R; oy++ {
				for ox := -R; ox <= R; ox++ {
					sad := 0
					for yy := -r; yy <= r && sad < second; yy++ {
						a := (by+yy)*w + bx
						b := (by+yy+oy)*w + bx + ox
						for xx := -r; xx <= r; xx++ {
							sad += absInt(int(prev[a+xx]) - int(cur[b+xx]))
						}
					}
					if sad < best {
						best, second, fx, fy = sad, best, ox, oy
					} else if sad < second {
						second = sad
					}
				}
			}
			// Found well: alike, and not as alike elsewhere.
			if best <= 81*8 && best*5 < second*4 {
				xs, ys = append(xs, fx), append(ys, fy)
			}
		}
	}
	if len(xs) < 5 {
		return 0, 0, len(xs)
	}
	sort.Ints(xs)
	sort.Ints(ys)
	return xs[len(xs)/2], ys[len(ys)/2], len(xs)
}
