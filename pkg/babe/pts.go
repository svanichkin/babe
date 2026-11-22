package babe

import (
	"encoding/binary"
	"fmt"
	"image"
	"math/bits"
)

// Babe pts (experimental; the user's idea, 2026-11-22): video as points
// that move and carry their areas. Points are cut on a grid (ptsStep(q)
// pixels, at full size), each with the square around it. Each frame every point moves (its shift sent: often as the
// point's before it), its area carried along from the frame shown; where
// the area changed beyond moving (an 8 x 8 of it beyond the quality's
// tolerance), the point's own palette of views (its area's pixels, learnt
// on both sides alike, nothing of it sent) gives one by its index, else a
// new view goes (JPEG without its header) and joins the palette. A point
// whose area earlier points almost wholly cover goes; where the frame is left
// uncovered (a pixel no area covers) points are born (a cell partly
// covered, in its bare quarters). After a frame, neighbouring points kept
// as moved with the same shift join into one (its area theirs, any shape:
// a mask in its box; nothing sent); a joined point's 8 x 8s no longer
// moving with it split off (a bit each, sent) as a point of their own carrying their pixels.
// Both sides do the same from what is sent.
//
// A frame: ptsMagic, the width and height (uvarints), the quality and
// the new views' JPEG quality (bytes), then by adaptive binary models: every point's shift, then every
// point's content (kept as moved, a view of
// its palette, a new view).

const ptsMagic = "BP9"

// ptsJPEG is the new views' JPEG quality at any q (call2, 2026-11-22:
// by q, 10 at q0 to 86 at q90, against 30 to 90 fixed: above 50 the
// bytes grow 1.5-1.8 times at the same PSNR, its ceiling elsewhere; 50
// at q0 -6% at +0.3 dB and cleaner by eye, at q90 -34%, at q20 +14% at
// +0.5 dB).
const ptsJPEG = 50

// ptsSame is the tolerance (a pixel's mean |dY|+|dCb|+|dCr| in an 8 x 8)
// within which an area moved is kept and a joined point's 8 x 8 stays
// with it; ptsNear a palette's view's. They widen steeply as q falls (q0
// 40 and 60, q20 26 and 39, q50 10 and 15, q100 1 and 1): at q0 small
// changes ride along with their point (Babe exp's 13 and 25 at q0 kept
// the face at 37.6 dB on the live camera at 19 KiB/s, nearly all of it
// new views of 8 x 8s split off).
func ptsSame(q int) int {
	d := 100 - max(0, min(100, q))
	return 1 + d*d*39/10000
}

func ptsNear(q int) int { return max(1, ptsSame(q)*3/2) }

// A point goes when earlier points cover ptsGone/ptsGoneOf of its pixels
// in the frame.
const ptsGone, ptsGoneOf = 9, 10

const (
	ptsR     = 8  // a point's shift found within ptsR pixels
	ptsViews = 16 // a point's palette of views
	ptsMin   = 8  // the smallest area's side (the cover's cell)
)

// ptsStep is the grid's step (an area's side) at q: 8 at q100, 32 at q0
// (a multiple of JPEG's 8). Split by the picture's detail (a quarter tree
// down to 8, tried 2026-11-22): on a call no gain.
func ptsStep(q int) int { return 8 * (1 + (100-max(0, min(100, q)))*3/100) }

// What a point's area is this frame.
const (
	ptsKeep = iota // its pixels moved with it
	ptsFromView
	ptsNew
)

type ptsView struct {
	pix  [3][]byte // sz x sz
	hits uint32
	used int
}

type ptsPoint struct {
	x, y   int      // the area's box's top left
	bw, bh int      // the box
	m      []uint64 // the area in its box (nil: all of it; points joined)
	ox, oy int      // before this frame's move
	mx, my int      // its last shift (the encoder's guess)
	views  []ptsView
	mode   int
}

// has is whether (i, j) of p's box is its area's.
func (p *ptsPoint) has(i, j int) bool { return p.m == nil || expBit(p.m, j*p.bw+i) }

type ptsModels struct {
	carve  [2]bitModel // an 8 x 8 of a joined point dropped (by whether the one before was)
	same   [2]bitModel // the shift as the point's before (by whether that one's was)
	keep   [2]bitModel // the area as moved (by whether the point before's was)
	view   [1]bitModel // a view of the palette (else a new one)
	idx    [4][2]bitModel
	dx, dy wideModel
	sdx    wideModel // a part split off: its shift from its point's
	sdy    wideModel
	jlen   [4][256]bitModel
	jbyte  [256]bitModel
}

func newPtsModels() *ptsModels {
	m := &ptsModels{}
	resetBitModels(m.carve[:])
	resetBitModels(m.same[:])
	resetBitModels(m.keep[:])
	resetBitModels(m.view[:])
	for i := range m.idx {
		resetBitModels(m.idx[i][:])
	}
	for i := range m.jlen {
		resetBitModels(m.jlen[i][:])
	}
	resetBitModels(m.jbyte[:])
	for _, s := range []*wideModel{&m.dx, &m.dy, &m.sdx, &m.sdy} {
		s.zero, s.sign = bitModel{prob: 1 << 15}, bitModel{prob: 1 << 15}
		resetBitModels(s.unary[:])
	}
	return m
}

// ptsState is what both sides keep.
type ptsState struct {
	w, h, smax int
	canvas     [3][]byte // shown (Y, Cb, Cr, 4:4:4)
	ref        [3][]byte // the frame before's, the moves' source
	pts        []ptsPoint
	frame      int
	masks      map[int][]uint64 // a whole box's mask by its size
	claimed    []bool           // the cover's cells (ptsMin) taken
	covered    []bool           // the pixels an area covers
	coders     expCoders
	img        *image.RGBA
	out        *image.RGBA
}

func (st *ptsState) start(w, h, smax int) {
	if st.w == w && st.h == h && st.smax == smax {
		return
	}
	st.w, st.h, st.smax = w, h, smax
	for c := range st.canvas {
		st.canvas[c] = make([]byte, w*h)
		for i := range st.canvas[c] {
			st.canvas[c][i] = 128
		}
		st.ref[c] = make([]byte, w*h)
	}
	st.pts = nil
	st.masks = map[int][]uint64{}
	st.img = image.NewRGBA(image.Rect(0, 0, w, h))
}

// mask is a whole w x h mask.
func (st *ptsState) mask(w, h int) []uint64 {
	k := w<<16 | h
	if m, ok := st.masks[k]; ok {
		return m
	}
	m := make([]uint64, (w*h+63)/64)
	for i := 0; i < w*h; i++ {
		expSet(m, i)
	}
	st.masks[k] = m
	return m
}

// cells calls f with each cover cell (ptsMin) of the frame whose centre
// lies in the square at (x, y) of side sz.
func (st *ptsState) cells(x, y, sz int, f func(k int)) {
	gw, gh := (st.w+ptsMin-1)/ptsMin, (st.h+ptsMin-1)/ptsMin
	for cy := max(0, y/ptsMin-1); cy <= min(gh-1, (y+sz)/ptsMin); cy++ {
		if py := cy*ptsMin + ptsMin/2; py < y || py >= y+sz {
			continue
		}
		for cx := max(0, x/ptsMin-1); cx <= min(gw-1, (x+sz)/ptsMin); cx++ {
			if px := cx*ptsMin + ptsMin/2; px < x || px >= x+sz {
				continue
			}
			f(cy*gw + cx)
		}
	}
}

// settle keeps the points whose areas earlier points do not almost wholly
// cover (ptsGone of their pixels in the frame: those go), then covers
// what is bare: each cell (ptsMin) with a pixel no
// area covers is bare, each grid cell bare a new point, one partly bare
// its bare quarters (while a quarter is ptsMin or more). The same on
// both sides.
//
// Tried 2026-11-22 on call1 and call2: a point born only where a cell's
// centre is bare (and going when half its cells' centres were taken)
// left strips of the frame before where points moved off, the luma's
// PSNR held at 33-34 dB from q20 up; born on any bare pixel (but going
// as before) 36.5-38 dB at twice the bytes, a point born over another's
// edge going the frame after and coming again.
func (st *ptsState) settle() {
	gw, gh := (st.w+ptsMin-1)/ptsMin, (st.h+ptsMin-1)/ptsMin
	if len(st.covered) != st.w*st.h {
		st.covered = make([]bool, st.w*st.h)
	}
	for i := range st.covered {
		st.covered[i] = false
	}
	mark := func(p *ptsPoint) {
		for y := max(0, p.y); y < min(st.h, p.y+p.bh); y++ {
			for x := max(0, p.x); x < min(st.w, p.x+p.bw); x++ {
				if p.has(x-p.x, y-p.y) {
					st.covered[y*st.w+x] = true
				}
			}
		}
	}
	live := st.pts[:0]
	for _, p := range st.pts {
		all, under := 0, 0
		for y := max(0, p.y); y < min(st.h, p.y+p.bh); y++ {
			for x := max(0, p.x); x < min(st.w, p.x+p.bw); x++ {
				if !p.has(x-p.x, y-p.y) {
					continue
				}
				all++
				if st.covered[y*st.w+x] {
					under++
				}
			}
		}
		if all == 0 || under*ptsGoneOf >= all*ptsGone {
			continue
		}
		mark(&p)
		live = append(live, p)
	}
	st.pts = live
	// The cells bare: a pixel of theirs no area covers.
	if len(st.claimed) != gw*gh {
		st.claimed = make([]bool, gw*gh)
	}
	for k := range st.claimed {
		cx, cy := (k%gw)*ptsMin, (k/gw)*ptsMin
		bare := false
		for y := cy; y < min(st.h, cy+ptsMin) && !bare; y++ {
			for x := cx; x < min(st.w, cx+ptsMin); x++ {
				if !st.covered[y*st.w+x] {
					bare = true
					break
				}
			}
		}
		st.claimed[k] = !bare
	}
	var cover func(x, y, sz int)
	cover = func(x, y, sz int) {
		if x >= st.w || y >= st.h {
			return
		}
		all, free := 0, 0
		st.cells(x, y, sz, func(k int) {
			all++
			if !st.claimed[k] {
				free++
			}
		})
		if free == 0 {
			return
		}
		if sz/2 >= ptsMin && free < all {
			h := sz / 2
			cover(x, y, h)
			cover(x+h, y, h)
			cover(x, y+h, h)
			cover(x+h, y+h, h)
			return
		}
		st.cells(x, y, sz, func(k int) { st.claimed[k] = true })
		st.pts = append(st.pts, ptsPoint{x: x, y: y, bw: sz, bh: sz, ox: x, oy: y})
	}
	for y := 0; y < st.h; y += st.smax {
		for x := 0; x < st.w; x += st.smax {
			cover(x, y, st.smax)
		}
	}
}

// join makes neighbouring points (their boxes touching) kept as moved
// this frame with the same shift one: its area theirs together (a mask in
// the box around them), in the place of the first, its palette new. What
// both sides know: nothing sent. A joined point's 8 x 8s that move no
// longer with it are dropped (sent: carve), the frame there bare again.
func (st *ptsState) join() {
	n := len(st.pts)
	parent := make([]int, n)
	for i := range parent {
		parent[i] = i
	}
	find := func(i int) int {
		for parent[i] != i {
			parent[i] = parent[parent[i]]
			i = parent[i]
		}
		return i
	}
	for i := 0; i < n; i++ {
		a := &st.pts[i]
		if a.mode != ptsKeep {
			continue
		}
		for j := i + 1; j < n; j++ {
			b := &st.pts[j]
			if b.mode != ptsKeep || a.mx != b.mx || a.my != b.my ||
				a.x > b.x+b.bw || b.x > a.x+a.bw || a.y > b.y+b.bh || b.y > a.y+a.bh {
				continue
			}
			if ra, rb := find(i), find(j); ra != rb {
				parent[max(ra, rb)] = min(ra, rb)
			}
		}
	}
	box := map[int][4]int{}
	count := map[int]int{}
	for i := range st.pts {
		r, p := find(i), &st.pts[i]
		b, ok := box[r]
		if !ok {
			b = [4]int{p.x, p.y, p.x + p.bw, p.y + p.bh}
		}
		box[r] = [4]int{min(b[0], p.x), min(b[1], p.y), max(b[2], p.x+p.bw), max(b[3], p.y+p.bh)}
		count[r]++
	}
	joined := map[int]*ptsPoint{}
	live := make([]ptsPoint, 0, n)
	for i := range st.pts {
		r, p := find(i), st.pts[i]
		if count[r] == 1 {
			live = append(live, p)
			continue
		}
		b := box[r]
		if r == i {
			bw, bh := b[2]-b[0], b[3]-b[1]
			live = append(live, ptsPoint{x: b[0], y: b[1], bw: bw, bh: bh, m: make([]uint64, (bw*bh+63)/64), mx: p.mx, my: p.my, mode: ptsKeep})
			joined[r] = &live[len(live)-1]
		}
	}
	for i := range st.pts {
		r, p := find(i), &st.pts[i]
		q := joined[r]
		if q == nil {
			continue
		}
		for j := 0; j < p.bh; j++ {
			for k := 0; k < p.bw; k++ {
				if p.has(k, j) {
					expSet(q.m, (p.y+j-q.y)*q.bw+p.x+k-q.x)
				}
			}
		}
	}
	st.pts = live
}

// carve takes from joined point p the 8 x 8s (its box's) that drop says
// (the encoder's: those moving no longer with it; sent): each a point of
// its own (8 x 8 or less, a mask where p's area had less), at p's place
// before the frame's move, not moved yet.
func (st *ptsState) carve(p *ptsPoint, drop func(bi, bj int) bool) []ptsPoint {
	if p.m == nil {
		return nil
	}
	var out []ptsPoint
	for bj := 0; bj < p.bh; bj += 8 {
		for bi := 0; bi < p.bw; bi += 8 {
			bw, bh := min(8, p.bw-bi), min(8, p.bh-bj)
			all, any := true, false
			for j := 0; j < bh; j++ {
				for i := 0; i < bw; i++ {
					if p.has(bi+i, bj+j) {
						any = true
					} else {
						all = false
					}
				}
			}
			if !any || !drop(bi, bj) {
				continue
			}
			q := ptsPoint{x: p.ox + bi, y: p.oy + bj, bw: bw, bh: bh, ox: p.ox + bi, oy: p.oy + bj, mx: p.mx, my: p.my}
			if !all {
				q.m = make([]uint64, 1)
			}
			for j := 0; j < bh; j++ {
				for i := 0; i < bw; i++ {
					if k := (bj+j)*p.bw + bi + i; p.has(bi+i, bj+j) {
						p.m[k>>6] &^= 1 << (k & 63)
						if q.m != nil {
							expSet(q.m, j*bw+i)
						}
					}
				}
			}
			out = append(out, q)
		}
	}
	return out
}

func clampInt(v, lo, hi int) int { return max(lo, min(hi, v)) }

// kept is the pixel (i, j) of p's area as moved: the frame before's at
// its place before (the frame's edge where it is off it).
func (st *ptsState) kept(p *ptsPoint, c, i, j int) byte {
	return st.ref[c][clampInt(p.oy+j, 0, st.h-1)*st.w+clampInt(p.ox+i, 0, st.w-1)]
}

// paint draws p's area: as moved (view nil) or the view's pixels.
func (st *ptsState) paint(p *ptsPoint, v *ptsView) {
	for j := 0; j < p.bh; j++ {
		y := p.y + j
		if y < 0 || y >= st.h {
			continue
		}
		for i := 0; i < p.bw; i++ {
			x := p.x + i
			if x < 0 || x >= st.w || !p.has(i, j) {
				continue
			}
			for c := 0; c < 3; c++ {
				if v == nil {
					st.canvas[c][y*st.w+x] = st.kept(p, c, i, j)
				} else {
					st.canvas[c][y*st.w+x] = v.pix[c][j*p.bw+i]
				}
			}
		}
	}
}

// addView puts v in p's palette (when full, in place of the fewest hits,
// the oldest of those) and is where.
func (st *ptsState) addView(p *ptsPoint, v ptsView) int {
	v.used = st.frame
	if len(p.views) < ptsViews {
		p.views = append(p.views, v)
		return len(p.views) - 1
	}
	k := 0
	for i, x := range p.views {
		if x.hits < p.views[k].hits || x.hits == p.views[k].hits && x.used < p.views[k].used {
			k = i
		}
	}
	p.views[k] = v
	return k
}

// picture is the canvas in RGB.
func (st *ptsState) picture() *image.RGBA {
	w := st.w
	for row := 0; row < st.h; row++ {
		ycc2rgba(st.canvas[0][row*w:(row+1)*w], st.canvas[1][row*w:(row+1)*w], st.canvas[2][row*w:(row+1)*w], st.img.Pix[row*st.img.Stride:row*st.img.Stride+4*w])
	}
	return st.img
}

func ptsEncodeIdx(e *ctxEncoder, m *ptsModels, idx, n int) {
	prev := 0
	for b := bits.Len(uint(n-1)) - 1; b >= 0; b-- {
		bit := (idx >> b) & 1
		e.encode(&m.idx[min(b, 3)][prev], uint32(bit))
		prev = bit
	}
}

func ptsDecodeIdx(d *ctxDecoder, m *ptsModels, n int) int {
	prev, idx := 0, 0
	for b := bits.Len(uint(n-1)) - 1; b >= 0; b-- {
		bit := int(d.decode(&m.idx[min(b, 3)][prev]))
		idx = idx<<1 | bit
		prev = bit
	}
	return idx
}

// PtsEncoder codes frames as Babe pts.
type PtsEncoder struct {
	st   ptsState
	full [3][]byte // the frame (4:4:4)
	// Stats of the last frame: points, kept as moved, from their palette,
	// new views, the joined points' 8 x 8s dropped; the views all the
	// palettes hold.
	Points, Kept, FromViews, New, Carved, Views int
	// Parts is the last frame's bytes by part (estimated from the coded
	// bits): PtsShifts, PtsDropped, PtsFlags, PtsIndices, PtsNewViews.
	Parts [5]float64
	// JPEGQuality codes the new views at this JPEG quality (1-100; 0:
	// ptsJPEG).
	JPEGQuality int
}

// PtsDecoder decodes Babe pts.
type PtsDecoder struct {
	st ptsState
}

// shift finds p's move: the least luma difference a pixel (every other
// pixel) between its area as shown and the frame, from the guesses (still,
// the point before's, its own last) stepping a pixel at a time while it
// lessens, within ptsR.
func (v *PtsEncoder) shift(p *ptsPoint, pdx, pdy int) (int, int) {
	st := &v.st
	w, h := st.w, st.h
	cost := func(dx, dy int) float64 {
		sad, n := 0, 0
		for j := 0; j < p.bh; j += 2 {
			y := p.y + dy + j
			if y < 0 || y >= h {
				continue
			}
			sy := clampInt(p.y+j, 0, h-1) * w
			for i := 0; i < p.bw; i += 2 {
				x := p.x + dx + i
				if x < 0 || x >= w || !p.has(i, j) {
					continue
				}
				sad += absInt(int(st.ref[0][sy+clampInt(p.x+i, 0, w-1)]) - int(v.full[0][y*w+x]))
				n++
			}
		}
		if n == 0 {
			return 1e18
		}
		// Ties (and near: a 512th a pixel moved) to the smaller move (a
		// move's penalty of half a luma level a pixel moved, tried
		// 2026-11-22 on call1 and call2: -5…-13% the bytes, -0.5…-1.1
		// dB, as a lower q).
		return float64(sad) / float64(n) * (1 + float64(absInt(dx)+absInt(dy))/512)
	}
	bx, by := 0, 0
	best := cost(0, 0)
	for _, g := range [][2]int{{pdx, pdy}, {p.mx, p.my}} {
		if g != [2]int{bx, by} {
			if c := cost(g[0], g[1]); c < best {
				bx, by, best = g[0], g[1], c
			}
		}
	}
	for {
		moved := false
		for _, d := range [4][2]int{{1, 0}, {-1, 0}, {0, 1}, {0, -1}} {
			nx, ny := bx+d[0], by+d[1]
			if absInt(nx) > ptsR || absInt(ny) > ptsR {
				continue
			}
			if c := cost(nx, ny); c < best {
				bx, by, best, moved = nx, ny, c, true
			}
		}
		if !moved {
			return bx, by
		}
	}
}

// The parts of PtsEncoder.Parts.
const (
	PtsShifts = iota
	PtsDropped
	PtsFlags
	PtsIndices
	PtsNewViews
)

// Encode codes frame at quality q (0-100).
func (v *PtsEncoder) Encode(frame *image.YCbCr, q int) ([]byte, error) {
	// The parts counted (the coded bits' costs; the statistics' switch as
	// it was after).
	was, before := statsOn, statsBits
	statsOn = true
	defer func() {
		for i, c := range [5]int{statPtsShift, statPtsCarve, statPtsKeep, statPtsIdx, statPtsView} {
			v.Parts[i] = (statsBits[c] - before[c]) / 8
		}
		statsOn = was
	}()
	v.Carved = 0
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	st := &v.st
	st.start(w, h, ptsStep(q))
	for c := range v.full {
		if len(v.full[c]) != w*h {
			v.full[c] = make([]byte, w*h)
		}
	}
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			ci := frame.COffset(frame.Rect.Min.X+x, frame.Rect.Min.Y+y)
			v.full[0][y*w+x] = frame.Y[frame.YOffset(frame.Rect.Min.X+x, frame.Rect.Min.Y+y)]
			v.full[1][y*w+x], v.full[2][y*w+x] = frame.Cb[ci], frame.Cr[ci]
		}
	}
	st.frame++
	st.coders.jpegQ = ptsJPEG
	if v.JPEGQuality > 0 {
		st.coders.jpegQ = min(100, v.JPEGQuality)
	}
	for c := range st.ref {
		copy(st.ref[c], st.canvas[c])
	}
	e := newCtxEncoder(make([]byte, 0, 4096))
	m := newPtsModels()
	// The shifts.
	pdx, pdy, wasSame := 0, 0, 0
	for k := range st.pts {
		p := &st.pts[k]
		dx, dy := v.shift(p, pdx, pdy)
		statsCat = statPtsShift
		same := dx == pdx && dy == pdy
		e.encode(&m.same[wasSame], b2u(same))
		if !same {
			m.dx.encode(e, dx)
			m.dy.encode(e, dy)
		}
		wasSame = int(b2u(same))
		pdx, pdy = dx, dy
		p.mx, p.my = dx, dy
		p.ox, p.oy = p.x, p.y
		p.x, p.y = p.x+dx, p.y+dy
	}
	same, near := ptsSame(q), ptsNear(q)
	px := func(x, y int) [3]byte {
		i := clampInt(y, 0, h-1)*w + clampInt(x, 0, w-1)
		return [3]byte{v.full[0][i], v.full[1][i], v.full[2][i]}
	}
	// The joined points' 8 x 8s moving no longer with them split off: a
	// point of their own, carrying their pixels, its own shift (sent).
	statsCat = statPtsCarve
	wasCarve := 0
	var splits []ptsPoint
	for k := range st.pts {
		p := &st.pts[k]
		cut := st.carve(p, func(bi, bj int) bool {
			d, n := 0, 0
			for j := bj; j < min(p.bh, bj+8); j++ {
				for i := bi; i < min(p.bw, bi+8); i++ {
					if x, y := p.x+i, p.y+j; p.has(i, j) && x >= 0 && y >= 0 && x < w && y < h {
						d += colDist([3]byte{st.kept(p, 0, i, j), st.kept(p, 1, i, j), st.kept(p, 2, i, j)}, px(x, y))
						n++
					}
				}
			}
			drop := d > same*n
			if drop {
				v.Carved++
			}
			e.encode(&m.carve[wasCarve], b2u(drop))
			wasCarve = int(b2u(drop))
			return drop
		})
		for _, q := range cut {
			dx, dy := v.shift(&q, p.mx, p.my)
			statsCat = statPtsShift
			m.sdx.encode(e, dx-p.mx)
			m.sdy.encode(e, dy-p.my)
			statsCat = statPtsCarve
			q.mx, q.my, q.x, q.y = dx, dy, q.ox+dx, q.oy+dy
			splits = append(splits, q)
		}
	}
	st.pts = append(st.pts, splits...)
	// The points left and the new.
	st.settle()
	// The contents.
	wasKeep := 0
	v.Points, v.Kept, v.FromViews, v.New, v.Views = len(st.pts), 0, 0, 0, 0
	// within is the area's difference from the frame (got: its pixel (i,
	// j)) and whether every 8 x 8 of it is within tol (a pixel's mean): a
	// small change (an eye's) is not lost in a large area's mean.
	within := func(p *ptsPoint, got func(i, j int) [3]byte, tol int) (int, bool) {
		total, ok := 0, true
		for bj := 0; bj < p.bh; bj += 8 {
			for bi := 0; bi < p.bw; bi += 8 {
				d, n := 0, 0
				for j := bj; j < min(p.bh, bj+8); j++ {
					for i := bi; i < min(p.bw, bi+8); i++ {
						if x, y := p.x+i, p.y+j; p.has(i, j) && x >= 0 && y >= 0 && x < w && y < h {
							d += colDist(got(i, j), px(x, y))
							n++
						}
					}
				}
				total += d
				if d > tol*n {
					ok = false
				}
			}
		}
		return total, ok
	}
	for k := range st.pts {
		p := &st.pts[k]
		bw, bh := p.bw, p.bh
		// As moved: within same of the frame?
		_, keep := within(p, func(i, j int) [3]byte {
			return [3]byte{st.kept(p, 0, i, j), st.kept(p, 1, i, j), st.kept(p, 2, i, j)}
		}, same)
		statsCat = statPtsKeep
		e.encode(&m.keep[wasKeep], b2u(keep))
		wasKeep = int(b2u(keep))
		if keep {
			p.mode = ptsKeep
			v.Kept++
			st.paint(p, nil)
			continue
		}
		// A view of its palette within near.
		bv, bd := -1, 0
		for vi := range p.views {
			vw := &p.views[vi]
			d, ok := within(p, func(i, j int) [3]byte {
				return [3]byte{vw.pix[0][j*bw+i], vw.pix[1][j*bw+i], vw.pix[2][j*bw+i]}
			}, near)
			if ok && (bv < 0 || d < bd) {
				bv, bd = vi, d
			}
		}
		if len(p.views) > 0 {
			e.encode(&m.view[0], b2u(bv >= 0))
		}
		if bv >= 0 {
			statsCat = statPtsIdx
			ptsEncodeIdx(e, m, bv, len(p.views))
			vw := &p.views[bv]
			vw.hits++
			vw.used = st.frame
			p.mode = ptsFromView
			v.FromViews++
			st.paint(p, vw)
			continue
		}
		// A new view: the area's pixels (the frame's edge where off it).
		var pix [3][]byte
		for c := range pix {
			pix[c] = make([]byte, bw*bh)
		}
		for j := 0; j < bh; j++ {
			for i := 0; i < bw; i++ {
				c := px(p.x+i, p.y+j)
				pix[0][j*bw+i], pix[1][j*bw+i], pix[2][j*bw+i] = c[0], c[1], c[2]
			}
		}
		body, err := st.coders.pack(bw, bh, st.mask(bw, bh), &pix, q, ExpJPEG)
		if err != nil {
			return nil, err
		}
		statsCat = statPtsView
		for b := 3; b >= 0; b-- {
			expByte(e, nil, &m.jlen[b], (len(body)>>(8*b))&255)
		}
		for _, c := range body {
			expByte(e, nil, &m.jbyte, int(c))
		}
		im, err := st.coders.unpack(body, bw, bh, q, ExpJPEG)
		if err != nil {
			return nil, err
		}
		vi := st.addView(p, ptsView{pix: expGather(im, bw, bh, st.mask(bw, bh))})
		p.mode = ptsNew
		v.New++
		st.paint(p, &p.views[vi])
	}
	st.join()
	for _, p := range st.pts {
		v.Views += len(p.views)
	}
	out := []byte(ptsMagic)
	out = binary.AppendUvarint(out, uint64(w))
	out = binary.AppendUvarint(out, uint64(h))
	out = append(out, byte(q), byte(st.coders.jpegQ))
	out = append(out, e.finishShort()...)
	statSection("pts", len(out))
	statsCat = statOther
	return out, nil
}

// Shown is the picture the receiver shows after the last frame coded.
func (v *PtsEncoder) Shown() [3][]byte { return v.st.canvas }

// Decode decodes a frame over the one shown and returns the picture (the
// decoder's own, used again).
func (v *PtsDecoder) Decode(data []byte) (*image.RGBA, error) {
	if len(data) < len(ptsMagic) || string(data[:len(ptsMagic)]) != ptsMagic {
		return nil, fmt.Errorf("pts: not a Babe pts frame")
	}
	p := len(ptsMagic)
	uv := func() (int, error) {
		x, k := binary.Uvarint(data[p:])
		if k <= 0 || x > 1<<16 {
			return 0, fmt.Errorf("pts: a bad header")
		}
		p += k
		return int(x), nil
	}
	w, err := uv()
	if err != nil {
		return nil, err
	}
	h, err := uv()
	if err != nil || w == 0 || h == 0 || p+1 >= len(data) || data[p+1] > 100 {
		return nil, fmt.Errorf("pts: a bad header")
	}
	q := int(data[p])
	v.st.coders.jpegQ = int(data[p+1])
	p += 2
	st := &v.st
	st.start(w, h, ptsStep(q))
	st.frame++
	for c := range st.ref {
		copy(st.ref[c], st.canvas[c])
	}
	d := newCtxDecoder(data[p:])
	m := newPtsModels()
	pdx, pdy, wasSame := 0, 0, 0
	for k := range st.pts {
		pt := &st.pts[k]
		dx, dy := pdx, pdy
		same := d.decode(&m.same[wasSame]) == 1
		if !same {
			dx, dy = m.dx.decode(d), m.dy.decode(d)
			if absInt(dx) > ptsR || absInt(dy) > ptsR {
				return nil, fmt.Errorf("pts: a bad shift")
			}
		}
		wasSame = int(b2u(same))
		pdx, pdy = dx, dy
		pt.mx, pt.my = dx, dy
		pt.ox, pt.oy = pt.x, pt.y
		pt.x, pt.y = pt.x+dx, pt.y+dy
	}
	wasCarve := 0
	var splits []ptsPoint
	for k := range st.pts {
		pt := &st.pts[k]
		cut := st.carve(pt, func(bi, bj int) bool {
			drop := d.decode(&m.carve[wasCarve]) == 1
			wasCarve = int(b2u(drop))
			return drop
		})
		for _, q := range cut {
			dx, dy := pt.mx+m.sdx.decode(d), pt.my+m.sdy.decode(d)
			if absInt(dx) > ptsR || absInt(dy) > ptsR {
				return nil, fmt.Errorf("pts: a bad shift")
			}
			q.mx, q.my, q.x, q.y = dx, dy, q.ox+dx, q.oy+dy
			splits = append(splits, q)
		}
	}
	st.pts = append(st.pts, splits...)
	st.settle()
	wasKeep := 0
	for k := range st.pts {
		pt := &st.pts[k]
		bw, bh := pt.bw, pt.bh
		keep := d.decode(&m.keep[wasKeep]) == 1
		wasKeep = int(b2u(keep))
		if keep {
			pt.mode = ptsKeep
			st.paint(pt, nil)
			continue
		}
		fromView := len(pt.views) > 0 && d.decode(&m.view[0]) == 1
		if fromView {
			vi := ptsDecodeIdx(d, m, len(pt.views))
			if vi >= len(pt.views) {
				return nil, fmt.Errorf("pts: a view out of range")
			}
			vw := &pt.views[vi]
			vw.hits++
			vw.used = st.frame
			pt.mode = ptsFromView
			st.paint(pt, vw)
			continue
		}
		n := 0
		for b := 3; b >= 0; b-- {
			n |= expByte(nil, d, &m.jlen[b], 0) << (8 * b)
		}
		if n <= 0 || n > 1<<22 {
			return nil, fmt.Errorf("pts: a bad view")
		}
		body := make([]byte, n)
		for i := range body {
			body[i] = byte(expByte(nil, d, &m.jbyte, 0))
		}
		im, err := st.coders.unpack(body, bw, bh, q, ExpJPEG)
		if err != nil {
			return nil, err
		}
		vi := st.addView(pt, ptsView{pix: expGather(im, bw, bh, st.mask(bw, bh))})
		pt.mode = ptsNew
		st.paint(pt, &pt.views[vi])
	}
	st.join()
	if err := d.err(); err != nil {
		return nil, err
	}
	return st.picture(), nil
}

// Shown is the decoder's canvas (Y, Cb, Cr).
func (v *PtsDecoder) Shown() [3][]byte { return v.st.canvas }

// Outlined is the last picture k times larger with each point's area
// outlined (its square) and its centre marked: yellow kept as moved,
// green a view of its palette, magenta a new view. Display only.
func (v *PtsDecoder) Outlined(k int) *image.RGBA {
	st := &v.st
	if st.img == nil || k < 1 {
		return st.img
	}
	w, h := st.w, st.h
	if st.out == nil || st.out.Rect.Dx() != w*k || st.out.Rect.Dy() != h*k {
		st.out = image.NewRGBA(image.Rect(0, 0, w*k, h*k))
	}
	o, src := st.out, st.img
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			c := src.Pix[y*src.Stride+4*x : y*src.Stride+4*x+4]
			for dy := 0; dy < k; dy++ {
				row := o.Pix[(y*k+dy)*o.Stride+4*x*k:]
				for dx := 0; dx < k; dx++ {
					copy(row[4*dx:4*dx+4], c)
				}
			}
		}
	}
	set := func(x, y int, c [4]byte) {
		if x >= 0 && y >= 0 && x < w*k && y < h*k {
			copy(o.Pix[y*o.Stride+4*x:], c[:])
		}
	}
	for _, p := range st.pts {
		c := [4]byte{255, 255, 0, 255}
		switch p.mode {
		case ptsFromView:
			c = [4]byte{0, 255, 0, 255}
		case ptsNew:
			c = [4]byte{255, 0, 255, 255}
		}
		// The area's edge: its pixels with a neighbour not its.
		for j := 0; j < p.bh; j++ {
			for i := 0; i < p.bw; i++ {
				if !p.has(i, j) {
					continue
				}
				if i == 0 || !p.has(i-1, j) {
					for t := 0; t < k; t++ {
						set((p.x+i)*k, (p.y+j)*k+t, c)
					}
				}
				if j == 0 || !p.has(i, j-1) {
					for t := 0; t < k; t++ {
						set((p.x+i)*k+t, (p.y+j)*k, c)
					}
				}
			}
		}
		for i := -1; i <= 1; i++ {
			for j := -1; j <= 1; j++ {
				set((p.x+p.bw/2)*k+i, (p.y+p.bh/2)*k+j, c)
			}
		}
	}
	return o
}
