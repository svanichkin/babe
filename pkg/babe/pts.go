package babe

import (
	"encoding/binary"
	"fmt"
	"image"
	"math/bits"
	"sort"
)

// Babe pts (experimental; the user's idea, 2026-11-22): video as points
// that move and carry their areas. Points are cut on a grid (ptsStep(q)
// pixels, at full size), each with the square around it. Each frame every
// point moves (its shift sent: often as the point's before it; only when
// it lessens the difference by a tenth: noise moves nothing), its area
// carried along from the frame shown. A joined point's 8 x 8s no longer
// moving with it split off, all of them one point carrying their pixels,
// its own shift sent. A point whose area earlier points almost wholly
// cover goes; where a pixel is left uncovered points are born. A point's
// content goes an 8 x 8 of its box at a time, a pixel with the first 8 x
// 8 taking it: kept as moved, a view of the call's palette of 8 x 8s
// (learnt on both sides alike, nothing of it sent; its index among the
// 16 last used near), or new (the frame's new 8 x 8s one JPEG, an atlas
// without its header; they join the palette). After a frame,
// neighbouring points with the same shift join into one (its area
// theirs, any shape: a mask in its box; nothing sent). A frame with
// nothing changed is not sent.
//
// A frame: ptsMagic, the width and height (uvarints), the quality and
// the new 8 x 8s' JPEG quality (bytes), then by adaptive binary models:
// the points' shifts, the joined points' 8 x 8s split off and their
// shifts, each point's 8 x 8s (kept, a view, new), the atlas' length and
// bytes.

const ptsMagic = "BP10"

// ptsJPEG is the new views' JPEG quality at any q (call2, 2026-11-22:
// by q, 10 at q0 to 86 at q90, against 30 to 90 fixed: above 50 the
// bytes grow 1.5-1.8 times at the same PSNR, its ceiling elsewhere; 50
// at q0 -6% at +0.3 dB and cleaner by eye, at q90 -34%, at q20 +14% at
// +0.5 dB).
const ptsJPEG = 50

// ptsSame is the tolerance (a pixel's mean |dY|+|dCb|+|dCr| in an 8 x 8)
// within which an 8 x 8 moved is kept and a joined point's 8 x 8 stays
// with it; ptsNear a palette's view's. They widen steeply as q falls (q0
// 25 and 37, q20 16 and 24, q50 7 and 10, q100 1 and 1): at q0 small
// changes ride along with their point (Babe exp's 13 and 25 at q0 kept
// the face at 37.6 dB on the live camera at 19 KiB/s; 40 and 60 left
// the face smeared).
func ptsSame(q int) int {
	d := 100 - max(0, min(100, q))
	return 1 + d*d*24/10000
}

func ptsNear(q int) int { return max(1, ptsSame(q)*3/2) }

// A point goes when earlier points cover ptsGone/ptsGoneOf of its pixels
// in the frame.
const ptsGone, ptsGoneOf = 9, 10

const (
	ptsR     = 8    // a point's shift found within ptsR pixels
	ptsViews = 4096 // the call's palette of 8 x 8s
	ptsLocal = 16   // a view seen within this of an 8 x 8 is near it
	// ptsNearViews is how many of the views near are looked at.
	ptsNearViews = 16
	// ptsMoveGain: a point moves when its difference moved is at most this
	// share of staying's (the camera's noise made still points tremble).
	ptsMoveGain = 0.9
	ptsMin      = 8 // the smallest area's side (the cover's cell)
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

// ptsView is an 8 x 8 of the palette: its pixels, its means (to look it
// up), where it was last seen, its hits.
type ptsView struct {
	pix  [3][64]byte
	mean [3]int
	x, y int
	hits uint32
	used int
}

type ptsPoint struct {
	x, y   int      // the area's box's top left
	bw, bh int      // the box
	m      []uint64 // the area in its box (nil: all of it; points joined)
	ox, oy int      // before this frame's move
	mx, my int      // its last shift (the encoder's guess)
	mode   int
}

// has is whether (i, j) of p's box is its area's.
func (p *ptsPoint) has(i, j int) bool { return p.m == nil || expBit(p.m, j*p.bw+i) }

type ptsModels struct {
	carve  [2]bitModel // an 8 x 8 of a joined point dropped (by whether the one before was)
	same   [2]bitModel // the shift as the point's before (by whether that one's was)
	keep   [2]bitModel // the area as moved (by whether the point before's was)
	view   [1]bitModel // a view of the palette (else a new one)
	local  [1]bitModel // the view among those seen near (else among all)
	lidx   [8][2]bitModel
	gidx   [17][2]bitModel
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
	resetBitModels(m.local[:])
	for i := range m.lidx {
		resetBitModels(m.lidx[i][:])
	}
	for i := range m.gidx {
		resetBitModels(m.gidx[i][:])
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
	marks      []ptsMark        // this frame's 8 x 8s from palettes and new (the outline's)
	pal        []ptsView        // the call's palette of 8 x 8s
	own        []int32          // this frame: the 8 x 8 (its number) that took each pixel
	blocks     int32            // this frame's 8 x 8s numbered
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
	st.pal = nil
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
		for j := i + 1; j < n; j++ {
			b := &st.pts[j]
			if a.mx != b.mx || a.my != b.my ||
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

// carve drops the 8 x 8s of joined point p (its box's) that drop says
// (the encoder's: those moving no longer with it; sent).
func (st *ptsState) carve(p *ptsPoint, drop func(bi, bj int) bool) []ptsPoint {
	if p.m == nil {
		return nil
	}
	gw, gh := (p.bw+7)/8, (p.bh+7)/8
	dropped := make([]bool, gw*gh)
	for bj := 0; bj < p.bh; bj += 8 {
		for bi := 0; bi < p.bw; bi += 8 {
			any := false
			for j := bj; j < min(p.bh, bj+8) && !any; j++ {
				for i := bi; i < min(p.bw, bi+8); i++ {
					if p.has(i, j) {
						any = true
						break
					}
				}
			}
			if any && drop(bi, bj) {
				dropped[(bj/8)*gw+bi/8] = true
			}
		}
	}
	// All the dropped one point (the pieces apart, each its own, left a
	// hundred points on a face's edge): its box around them, its area
	// p's there, at p's place before the move.
	var out []ptsPoint
	var piece []int
	for k := range dropped {
		if dropped[k] {
			piece = append(piece, k)
		}
	}
	if len(piece) > 0 {
		x0, y0, x1, y1 := gw, gh, 0, 0
		for _, k := range piece {
			x0, y0, x1, y1 = min(x0, k%gw), min(y0, k/gw), max(x1, k%gw+1), max(y1, k/gw+1)
		}
		bx, by := x0*8, y0*8
		bw, bh := min(p.bw, x1*8)-bx, min(p.bh, y1*8)-by
		q := ptsPoint{x: p.ox + bx, y: p.oy + by, bw: bw, bh: bh, m: make([]uint64, (bw*bh+63)/64), ox: p.ox + bx, oy: p.oy + by, mx: p.mx, my: p.my}
		for _, k := range piece {
			bi, bj := (k%gw)*8, (k/gw)*8
			for j := bj; j < min(p.bh, bj+8); j++ {
				for i := bi; i < min(p.bw, bi+8); i++ {
					if p.has(i, j) {
						kk := j*p.bw + i
						p.m[kk>>6] &^= 1 << (kk & 63)
						expSet(q.m, (j-by)*bw+i-bx)
					}
				}
			}
		}
		out = append(out, q)
	}
	return out
}

func clampInt(v, lo, hi int) int { return max(lo, min(hi, v)) }

// kept is the pixel (i, j) of p's area as moved: the frame before's at
// its place before (the frame's edge where it is off it).
func (st *ptsState) kept(p *ptsPoint, c, i, j int) byte {
	return st.ref[c][clampInt(p.oy+j, 0, st.h-1)*st.w+clampInt(p.ox+i, 0, st.w-1)]
}

// claim numbers the 8 x 8 at (bi, bj) of p's box and gives it the
// pixels of p's area in the frame no 8 x 8 took before this frame (the
// first point takes a pixel others cover too: one sends it); how many.
func (st *ptsState) claim(p *ptsPoint, bi, bj int) (int32, int) {
	id := st.blocks
	st.blocks++
	n := 0
	for j := bj; j < min(p.bh, bj+8); j++ {
		for i := bi; i < min(p.bw, bi+8); i++ {
			if x, y := p.x+i, p.y+j; p.has(i, j) && x >= 0 && y >= 0 && x < st.w && y < st.h && st.own[y*st.w+x] < 0 {
				st.own[y*st.w+x] = id
				n++
			}
		}
	}
	return id, n
}

// claimStart starts a frame's claims.
func (st *ptsState) claimStart() {
	if len(st.own) != st.w*st.h {
		st.own = make([]int32, st.w*st.h)
	}
	for i := range st.own {
		st.own[i] = -1
	}
	st.blocks = 0
	st.marks = st.marks[:0]
}

// paintBlock draws the pixels 8 x 8 id took (of p's box at (bi, bj)):
// got's.
func (st *ptsState) paintBlock(p *ptsPoint, bi, bj int, id int32, got func(i, j int) [3]byte) {
	for j := bj; j < min(p.bh, bj+8); j++ {
		for i := bi; i < min(p.bw, bi+8); i++ {
			if x, y := p.x+i, p.y+j; x >= 0 && y >= 0 && x < st.w && y < st.h && st.own[y*st.w+x] == id {
				c := got(i, j)
				k := y*st.w + x
				st.canvas[0][k], st.canvas[1][k], st.canvas[2][k] = c[0], c[1], c[2]
			}
		}
	}
}

// keptAt is pixel (i, j) of p's box as moved.
func (st *ptsState) keptAt(p *ptsPoint) func(i, j int) [3]byte {
	return func(i, j int) [3]byte {
		return [3]byte{st.kept(p, 0, i, j), st.kept(p, 1, i, j), st.kept(p, 2, i, j)}
	}
}

// viewAt is pixel (i, j) of p's box from view vw put on its 8 x 8 at
// (bi, bj).
func viewAt(vw *ptsView, bi, bj int) func(i, j int) [3]byte {
	return func(i, j int) [3]byte {
		k := (j-bj)*8 + i - bi
		return [3]byte{vw.pix[0][k], vw.pix[1][k], vw.pix[2][k]}
	}
}

// near is the palette's views seen within ptsLocal of (x, y), in its
// order.
//
// At most ptsNearViews of them, the last used first (each new 8 x 8
// joins the palette: hundreds piled up at a place, the index 8-9 bits).
func (st *ptsState) near(x, y int) []int {
	var l []int
	for i := range st.pal {
		if v := &st.pal[i]; absInt(v.x-x) <= ptsLocal && absInt(v.y-y) <= ptsLocal {
			l = append(l, i)
		}
	}
	sort.SliceStable(l, func(a, b int) bool { return st.pal[l[a]].used > st.pal[l[b]].used })
	if len(l) > ptsNearViews {
		l = l[:ptsNearViews]
	}
	return l
}

// use marks view i hit at (x, y).
func (st *ptsState) use(i, x, y int) {
	v := &st.pal[i]
	v.hits++
	v.used, v.x, v.y = st.frame, x, y
}

// addView puts v in the palette (when full, in place of the fewest hits,
// the oldest of those).
func (st *ptsState) addView(v ptsView) {
	v.used = st.frame
	for c := range v.pix {
		s := 0
		for _, b := range v.pix[c] {
			s += int(b)
		}
		v.mean[c] = s / 64
	}
	if len(st.pal) < ptsViews {
		st.pal = append(st.pal, v)
		return
	}
	k := 0
	for i := range st.pal {
		if x := &st.pal[i]; x.hits < st.pal[k].hits || x.hits == st.pal[k].hits && x.used < st.pal[k].used {
			k = i
		}
	}
	st.pal[k] = v
}

// ptsMark is an 8 x 8 drawn this frame from a palette or new: its top
// left in the frame.
type ptsMark struct{ x, y, mode int }

// A new 8 x 8: point k's at (bi, bj) of its box.
type ptsBlock struct {
	k, bi, bj int
	id        int32
}

// ptsAtlas is the size of the atlas of n new 8 x 8s (16 a row).
func ptsAtlas(n int) (cols, aw, ah int) {
	cols = min(n, 16)
	return cols, cols * 8, (n + cols - 1) / cols * 8
}

// fromAtlas draws the new 8 x 8s from the atlas (decoded, aw wide) and
// puts them in the palette.
func (st *ptsState) fromAtlas(news []ptsBlock, got [3][]byte, cols, aw int) {
	for s, b := range news {
		ax, ay := (s%cols)*8-b.bi, (s/cols)*8-b.bj
		p := &st.pts[b.k]
		var v ptsView
		for c := range v.pix {
			for j := 0; j < 8; j++ {
				copy(v.pix[c][j*8:j*8+8], got[c][(ay+b.bj+j)*aw+ax+b.bi:])
			}
		}
		v.x, v.y = p.x+b.bi, p.y+b.bj
		st.addView(v)
		st.marks = append(st.marks, ptsMark{p.x + b.bi, p.y + b.bj, ptsNew})
		st.paintBlock(p, b.bi, b.bj, b.id, func(i, j int) [3]byte {
			k := (ay+j)*aw + ax + i
			return [3]byte{got[0][k], got[1][k], got[2][k]}
		})
	}
}

// picture is the canvas in RGB.
func (st *ptsState) picture() *image.RGBA {
	w := st.w
	for row := 0; row < st.h; row++ {
		ycc2rgba(st.canvas[0][row*w:(row+1)*w], st.canvas[1][row*w:(row+1)*w], st.canvas[2][row*w:(row+1)*w], st.img.Pix[row*st.img.Stride:row*st.img.Stride+4*w])
	}
	return st.img
}

func ptsEncodeIdx(e *ctxEncoder, models [][2]bitModel, idx, n int) {
	prev := 0
	for b := bits.Len(uint(n-1)) - 1; b >= 0; b-- {
		bit := (idx >> b) & 1
		e.encode(&models[min(b, len(models)-1)][prev], uint32(bit))
		prev = bit
	}
}

func ptsDecodeIdx(d *ctxDecoder, models [][2]bitModel, n int) int {
	prev, idx := 0, 0
	for b := bits.Len(uint(n-1)) - 1; b >= 0; b-- {
		bit := int(d.decode(&models[min(b, len(models)-1)][prev]))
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
	// Moving is how many points moved this frame.
	Moving int
	// Parts is the last frame's bytes by part (estimated from the coded
	// bits): PtsShifts, PtsDropped, PtsFlags, PtsIndices, PtsNewViews.
	Parts [5]float64
	// JPEGQuality codes the new views at this JPEG quality (1-100; 0:
	// ptsJPEG).
	JPEGQuality int
	// NoSkip codes every frame, a still one too (to compare).
	NoSkip bool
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
	still := best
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
			if (bx != 0 || by != 0) && best > still*ptsMoveGain {
				return 0, 0
			}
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

// still is whether the frame is within tol of the picture shown in every
// 8 x 8 of the frame (a pixel's mean |dY|+|dCb|+|dCr|).
func (v *PtsEncoder) still(tol int) bool {
	st := &v.st
	w, h := st.w, st.h
	for by := 0; by < h; by += 8 {
		for bx := 0; bx < w; bx += 8 {
			d, n := 0, 0
			for y := by; y < min(h, by+8); y++ {
				for x := bx; x < min(w, bx+8); x++ {
					k := y*w + x
					d += colDist([3]byte{st.canvas[0][k], st.canvas[1][k], st.canvas[2][k]}, [3]byte{v.full[0][k], v.full[1][k], v.full[2][k]})
					n++
				}
			}
			if d > tol*n {
				return false
			}
		}
	}
	return true
}

// Encode codes frame at quality q (0-100); a frame with nothing to send
// is empty.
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
	v.Carved, v.Moving = 0, 0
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
	// A frame within same of the one shown in every 8 x 8: nothing sent,
	// nothing changed (the receiver keeps showing it).
	if st.frame > 0 && !v.NoSkip && v.still(ptsSame(q)) {
		v.Points, v.Kept, v.FromViews, v.New, v.Carved = len(st.pts), 0, 0, 0, 0
		return nil, nil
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
		if dx != 0 || dy != 0 {
			v.Moving++
		}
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
	// The joined points' 8 x 8s moving no longer with them split off,
	// each piece of them one point carrying its pixels, its own shift.
	statsCat = statPtsCarve
	wasCarve := 0
	var pieces []ptsPoint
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
			pieces = append(pieces, q)
		}
	}
	st.pts = append(st.pts, pieces...)
	// The points left and the new.
	st.settle()
	// The contents, an 8 x 8 of a point's box at a time: kept as moved,
	// a view of its palette there, or new (the frame's new 8 x 8s one
	// JPEG); a point with a new one takes its area as shown as a view.
	v.Points, v.Kept, v.FromViews, v.New, v.Views = len(st.pts), 0, 0, 0, 0
	diff := func(p *ptsPoint, bi, bj int, id int32, got func(i, j int) [3]byte) int {
		d := 0
		for j := bj; j < min(p.bh, bj+8); j++ {
			for i := bi; i < min(p.bw, bi+8); i++ {
				if x, y := p.x+i, p.y+j; x >= 0 && y >= 0 && x < w && y < h && st.own[y*w+x] == id {
					d += colDist(got(i, j), px(x, y))
				}
			}
		}
		return d
	}
	var news []ptsBlock
	st.claimStart()
	wasKeep := 0
	for k := range st.pts {
		p := &st.pts[k]
		p.mode = ptsKeep
		kept := st.keptAt(p)
		for bj := 0; bj < p.bh; bj += 8 {
			for bi := 0; bi < p.bw; bi += 8 {
				id, n := st.claim(p, bi, bj)
				if n == 0 {
					continue
				}
				dk := diff(p, bi, bj, id, kept)
				keep := dk <= same*n
				bv, bd := -1, 0
				if !keep {
					// The palette's nearest within near (its means first: a
					// pixel's mean difference is at least theirs).
					var fm [3]int
					for j := bj; j < min(p.bh, bj+8); j++ {
						for i := bi; i < min(p.bw, bi+8); i++ {
							if x, y := p.x+i, p.y+j; x >= 0 && y >= 0 && x < w && y < h && st.own[y*w+x] == id {
								c := px(x, y)
								fm[0], fm[1], fm[2] = fm[0]+int(c[0]), fm[1]+int(c[1]), fm[2]+int(c[2])
							}
						}
					}
					for c := range fm {
						fm[c] /= n
					}
					// Only the views seen near (the whole palette's search
					// halved the frames a second; nothing gained).
					for _, vi := range st.near(p.x+bi, p.y+bj) {
						vw := &st.pal[vi]
						if absInt(vw.mean[0]-fm[0])+absInt(vw.mean[1]-fm[1])+absInt(vw.mean[2]-fm[2]) > near {
							continue
						}
						if d := diff(p, bi, bj, id, viewAt(vw, bi, bj)); d <= near*n && (bv < 0 || d < bd) {
							bv, bd = vi, d
						}
					}
					// As moved, when the view found is no nearer: no view
					// swapped in for the camera's noise (with none found, as
					// moved within near instead of new, tried 2026-11-22: the
					// picture stale, q20 -5.7 dB).
					if bv >= 0 && dk <= bd {
						keep, bv = true, -1
					}
				}
				statsCat = statPtsKeep
				e.encode(&m.keep[wasKeep], b2u(keep))
				wasKeep = int(b2u(keep))
				if keep {
					v.Kept++
					st.paintBlock(p, bi, bj, id, kept)
					continue
				}
				if len(st.pal) > 0 {
					e.encode(&m.view[0], b2u(bv >= 0))
				}
				if bv >= 0 {
					statsCat = statPtsIdx
					local := st.near(p.x+bi, p.y+bj)
					at := -1
					for i, x := range local {
						if x == bv {
							at = i
						}
					}
					if len(local) > 0 {
						e.encode(&m.local[0], b2u(at >= 0))
					}
					if at >= 0 {
						ptsEncodeIdx(e, m.lidx[:], at, len(local))
					} else {
						ptsEncodeIdx(e, m.gidx[:], bv, len(st.pal))
					}
					v.FromViews++
					p.mode = max(p.mode, ptsFromView)
					st.marks = append(st.marks, ptsMark{p.x + bi, p.y + bj, ptsFromView})
					st.paintBlock(p, bi, bj, id, viewAt(&st.pal[bv], bi, bj))
					st.use(bv, p.x+bi, p.y+bj)
					continue
				}
				p.mode = ptsNew
				news = append(news, ptsBlock{k, bi, bj, id})
			}
		}
	}
	if len(news) > 0 {
		v.New = len(news)
		cols, aw, ah := ptsAtlas(len(news))
		var pix [3][]byte
		for c := range pix {
			pix[c] = make([]byte, aw*ah)
			for i := range pix[c] {
				pix[c][i] = 128
			}
		}
		for s, b := range news {
			p := &st.pts[b.k]
			ax, ay := (s%cols)*8, (s/cols)*8
			for j := 0; j < 8; j++ {
				for i := 0; i < 8; i++ {
					c := px(p.x+b.bi+i, p.y+b.bj+j)
					for ch := range pix {
						pix[ch][(ay+j)*aw+ax+i] = c[ch]
					}
				}
			}
		}
		mask := st.mask(aw, ah)
		body, err := st.coders.pack(aw, ah, mask, &pix, q, ExpJPEG)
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
		im, err := st.coders.unpack(body, aw, ah, q, ExpJPEG)
		if err != nil {
			return nil, err
		}
		st.fromAtlas(news, expGather(im, aw, ah, mask), cols, aw)
	}
	st.join()
	v.Views = len(st.pal)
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
	if len(data) == 0 && v.st.img != nil {
		return v.st.img, nil // nothing changed
	}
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
	var pieces []ptsPoint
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
			pieces = append(pieces, q)
		}
	}
	st.pts = append(st.pts, pieces...)
	st.settle()
	var news []ptsBlock
	st.claimStart()
	wasKeep := 0
	for k := range st.pts {
		pt := &st.pts[k]
		pt.mode = ptsKeep
		kept := st.keptAt(pt)
		for bj := 0; bj < pt.bh; bj += 8 {
			for bi := 0; bi < pt.bw; bi += 8 {
				id, n := st.claim(pt, bi, bj)
				if n == 0 {
					continue
				}
				keep := d.decode(&m.keep[wasKeep]) == 1
				wasKeep = int(b2u(keep))
				if keep {
					st.paintBlock(pt, bi, bj, id, kept)
					continue
				}
				if len(st.pal) > 0 && d.decode(&m.view[0]) == 1 {
					local := st.near(pt.x+bi, pt.y+bj)
					var vi int
					if len(local) > 0 && d.decode(&m.local[0]) == 1 {
						at := ptsDecodeIdx(d, m.lidx[:], len(local))
						if at >= len(local) {
							return nil, fmt.Errorf("pts: a view out of range")
						}
						vi = local[at]
					} else {
						vi = ptsDecodeIdx(d, m.gidx[:], len(st.pal))
					}
					if vi >= len(st.pal) {
						return nil, fmt.Errorf("pts: a view out of range")
					}
					pt.mode = max(pt.mode, ptsFromView)
					st.marks = append(st.marks, ptsMark{pt.x + bi, pt.y + bj, ptsFromView})
					st.paintBlock(pt, bi, bj, id, viewAt(&st.pal[vi], bi, bj))
					st.use(vi, pt.x+bi, pt.y+bj)
					continue
				}
				pt.mode = ptsNew
				news = append(news, ptsBlock{k, bi, bj, id})
			}
		}
	}
	if len(news) > 0 {
		n := 0
		for b := 3; b >= 0; b-- {
			n |= expByte(nil, d, &m.jlen[b], 0) << (8 * b)
		}
		if n <= 0 || n > 1<<22 {
			return nil, fmt.Errorf("pts: a bad atlas")
		}
		body := make([]byte, n)
		for i := range body {
			body[i] = byte(expByte(nil, d, &m.jbyte, 0))
		}
		cols, aw, ah := ptsAtlas(len(news))
		im, err := st.coders.unpack(body, aw, ah, q, ExpJPEG)
		if err != nil {
			return nil, err
		}
		st.fromAtlas(news, expGather(im, aw, ah, st.mask(aw, ah)), cols, aw)
	}
	st.join()
	if err := d.err(); err != nil {
		return nil, err
	}
	return st.picture(), nil
}

// Shown is the decoder's canvas (Y, Cb, Cr).
func (v *PtsDecoder) Shown() [3][]byte { return v.st.canvas }

// Outlined is the last picture k times larger: the points' areas' edges
// yellow, this frame's 8 x 8s from their palettes green and new magenta
// (squares).
// Display only.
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
	yellow := [4]byte{255, 255, 0, 255}
	for _, p := range st.pts {
		for j := 0; j < p.bh; j++ {
			for i := 0; i < p.bw; i++ {
				if !p.has(i, j) {
					continue
				}
				if i == 0 || !p.has(i-1, j) {
					for t := 0; t < k; t++ {
						set((p.x+i)*k, (p.y+j)*k+t, yellow)
					}
				}
				if j == 0 || !p.has(i, j-1) {
					for t := 0; t < k; t++ {
						set((p.x+i)*k+t, (p.y+j)*k, yellow)
					}
				}
			}
		}
	}
	// Each point: its area's centre.
	for _, p := range st.pts {
		cx, cy := (p.x+p.bw/2)*k, (p.y+p.bh/2)*k
		for j := -1; j <= 1; j++ {
			for i := -1; i <= 1; i++ {
				set(cx+i, cy+j, yellow)
			}
		}
	}
	for _, mk := range st.marks {
		c := [4]byte{0, 255, 0, 255}
		if mk.mode == ptsNew {
			c = [4]byte{255, 0, 255, 255}
		}
		x0, y0, z := mk.x*k, mk.y*k, 8*k
		for i := 0; i < z; i++ {
			set(x0+i, y0, c)
			set(x0+i, y0+z-1, c)
			set(x0, y0+i, c)
			set(x0+z-1, y0+i, c)
		}
	}
	return o
}
