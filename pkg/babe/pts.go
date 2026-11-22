package babe

import (
	"encoding/binary"
	"fmt"
	"image"
	"math/bits"
)

// Babe pts (experimental; the user's idea, 2026-11-22): video as points
// that move and carry their areas. The first frame is cut into points on
// a grid (a step of ptsStep(q) pixels, at full size), each with the
// square around it. Each frame every point moves (its shift sent: often
// as the point's before it), its area carried along from the frame shown;
// where the area changed beyond moving, the point's own palette of views
// (a view: its area's pixels, learnt on both sides alike, nothing of it
// sent) gives one by its index, else a new view goes (JPEG without its
// header) and joins the palette. Points keep a cell of the grid each (its
// centre's; the earlier keeps it, the later goes); where a cell is left
// without one a point is born. Both sides do the same from what is sent.
//
// A frame: ptsMagic, the width and height (uvarints), the quality (a
// byte), then by adaptive binary models: every point's shift, then every
// point's content (kept as moved, a view of its palette, a new view).

const ptsMagic = "BP1"

const (
	ptsR     = 8  // a point's shift found within ptsR pixels
	ptsViews = 16 // a point's palette of views
)

// ptsStep is the grid's step (a point's area's side) at q: 8 at q100, 32
// at q0 (a multiple of JPEG's 8).
func ptsStep(q int) int { return 8 * (1 + (100-max(0, min(100, q)))*3/100) }

// What a point's area is this frame.
const (
	ptsKeep = iota // its pixels moved with it
	ptsFromView
	ptsNew
)

type ptsView struct {
	pix  [3][]byte // s x s
	hits uint32
	used int
}

type ptsPoint struct {
	x, y   int // the area's top left
	ox, oy int // before this frame's move
	views  []ptsView
	mode   int
}

type ptsModels struct {
	same   [2]bitModel // the shift as the point's before (by whether that one's was)
	keep   [2]bitModel // the area as moved (by whether the point before's was)
	view   [1]bitModel // a view of the palette (else a new one)
	idx    [4][2]bitModel
	dx, dy wideModel
	jlen   [4][256]bitModel
	jbyte  [256]bitModel
}

func newPtsModels() *ptsModels {
	m := &ptsModels{}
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
	for _, s := range []*wideModel{&m.dx, &m.dy} {
		s.zero, s.sign = bitModel{prob: 1 << 15}, bitModel{prob: 1 << 15}
		resetBitModels(s.unary[:])
	}
	return m
}

// ptsState is what both sides keep.
type ptsState struct {
	w, h, s int
	canvas  [3][]byte // shown (Y, Cb, Cr, 4:4:4)
	ref     [3][]byte // the frame before's, the moves' source
	pts     []ptsPoint
	frame   int
	full    []uint64 // a whole s x s mask
	coders  expCoders
	img     *image.RGBA
	out     *image.RGBA
}

func (st *ptsState) start(w, h, s int) {
	if st.w == w && st.h == h && st.s == s {
		return
	}
	st.w, st.h, st.s = w, h, s
	for c := range st.canvas {
		st.canvas[c] = make([]byte, w*h)
		for i := range st.canvas[c] {
			st.canvas[c][i] = 128
		}
		st.ref[c] = make([]byte, w*h)
	}
	st.pts = nil
	st.full = make([]uint64, (s*s+63)/64)
	for i := 0; i < s*s; i++ {
		expSet(st.full, i)
	}
	st.img = image.NewRGBA(image.Rect(0, 0, w, h))
}

// settle keeps a point a cell of the grid (its centre's: the earlier
// keeps it, the later goes, as one off the frame) and gives each cell
// left without one a new point.
func (st *ptsState) settle() {
	s := st.s
	gw, gh := (st.w+s-1)/s, (st.h+s-1)/s
	owned := make([]bool, gw*gh)
	live := st.pts[:0]
	for _, p := range st.pts {
		cx, cy := p.x+s/2, p.y+s/2
		if cx < 0 || cy < 0 || cx >= st.w || cy >= st.h {
			continue
		}
		k := (cy/s)*gw + cx/s
		if owned[k] {
			continue
		}
		owned[k] = true
		live = append(live, p)
	}
	st.pts = live
	for k, o := range owned {
		if !o {
			x, y := (k%gw)*s, (k/gw)*s
			st.pts = append(st.pts, ptsPoint{x: x, y: y, ox: x, oy: y})
		}
	}
}

func clampInt(v, lo, hi int) int { return max(lo, min(hi, v)) }

// kept is the pixel (i, j) of p's area as moved: the frame before's at
// its place before (the frame's edge where it is off it).
func (st *ptsState) kept(p *ptsPoint, c, i, j int) byte {
	return st.ref[c][clampInt(p.oy+j, 0, st.h-1)*st.w+clampInt(p.ox+i, 0, st.w-1)]
}

// paint draws p's area: as moved (view nil) or the view's pixels.
func (st *ptsState) paint(p *ptsPoint, v *ptsView) {
	s := st.s
	for j := 0; j < s; j++ {
		y := p.y + j
		if y < 0 || y >= st.h {
			continue
		}
		for i := 0; i < s; i++ {
			x := p.x + i
			if x < 0 || x >= st.w {
				continue
			}
			for c := 0; c < 3; c++ {
				if v == nil {
					st.canvas[c][y*st.w+x] = st.kept(p, c, i, j)
				} else {
					st.canvas[c][y*st.w+x] = v.pix[c][j*s+i]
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
	// new views; the views all the palettes hold.
	Points, Kept, FromViews, New, Views int
}

// PtsDecoder decodes Babe pts.
type PtsDecoder struct {
	st ptsState
}

// Encode codes frame at quality q (0-100).
func (v *PtsEncoder) Encode(frame *image.YCbCr, q int) ([]byte, error) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	st := &v.st
	st.start(w, h, ptsStep(q))
	s := st.s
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
	for c := range st.ref {
		copy(st.ref[c], st.canvas[c])
	}
	e := newCtxEncoder(make([]byte, 0, 4096))
	m := newPtsModels()
	// The shifts: each point's area (as shown) found in the frame, the
	// least luma difference a pixel (every other pixel) within ptsR.
	pdx, pdy, wasSame := 0, 0, 0
	for k := range st.pts {
		p := &st.pts[k]
		bestDx, bestDy, best := 0, 0, -1.0
		for dy := -ptsR; dy <= ptsR; dy++ {
			for dx := -ptsR; dx <= ptsR; dx++ {
				sad, n := 0, 0
				for j := 0; j < s; j += 2 {
					y := p.y + dy + j
					if y < 0 || y >= h {
						continue
					}
					sy := clampInt(p.y+j, 0, h-1) * w
					for i := 0; i < s; i += 2 {
						x := p.x + dx + i
						if x < 0 || x >= w {
							continue
						}
						sad += absInt(int(st.ref[0][sy+clampInt(p.x+i, 0, w-1)]) - int(v.full[0][y*w+x]))
						n++
					}
				}
				if n == 0 {
					continue
				}
				// Ties (and near: a 32nd) to the smaller move.
				f := float64(sad) / float64(n) * (1 + float64(absInt(dx)+absInt(dy))/512)
				if best < 0 || f < best {
					bestDx, bestDy, best = dx, dy, f
				}
			}
		}
		same := bestDx == pdx && bestDy == pdy
		e.encode(&m.same[wasSame], b2u(same))
		if !same {
			m.dx.encode(e, bestDx)
			m.dy.encode(e, bestDy)
		}
		wasSame = int(b2u(same))
		pdx, pdy = bestDx, bestDy
		p.ox, p.oy = p.x, p.y
		p.x, p.y = p.x+bestDx, p.y+bestDy
	}
	st.settle()
	// The contents.
	same, near := expSame(q), expNear(q)
	wasKeep := 0
	v.Points, v.Kept, v.FromViews, v.New, v.Views = len(st.pts), 0, 0, 0, 0
	px := func(x, y int) [3]byte {
		i := clampInt(y, 0, h-1)*w + clampInt(x, 0, w-1)
		return [3]byte{v.full[0][i], v.full[1][i], v.full[2][i]}
	}
	for k := range st.pts {
		p := &st.pts[k]
		// As moved: within same of the frame (a pixel's mean)?
		d, n := 0, 0
		for j := 0; j < s; j++ {
			for i := 0; i < s; i++ {
				if x, y := p.x+i, p.y+j; x >= 0 && y >= 0 && x < w && y < h {
					d += colDist([3]byte{st.kept(p, 0, i, j), st.kept(p, 1, i, j), st.kept(p, 2, i, j)}, px(x, y))
					n++
				}
			}
		}
		keep := d <= same*n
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
			d := 0
			for j := 0; j < s; j++ {
				for i := 0; i < s; i++ {
					if x, y := p.x+i, p.y+j; x >= 0 && y >= 0 && x < w && y < h {
						d += colDist([3]byte{vw.pix[0][j*s+i], vw.pix[1][j*s+i], vw.pix[2][j*s+i]}, px(x, y))
					}
				}
			}
			if d <= near*n && (bv < 0 || d < bd) {
				bv, bd = vi, d
			}
		}
		if len(p.views) > 0 {
			e.encode(&m.view[0], b2u(bv >= 0))
		}
		if bv >= 0 {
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
			pix[c] = make([]byte, s*s)
		}
		for j := 0; j < s; j++ {
			for i := 0; i < s; i++ {
				c := px(p.x+i, p.y+j)
				pix[0][j*s+i], pix[1][j*s+i], pix[2][j*s+i] = c[0], c[1], c[2]
			}
		}
		body, err := st.coders.pack(s, s, st.full, &pix, q, ExpJPEG)
		if err != nil {
			return nil, err
		}
		for b := 3; b >= 0; b-- {
			expByte(e, nil, &m.jlen[b], (len(body)>>(8*b))&255)
		}
		for _, c := range body {
			expByte(e, nil, &m.jbyte, int(c))
		}
		im, err := st.coders.unpack(body, s, s, q, ExpJPEG)
		if err != nil {
			return nil, err
		}
		vi := st.addView(p, ptsView{pix: expGather(im, s, s, st.full)})
		p.mode = ptsNew
		v.New++
		st.paint(p, &p.views[vi])
	}
	for _, p := range st.pts {
		v.Views += len(p.views)
	}
	out := []byte(ptsMagic)
	out = binary.AppendUvarint(out, uint64(w))
	out = binary.AppendUvarint(out, uint64(h))
	out = append(out, byte(q))
	return append(out, e.finishShort()...), nil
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
	if err != nil || w == 0 || h == 0 || p >= len(data) {
		return nil, fmt.Errorf("pts: a bad header")
	}
	q := int(data[p])
	p++
	st := &v.st
	st.start(w, h, ptsStep(q))
	s := st.s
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
		pt.ox, pt.oy = pt.x, pt.y
		pt.x, pt.y = pt.x+dx, pt.y+dy
	}
	st.settle()
	wasKeep := 0
	for k := range st.pts {
		pt := &st.pts[k]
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
		im, err := st.coders.unpack(body, s, s, q, ExpJPEG)
		if err != nil {
			return nil, err
		}
		vi := st.addView(pt, ptsView{pix: expGather(im, s, s, st.full)})
		pt.mode = ptsNew
		st.paint(pt, &pt.views[vi])
	}
	if err := d.err(); err != nil {
		return nil, err
	}
	return st.picture(), nil
}

// Shown is the decoder's canvas (Y, Cb, Cr).
func (v *PtsDecoder) Shown() [3][]byte { return v.st.canvas }

// Outlined is the last picture k times larger with each point's area
// outlined (its top and left edges): yellow kept as moved, green a view
// of its palette, magenta a new view. Display only.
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
		for i := 0; i < st.s*k; i++ {
			set(p.x*k+i, p.y*k, c)
			set(p.x*k, p.y*k+i, c)
		}
		// The point: its area's centre.
		for i := -1; i <= 1; i++ {
			for j := -1; j <= 1; j++ {
				set((p.x+st.s/2)*k+i, (p.y+st.s/2)*k+j, c)
			}
		}
	}
	return o
}
