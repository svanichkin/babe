package brushpaint

import (
	"math"
	"math/bits"
)

// Mesh: the picture is colour points placed by splitting: a square of Root
// pixels is cut in four while the fill between its corners misses by more
// than the price of a byte (LambdaMin: the quality) would pay for, down to
// Min pixels: big cells on a flat background, small ones on edges and
// detail. A cell is filled by blending its corners' colours (bilinear; with
// the points of smaller neighbours on its sides, by triangles from its first
// corner, so no seam). The places are the tree's, a bit a cell.
//
// The points are anchors: kept from frame to frame, they move with the
// picture (the motion field), the cells bending, their points staying. A
// cell folded or stretched too far has its root square split afresh (sent
// again); a cell whose error grows is split in the frame. Else a frame
// sends new colours of the points whose colour is off, the most error first,
// while a byte takes away LambdaMin of error. Counts in exp-Golomb codes:
// which points or cells as gaps, colours as differences.
type Mesh struct {
	LambdaMin float64 // the error a byte must take away at the least (the quality)
	MaxB      int     // bytes a frame at most
	Motion    bool
	Root, Min int // 0: 32, 2

	w, h, nrx, nry int
	vw, vh         int // the tree's space: nrx x Root by nry x Root
	pts            []mpoint
	key            map[int]int // a home place's point
	leaves         [][]mleaf   // by root
	t, sm, c       [3][]float64
	prevY          []float64
	pw             []mweight // pixel -> up to 4 points and weights
	sup            []int32   // the points' pixels: CSR over pw
	supAt          []int32
	started        bool
	lastLambda     float64
	madeAt         float64 // the least price the points were placed for
	newMark        byte    // the mark new points get
}

type mpoint struct {
	hx, hy int     // home, in the tree's space
	x, y   float64 // place now, in pixels
	col    [3]float64
	refs   int
	mark   byte // what it did this frame (Mark*)
}

// What a point did in a frame (Marks).
const (
	MarkStill   = iota // nothing
	MarkMoved          // moved with the picture, its colour kept
	MarkFixed          // a new colour sent
	MarkSplit          // new: a cell split
	MarkRebuilt        // new or put home: its root square split afresh
	MarkRefresh        // drawn again once the motion stopped (Blue's refresh)
	MarkTrack          // a tracking point: its motion measured (Blue)
)

// Mark: a point and what it did this frame.
type Mark struct {
	X, Y float64
	Kind byte
}

// Marks: the frame's points and what each did.
func (m *Mesh) Marks() []Mark {
	out := make([]Mark, len(m.pts))
	for i, p := range m.pts {
		out[i] = Mark{p.x, p.y, p.mark}
	}
	return out
}

type mleaf struct {
	x0, y0, s int   // in the tree's space
	poly      []int // points around it, clockwise from the top left
}

type point struct{ x, y float64 }

type mweight struct {
	n int8
	p [6]int32
	w [6]float32
}

// add: w more to point p.
func (pw *mweight) add(p int32, w float64) {
	for e := int8(0); e < pw.n; e++ {
		if pw.p[e] == p {
			pw.w[e] += float32(w)
			return
		}
	}
	pw.p[pw.n], pw.w[pw.n] = p, float32(w)
	pw.n++
}

// MStats of a frame.
type MStats struct {
	Bytes, Points, Cells       int
	Fixed, Split, Rebuilt      int
	MotionBytes, Moved         int
	TreeBits, FixBits, NewBits int
	Lambda, PSNR               float64
}

func expGolomb(n uint) int { return 2*(bits.Len(n+1)-1) + 1 }

func sgolomb(d int) int {
	if d > 0 {
		return expGolomb(uint(2*d - 1))
	}
	return expGolomb(uint(-2 * d))
}

var colStep = [3]float64{4, 8, 8}

const splitBytes = 6.0 // a split's rough price (a bit, ~5 points' colours)

func (m *Mesh) px(hx, hy int) (float64, float64) {
	return float64(hx) * float64(m.w-1) / float64(m.vw), float64(hy) * float64(m.h-1) / float64(m.vh)
}

func (m *Mesh) pointAt(hx, hy int) int {
	if i, ok := m.key[hy*(m.vw+1)+hx]; ok {
		return i
	}
	return -1
}

// newPoint at a home place, placed at (x, y), its colour the frame's there
// sent as a difference from the canvas there.
func (m *Mesh) newPoint(hx, hy int, x, y float64, nb *int) int {
	if i := m.pointAt(hx, hy); i >= 0 {
		return i
	}
	ix, iy := max(0, min(m.w-1, int(math.Round(x)))), max(0, min(m.h-1, int(math.Round(y))))
	o := iy*m.w + ix
	var col [3]float64
	for k := 0; k < 3; k++ {
		lv := int(math.Round(m.sm[k][o] / colStep[k]))
		pl := int(math.Round(m.c[k][o] / colStep[k]))
		col[k] = math.Min(255, float64(lv)*colStep[k])
		*nb += sgolomb(lv - pl)
	}
	m.pts = append(m.pts, mpoint{hx: hx, hy: hy, x: x, y: y, col: col, mark: m.newMark})
	i := len(m.pts) - 1
	m.key[hy*(m.vw+1)+hx] = i
	return i
}

// Frame codes a frame and returns the canvas as the decoder has it.
func (m *Mesh) Frame(src [3][]byte, w, h int) ([3][]byte, MStats) {
	if w != m.w || h != m.h {
		*m = Mesh{LambdaMin: m.LambdaMin, MaxB: m.MaxB, Motion: m.Motion, Root: m.Root, Min: m.Min, w: w, h: h}
		if m.Root == 0 {
			m.Root = 32
		}
		if m.Min == 0 {
			m.Min = 2
		}
		m.nrx, m.nry = (w+m.Root-1)/m.Root, (h+m.Root-1)/m.Root
		m.vw, m.vh = m.nrx*m.Root, m.nry*m.Root
		for k := 0; k < 3; k++ {
			m.t[k], m.sm[k], m.c[k] = make([]float64, w*h), make([]float64, w*h), make([]float64, w*h)
		}
		m.prevY = make([]float64, w*h)
		m.pw = make([]mweight, w*h)
	}
	for k := 0; k < 3; k++ {
		for i := range m.t[k] {
			m.t[k][i] = float64(src[k][i])
		}
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				var s float64
				n := 0
				for yy := max(0, y-1); yy <= min(h-1, y+1); yy++ {
					for xx := max(0, x-1); xx <= min(w-1, x+1); xx++ {
						s += m.t[k][yy*w+xx]
						n++
					}
				}
				m.sm[k][y*w+x] = s / float64(n)
			}
		}
	}
	for i := range m.pts {
		m.pts[i].mark = MarkStill
	}
	// another quality: the points placed afresh for it (they only ever
	// get denser by themselves)
	if m.started && m.LambdaMin != m.madeAt {
		m.started, m.lastLambda = false, 0
	}
	var st MStats
	nb := 16 // the frame's counts
	lambda := 4e5
	if m.lastLambda > 0 {
		lambda = min(4e5, 16*m.lastLambda)
	}
	lmin := max(0.5, m.LambdaMin)
	if !m.started {
		m.pts, m.key = nil, map[int]int{}
		m.leaves = make([][]mleaf, m.nrx*m.nry)
		for k := 0; k < 3; k++ {
			clear(m.c[k])
		}
		for r := range m.leaves {
			m.rebuild(r, lmin, &nb, &st)
		}
		st.Rebuilt = 0
		m.started = true
		m.madeAt = m.LambdaMin
	} else if m.Motion {
		fx, fy, fnx, fny, mb := subField(m.t[0], m.prevY, w, h)
		moved := 0
		for n := range fx {
			if fx[n] != 0 || fy[n] != 0 {
				moved++
			}
		}
		st.MotionBytes, st.Moved = mb, moved
		if moved > 0 {
			for i := range m.pts {
				p := &m.pts[i]
				if p.hx == 0 || p.hy == 0 || p.hx == m.vw || p.hy == m.vh {
					continue // the frame's border stays
				}
				dx, dy := fieldAtF(fx, fy, fnx, fny, p.x, p.y)
				if math.Abs(dx) > 0.25 || math.Abs(dy) > 0.25 {
					p.mark = MarkMoved
				}
				p.x = math.Max(0, math.Min(float64(w-1), p.x+dx))
				p.y = math.Max(0, math.Min(float64(h-1), p.y+dy))
			}
			// roots with a folded or stretched cell: split afresh
			for pass := 0; pass < 4; pass++ {
				var bad []int
				for r := range m.leaves {
					for _, l := range m.leaves[r] {
						if m.bent(l) {
							bad = append(bad, r)
							break
						}
					}
				}
				if len(bad) == 0 {
					break
				}
				last := -1
				for _, r := range bad {
					nb += expGolomb(uint(r - last - 1))
					last = r
					m.rebuild(r, lambda, &nb, &st)
					st.Rebuilt++
				}
			}
		}
		nb += 8 * st.MotionBytes
	}
	copy(m.prevY, m.t[0])
	m.polygons()
	m.geometry()
	m.fix(&st, &nb, lambda, lmin)
	st.Bytes = (nb + 7) / 8
	st.Points = len(m.pts)
	for _, ls := range m.leaves {
		st.Cells += len(ls)
	}
	var out [3][]byte
	for k := 0; k < 3; k++ {
		out[k] = make([]byte, w*h)
		for i, x := range m.c[k] {
			out[k][i] = byte(math.Min(255, math.Max(0, math.Round(x))))
		}
	}
	var se float64
	for i := range m.t[0] {
		d := m.t[0][i] - float64(out[0][i])
		se += d * d
	}
	st.PSNR = 10 * math.Log10(255*255/math.Max(se/float64(w*h), 1e-9))
	return out, st
}

// rebuild: root r split afresh on this frame (a bit a cell), its points put
// home; new points' colours sent.
func (m *Mesh) rebuild(r int, lambda float64, nb *int, st *MStats) {
	rx, ry := (r%m.nrx)*m.Root, (r/m.nrx)*m.Root
	// its points home
	for i := range m.pts {
		p := &m.pts[i]
		if p.hx >= rx && p.hx <= rx+m.Root && p.hy >= ry && p.hy <= ry+m.Root {
			p.x, p.y = m.px(p.hx, p.hy)
			p.mark = MarkRebuilt
		}
	}
	m.leaves[r] = m.leaves[r][:0]
	m.newMark = MarkRebuilt
	before := *nb
	var cut func(x0, y0, s int)
	cut = func(x0, y0, s int) {
		if s > m.Min {
			*nb++
			if m.fillError(x0, y0, s) > lambda*splitBytes {
				h := s / 2
				cut(x0, y0, h)
				cut(x0+h, y0, h)
				cut(x0, y0+h, h)
				cut(x0+h, y0+h, h)
				return
			}
		}
		m.leaves[r] = append(m.leaves[r], mleaf{x0: x0, y0: y0, s: s})
	}
	cut(rx, ry, m.Root)
	st.TreeBits += *nb - before
	before = *nb
	for _, l := range m.leaves[r] {
		for _, c := range [4][2]int{{l.x0, l.y0}, {l.x0 + l.s, l.y0}, {l.x0 + l.s, l.y0 + l.s}, {l.x0, l.y0 + l.s}} {
			x, y := m.px(c[0], c[1])
			m.newPoint(c[0], c[1], x, y, nb)
		}
	}
	st.NewBits += *nb - before
	m.prune()
}

// fillError: the frame's error over a home cell filled from its corners
// (the frame smoothed there).
func (m *Mesh) fillError(x0, y0, s int) float64 {
	ax, ay := m.px(x0, y0)
	bx, by := m.px(x0+s, y0+s)
	ix0, iy0, ix1, iy1 := int(math.Round(ax)), int(math.Round(ay)), int(math.Round(bx)), int(math.Round(by))
	var cc [4][3]float64
	for e, q := range [4][2]int{{ix0, iy0}, {ix1, iy0}, {ix1, iy1}, {ix0, iy1}} {
		for k := 0; k < 3; k++ {
			cc[e][k] = m.sm[k][q[1]*m.w+q[0]]
		}
	}
	var e float64
	dx, dy := float64(max(1, ix1-ix0)), float64(max(1, iy1-iy0))
	for y := iy0; y <= iy1; y++ {
		v := float64(y-iy0) / dy
		for x := ix0; x <= ix1; x++ {
			u := float64(x-ix0) / dx
			o := y*m.w + x
			for k := 0; k < 3; k++ {
				f := (1-u)*(1-v)*cc[0][k] + u*(1-v)*cc[1][k] + u*v*cc[2][k] + (1-u)*v*cc[3][k]
				d := m.t[k][o] - f
				e += wt[k] * d * d
			}
		}
	}
	return e
}

// prune: points no cell has a corner at are dropped (the decoder does the
// same).
func (m *Mesh) prune() {
	for i := range m.pts {
		m.pts[i].refs = 0
	}
	for _, ls := range m.leaves {
		for _, l := range ls {
			for _, c := range [4][2]int{{l.x0, l.y0}, {l.x0 + l.s, l.y0}, {l.x0 + l.s, l.y0 + l.s}, {l.x0, l.y0 + l.s}} {
				if i := m.pointAt(c[0], c[1]); i >= 0 {
					m.pts[i].refs++
				}
			}
		}
	}
	kept := m.pts[:0]
	m.key = map[int]int{}
	for _, p := range m.pts {
		if p.refs > 0 {
			kept = append(kept, p)
			m.key[p.hy*(m.vw+1)+p.hx] = len(kept) - 1
		}
	}
	m.pts = kept
}

// polygons: each cell's points around it, its sides' points included.
func (m *Mesh) polygons() {
	for r := range m.leaves {
		for li := range m.leaves[r] {
			l := &m.leaves[r][li]
			l.poly = l.poly[:0]
			add := func(hx, hy int) {
				if i := m.pointAt(hx, hy); i >= 0 {
					l.poly = append(l.poly, i)
				}
			}
			for x := l.x0; x < l.x0+l.s; x += m.Min {
				add(x, l.y0)
			}
			for y := l.y0; y < l.y0+l.s; y += m.Min {
				add(l.x0+l.s, y)
			}
			for x := l.x0 + l.s; x > l.x0; x -= m.Min {
				add(x, l.y0+l.s)
			}
			for y := l.y0 + l.s; y > l.y0; y -= m.Min {
				add(l.x0, y)
			}
		}
	}
}

// bent: a cell not convex any more, or its area off more than 2x.
func (m *Mesh) bent(l mleaf) bool {
	q := [4]int{m.pointAt(l.x0, l.y0), m.pointAt(l.x0+l.s, l.y0), m.pointAt(l.x0+l.s, l.y0+l.s), m.pointAt(l.x0, l.y0+l.s)}
	sgn := 0.0
	var area float64
	for e := 0; e < 4; e++ {
		a, b, c := m.pts[q[e]], m.pts[q[(e+1)%4]], m.pts[q[(e+2)%4]]
		cr := (b.x-a.x)*(c.y-b.y) - (b.y-a.y)*(c.x-b.x)
		if sgn == 0 {
			sgn = cr
		} else if cr*sgn <= 0 {
			return true
		}
		area += a.x*b.y - b.x*a.y
	}
	area = math.Abs(area) / 2
	ax, ay := m.px(l.x0, l.y0)
	bx, by := m.px(l.x0+l.s, l.y0+l.s)
	ha := math.Max(1, (bx-ax)*(by-ay))
	return area > 2*ha || area < ha/2
}

// geometry: each pixel's points and weights (a plain cell by the inverse of
// its bilinear map, a cell with side points by triangles from its first
// corner), the canvas then made; a pixel no cell covers keeps its colour.
func (m *Mesh) geometry() {
	w, h := m.w, m.h
	for i := range m.pw {
		m.pw[i].n = 0
	}
	for _, ls := range m.leaves {
		for _, l := range ls {
			P := l.poly
			if len(P) < 3 {
				continue
			}
			x0, x1, y0, y1 := math.Inf(1), math.Inf(-1), math.Inf(1), math.Inf(-1)
			for _, i := range P {
				x0, x1 = math.Min(x0, m.pts[i].x), math.Max(x1, m.pts[i].x)
				y0, y1 = math.Min(y0, m.pts[i].y), math.Max(y1, m.pts[i].y)
			}
			corners := [4]int{m.pointAt(l.x0, l.y0), m.pointAt(l.x0+l.s, l.y0), m.pointAt(l.x0+l.s, l.y0+l.s), m.pointAt(l.x0, l.y0+l.s)}
			var cen [2]float64
			for _, q := range corners {
				cen[0] += m.pts[q].x / 4
				cen[1] += m.pts[q].y / 4
			}
			for y := max(0, int(math.Floor(y0))); y <= min(h-1, int(math.Ceil(y1))); y++ {
				for x := max(0, int(math.Floor(x0))); x <= min(w-1, int(math.Ceil(x1))); x++ {
					o := y*w + x
					if m.pw[o].n > 0 {
						continue
					}
					fx, fy := float64(x), float64(y)
					if len(P) == 4 {
						a, b, c, d := m.pts[P[0]], m.pts[P[1]], m.pts[P[2]], m.pts[P[3]]
						u, v, ok := invBilinear(fx, fy, a.x, a.y, b.x, b.y, c.x, c.y, d.x, d.y)
						if !ok {
							continue
						}
						m.pw[o] = mweight{n: 4, p: [6]int32{int32(P[0]), int32(P[1]), int32(P[2]), int32(P[3])},
							w: [6]float32{float32((1 - u) * (1 - v)), float32(u * (1 - v)), float32(u * v), float32((1 - u) * v)}}
						continue
					}
					// a fan from the cell's centre (the mean of its four
					// corners, its colour theirs: nothing sent), around
					a := point{x: cen[0], y: cen[1]}
					for k := 0; k < len(P); k++ {
						b, c := m.pts[P[k]], m.pts[P[(k+1)%len(P)]]
						d := (b.x-a.x)*(c.y-a.y) - (b.y-a.y)*(c.x-a.x)
						if math.Abs(d) < 1e-9 {
							continue
						}
						la := ((b.x-fx)*(c.y-fy) - (b.y-fy)*(c.x-fx)) / d
						lb := ((c.x-fx)*(a.y-fy) - (c.y-fy)*(a.x-fx)) / d
						lc := 1 - la - lb
						if la < -1e-6 || lb < -1e-6 || lc < -1e-6 {
							continue
						}
						var pw mweight
						for _, q := range corners {
							pw.add(int32(q), la/4)
						}
						pw.add(int32(P[k]), lb)
						pw.add(int32(P[(k+1)%len(P)]), lc)
						m.pw[o] = pw
						break
					}
				}
			}
		}
	}
	// the points' pixels
	n := len(m.pts)
	m.supAt = append(m.supAt[:0], make([]int32, n+1)...)
	for _, pw := range m.pw {
		for e := int8(0); e < pw.n; e++ {
			m.supAt[pw.p[e]+1]++
		}
	}
	for i := 0; i < n; i++ {
		m.supAt[i+1] += m.supAt[i]
	}
	m.sup = append(m.sup[:0], make([]int32, m.supAt[n])...)
	fill := append([]int32(nil), m.supAt[:n]...)
	for o, pw := range m.pw {
		for e := int8(0); e < pw.n; e++ {
			p := pw.p[e]
			m.sup[fill[p]] = int32(o)
			fill[p]++
		}
	}
	for o := range m.pw {
		m.paintPixel(o)
	}
}

func (m *Mesh) paintPixel(o int) {
	pw := &m.pw[o]
	if pw.n == 0 {
		return
	}
	for k := 0; k < 3; k++ {
		var s float64
		for e := int8(0); e < pw.n; e++ {
			s += float64(pw.w[e]) * m.pts[pw.p[e]].col[k]
		}
		m.c[k][o] = s
	}
}

func (m *Mesh) weight(o int, p int32) float64 {
	pw := &m.pw[o]
	for e := int8(0); e < pw.n; e++ {
		if pw.p[e] == p {
			return float64(pw.w[e])
		}
	}
	return 0
}

// invBilinear: (u, v) in [0, 1]^2 with p = the bilinear blend of the
// corners a (0,0), b (1,0), c (1,1), d (0,1); ok false outside.
func invBilinear(px, py, ax, ay, bx, by, cx, cy, dx, dy float64) (float64, float64, bool) {
	ex, ey := bx-ax, by-ay
	fx, fy := dx-ax, dy-ay
	gx, gy := ax-bx+cx-dx, ay-by+cy-dy
	hx, hy := px-ax, py-ay
	cr := func(x0, y0, x1, y1 float64) float64 { return x0*y1 - y0*x1 }
	k2 := cr(gx, gy, fx, fy)
	k1 := cr(ex, ey, fx, fy) + cr(hx, hy, gx, gy)
	k0 := cr(hx, hy, ex, ey)
	uOf := func(v float64) float64 {
		den := ex + gx*v
		if math.Abs(den) > math.Abs(ey+gy*v) {
			return (hx - fx*v) / den
		}
		return (hy - fy*v) / (ey + gy*v)
	}
	const eps = 1e-6
	in := func(u, v float64) bool { return u >= -eps && u <= 1+eps && v >= -eps && v <= 1+eps }
	if math.Abs(k2) < 1e-9 {
		if math.Abs(k1) < 1e-12 {
			return 0, 0, false
		}
		v := -k0 / k1
		u := uOf(v)
		return min(1, max(0, u)), min(1, max(0, v)), in(u, v)
	}
	disc := k1*k1 - 4*k0*k2
	if disc < 0 {
		return 0, 0, false
	}
	sq := math.Sqrt(disc)
	for _, v := range [2]float64{(-k1 - sq) / (2 * k2), (-k1 + sq) / (2 * k2)} {
		if u := uOf(v); in(u, v) {
			return min(1, max(0, u)), min(1, max(0, v)), true
		}
	}
	return 0, 0, false
}

// fix: rounds with the price of a byte halving from lambda to lmin. Each
// round, point by point (its best colour change over its pixels, the canvas
// updated at once), kept where it takes away more than its bits cost; then
// cells whose error is still worth a split are split, their new points
// placed by the cell's corners as they are now.
func (m *Mesh) fix(st *MStats, nb *int, lambda, lmin float64) {
	maxBits := 8 * m.MaxB
	if maxBits <= 0 {
		maxBits = math.MaxInt32
	}
	for ; lambda >= lmin && *nb < maxBits; lambda /= 2 {
		st.Lambda = lambda
		last := -1
		for p := range m.pts {
			if *nb >= maxBits {
				break
			}
			var s1 [3]float64
			var s2 float64
			for _, o32 := range m.sup[m.supAt[p]:m.supAt[p+1]] {
				o := int(o32)
				wv := m.weight(o, int32(p))
				s2 += wv * wv
				for k := 0; k < 3; k++ {
					s1[k] += wv * (m.t[k][o] - m.c[k][o])
				}
			}
			if s2 < 1e-9 {
				continue
			}
			var g float64
			var lv [3]int
			cb := 0
			col := m.pts[p].col
			for k := 0; k < 3; k++ {
				nc := math.Min(255, math.Max(0, col[k]+s1[k]/s2))
				nc = colStep[k] * math.Round(nc/colStep[k])
				dd := nc - col[k]
				lv[k] = int(math.Round(dd / colStep[k]))
				g += wt[k] * (2*dd*s1[k] - dd*dd*s2)
				cb += sgolomb(lv[k])
			}
			if lv == [3]int{} {
				continue
			}
			b := expGolomb(uint(p-last-1)) + cb
			if g <= lambda*float64(b)/8 {
				continue
			}
			for k := 0; k < 3; k++ {
				m.pts[p].col[k] += float64(lv[k]) * colStep[k]
			}
			if m.pts[p].mark < MarkFixed {
				m.pts[p].mark = MarkFixed
			}
			for _, o32 := range m.sup[m.supAt[p]:m.supAt[p+1]] {
				o := int(o32)
				wv := m.weight(o, int32(p))
				for k := 0; k < 3; k++ {
					m.c[k][o] += wv * float64(lv[k]) * colStep[k]
				}
			}
			*nb += b
			st.FixBits += b
			st.Fixed++
			last = p
		}
		// splits: cells whose error over their pixels is worth one
		if *nb >= maxBits {
			break
		}
		err := make([]float64, 0)
		_ = err
		lastCell := -1
		cellNo := 0
		split := false
		for r := range m.leaves {
			ls := m.leaves[r]
			var keep []mleaf
			var add []mleaf
			for _, l := range ls {
				cellNo++
				if l.s <= m.Min || *nb >= maxBits {
					keep = append(keep, l)
					continue
				}
				if m.cellError(l) <= lambda*splitBytes {
					keep = append(keep, l)
					continue
				}
				*nb += expGolomb(uint(cellNo - lastCell - 1))
				lastCell = cellNo
				before := *nb
				h := l.s / 2
				m.newMark = MarkSplit
				// new points placed by the cell's bilinear map now
				a, b, c, d := m.pts[m.pointAt(l.x0, l.y0)], m.pts[m.pointAt(l.x0+l.s, l.y0)], m.pts[m.pointAt(l.x0+l.s, l.y0+l.s)], m.pts[m.pointAt(l.x0, l.y0+l.s)]
				at := func(u, v float64) (float64, float64) {
					return (1-u)*(1-v)*a.x + u*(1-v)*b.x + u*v*c.x + (1-u)*v*d.x, (1-u)*(1-v)*a.y + u*(1-v)*b.y + u*v*c.y + (1-u)*v*d.y
				}
				for _, q := range [5][2]int{{1, 0}, {2, 1}, {1, 2}, {0, 1}, {1, 1}} {
					x, y := at(float64(q[0])/2, float64(q[1])/2)
					m.newPoint(l.x0+q[0]*h, l.y0+q[1]*h, x, y, nb)
				}
				st.NewBits += *nb - before
				add = append(add, mleaf{x0: l.x0, y0: l.y0, s: h}, mleaf{x0: l.x0 + h, y0: l.y0, s: h},
					mleaf{x0: l.x0, y0: l.y0 + h, s: h}, mleaf{x0: l.x0 + h, y0: l.y0 + h, s: h})
				st.Split++
				split = true
			}
			m.leaves[r] = append(keep, add...)
		}
		if split {
			m.polygons()
			m.geometry()
		}
	}
	m.lastLambda = st.Lambda
}

// cellError: the frame's error over a cell's pixels now.
func (m *Mesh) cellError(l mleaf) float64 {
	var e float64
	x0, x1, y0, y1 := math.Inf(1), math.Inf(-1), math.Inf(1), math.Inf(-1)
	for _, i := range l.poly {
		x0, x1 = math.Min(x0, m.pts[i].x), math.Max(x1, m.pts[i].x)
		y0, y1 = math.Min(y0, m.pts[i].y), math.Max(y1, m.pts[i].y)
	}
	for y := max(0, int(math.Ceil(y0))); y <= min(m.h-1, int(math.Floor(y1))); y++ {
		for x := max(0, int(math.Ceil(x0))); x <= min(m.w-1, int(math.Floor(x1))); x++ {
			o := y*m.w + x
			for k := 0; k < 3; k++ {
				d := m.t[k][o] - m.c[k][o]
				e += wt[k] * d * d
			}
		}
	}
	return e
}
