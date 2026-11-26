package brushpaint

import (
	"math"
	"sort"
	"sync"
)

// Blue: colour points placed by blue noise. A 64 x 64 blue-noise mask (the
// same at both ends, made once) and a density level a 16 x 16 block (sent:
// 3 bits a block, then the raised ones) decide where points are: a pixel
// holds one where its mask rank is under its block's density. No grid: the
// points are spread evenly at random, dense on detail, sparse on flat. The
// picture between them is filled by their triangles (Delaunay), each
// colour blended toward its neighbours'.
//
// The points are anchors: they move with the picture (the motion field),
// the density map too; both ends then drop a point within half its spacing
// of an older one and add the mask's points where none is within 0.7 of the
// block's spacing (their colours sent). A frame sends the field, the blocks
// raised, the new points' colours and new colours of the points whose
// colour is off, while a byte takes away LambdaMin of error. Counts in
// exp-Golomb codes.
type Blue struct {
	LambdaMin float64
	MaxB      int
	Motion    bool

	w, h, bw, bh int
	lvl          []int8
	pts          []bpoint
	t, sm, c     [3][]float64
	prevY        []float64
	pw           []mweight
	sup, supAt   []int32
	started      bool
	lastLambda   float64
	madeAt       float64 // the least price the points were placed for
	newMark      byte
}

type bpoint struct {
	x, y  float64
	col   [3]float64
	sp    float64 // the spacing it was made at
	fixed bool    // the frame's border: never moves
	mark  byte
}

// BStats of a frame.
type BStats struct {
	Bytes, Points, Fixed, Added, Dropped, Raised, Lowered int
	MotionBytes, Moved                                    int
	MapBits, NewBits, FixBits                             int
	Lambda, PSNR                                          float64
}

const (
	blueTile   = 64
	blueBlock  = 16
	blueLevels = 8
)

// blueSpacing: a level's spacing between points, 32 px at 0 to 2.8 at 7.
func blueSpacing(l int8) float64 { return 32 / math.Pow(math.Sqrt2, float64(l)) }

var (
	blueRank [blueTile * blueTile]int32
	blueOnce sync.Once
)

// makeBlue: the mask's ranks by void and cluster: each next pixel is the
// largest void (the least energy of a Gaussian around the chosen, on a
// torus); its rank is its turn.
func makeBlue() {
	const n = blueTile * blueTile
	const sigma = 1.5
	var energy [n]float64
	var taken [n]bool
	g := make([]float64, blueTile)
	for d := 0; d < blueTile; d++ {
		dd := float64(min(d, blueTile-d))
		g[d] = math.Exp(-dd * dd / (2 * sigma * sigma))
	}
	for r := 0; r < n; r++ {
		best := -1
		for i := 0; i < n; i++ {
			if !taken[i] && (best < 0 || energy[i] < energy[best]) {
				best = i
			}
		}
		taken[best] = true
		blueRank[best] = int32(r)
		bx, by := best%blueTile, best/blueTile
		for y := 0; y < blueTile; y++ {
			gy := g[(y-by+blueTile)%blueTile]
			for x := 0; x < blueTile; x++ {
				energy[y*blueTile+x] += gy * g[(x-bx+blueTile)%blueTile]
			}
		}
	}
}

// spacingAt: the spacing at a pixel, the blocks' levels blended between
// their centres (no square edges where the density changes).
func (b *Blue) spacingAt(x, y float64) float64 {
	fx := (x - blueBlock/2) / blueBlock
	fy := (y - blueBlock/2) / blueBlock
	i := max(0, min(b.bw-2, int(math.Floor(fx))))
	j := max(0, min(b.bh-2, int(math.Floor(fy))))
	tx := max(0, min(1, fx-float64(i)))
	ty := max(0, min(1, fy-float64(j)))
	if b.bw < 2 || b.bh < 2 {
		return blueSpacing(b.lvl[0])
	}
	l := func(i, j int) float64 { return float64(b.lvl[j*b.bw+i]) }
	lv := (1-ty)*((1-tx)*l(i, j)+tx*l(i+1, j)) + ty*((1-tx)*l(i, j+1)+tx*l(i+1, j+1))
	return 32 / math.Pow(math.Sqrt2, lv)
}

func (b *Blue) maskHas(x, y int, s float64) bool {
	return float64(blueRank[(y%blueTile)*blueTile+x%blueTile]) < float64(blueTile*blueTile)/(s*s)
}

func (b *Blue) blockOf(x, y float64) int {
	bx := max(0, min(b.bw-1, int(x)/blueBlock))
	by := max(0, min(b.bh-1, int(y)/blueBlock))
	return by*b.bw + bx
}

// colourNew: a new point's colour, the frame's there (smoothed), sent as a
// difference from the canvas there.
func (b *Blue) colourNew(x, y int, nb *int) [3]float64 {
	o := y*b.w + x
	var col [3]float64
	for k := 0; k < 3; k++ {
		lv := int(math.Round(b.sm[k][o] / colStep[k]))
		pl := int(math.Round(b.c[k][o] / colStep[k]))
		col[k] = math.Min(255, float64(lv)*colStep[k])
		*nb += sgolomb(lv - pl)
	}
	return col
}

// Frame codes a frame and returns the canvas as the decoder has it.
func (b *Blue) Frame(src [3][]byte, w, h int) ([3][]byte, BStats) {
	blueOnce.Do(makeBlue)
	if w != b.w || h != b.h {
		*b = Blue{LambdaMin: b.LambdaMin, MaxB: b.MaxB, Motion: b.Motion, w: w, h: h}
		b.bw, b.bh = (w+blueBlock-1)/blueBlock, (h+blueBlock-1)/blueBlock
		for k := 0; k < 3; k++ {
			b.t[k], b.sm[k], b.c[k] = make([]float64, w*h), make([]float64, w*h), make([]float64, w*h)
		}
		b.prevY = make([]float64, w*h)
		b.pw = make([]mweight, w*h)
	}
	for k := 0; k < 3; k++ {
		for i := range b.t[k] {
			b.t[k][i] = float64(src[k][i])
		}
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				var s float64
				n := 0
				for yy := max(0, y-1); yy <= min(h-1, y+1); yy++ {
					for xx := max(0, x-1); xx <= min(w-1, x+1); xx++ {
						s += b.t[k][yy*w+xx]
						n++
					}
				}
				b.sm[k][y*w+x] = s / float64(n)
			}
		}
	}
	for i := range b.pts {
		b.pts[i].mark = MarkStill
	}
	// another quality: the points placed afresh for it (they only ever
	// get denser by themselves)
	if b.started && b.LambdaMin != b.madeAt {
		b.started, b.lastLambda = false, 0
	}
	var st BStats
	nb := 16
	lambda := 4e5
	if b.lastLambda > 0 {
		lambda = min(4e5, 16*b.lastLambda)
	}
	lmin := max(0.5, b.LambdaMin)
	if !b.started {
		b.lvl = make([]int8, b.bw*b.bh)
		b.pts = b.pts[:0]
		for k := 0; k < 3; k++ {
			clear(b.c[k])
		}
		// the border's points, every 8 pixels, fixed
		b.newMark = MarkRebuilt
		var prev [3]int
		addFixed := func(x, y int) {
			o := y*w + x
			var col [3]float64
			for k := 0; k < 3; k++ {
				lv := int(math.Round(b.sm[k][o] / colStep[k]))
				col[k] = math.Min(255, float64(lv)*colStep[k])
				nb += sgolomb(lv - prev[k])
				prev[k] = lv
			}
			b.pts = append(b.pts, bpoint{x: float64(x), y: float64(y), col: col, sp: blueSpacing(blueLevels - 1), fixed: true, mark: MarkRebuilt})
		}
		for x := 0; x < w; x += 8 {
			addFixed(x, 0)
			addFixed(x, h-1)
		}
		addFixed(w-1, 0)
		addFixed(w-1, h-1)
		for y := 8; y < h-1; y += 8 {
			addFixed(0, y)
			addFixed(w-1, y)
		}
		copy(b.lvl, b.levels(lmin, 1))
		st.MapBits += 3 * len(b.lvl)
		nb += 3 * len(b.lvl)
		b.started = true
		b.madeAt = b.LambdaMin
	} else if b.Motion {
		fx, fy, fnx, fny, mb := subField(b.t[0], b.prevY, w, h)
		moved := 0
		for n := range fx {
			if fx[n] != 0 || fy[n] != 0 {
				moved++
			}
		}
		st.MotionBytes, st.Moved = mb, moved
		if moved > 0 {
			for i := range b.pts {
				p := &b.pts[i]
				if p.fixed {
					continue
				}
				dx, dy := fieldAtF(fx, fy, fnx, fny, p.x, p.y)
				if math.Abs(dx) > 0.25 || math.Abs(dy) > 0.25 {
					p.mark = MarkMoved
				}
				p.x, p.y = p.x+dx, p.y+dy
			}
			// the density map moves too: a block takes the level of where
			// its centre came from
			old := append([]int8(nil), b.lvl...)
			for by := 0; by < b.bh; by++ {
				for bx := 0; bx < b.bw; bx++ {
					cx, cy := float64(bx*blueBlock+blueBlock/2), float64(by*blueBlock+blueBlock/2)
					dx, dy := fieldAtF(fx, fy, fnx, fny, cx, cy)
					b.lvl[by*b.bw+bx] = old[b.blockOf(cx-dx, cy-dy)]
				}
			}
		}
		nb += 8 * st.MotionBytes
	}
	copy(b.prevY, b.t[0])
	b.newMark = MarkSplit
	if st.MapBits == 0 {
		// the density follows the frame's detail both ways: up to what the
		// price asks for, down only once it asks for less even at half the
		// price (no back and forth); the changed blocks sent
		up, keep := b.levels(lmin, 1), b.levels(lmin, 0.5)
		last := -1
		for i, l := range b.lvl {
			nl := l
			if l < up[i] {
				nl = up[i]
			} else if l > keep[i] {
				nl = keep[i]
			}
			if nl == l {
				continue
			}
			nb += expGolomb(uint(i-last-1)) + sgolomb(int(nl-l))
			st.MapBits += expGolomb(uint(i-last-1)) + sgolomb(int(nl-l))
			last = i
			if nl > l {
				st.Raised++
			} else {
				st.Lowered++
			}
			b.lvl[i] = nl
		}
		nb += expGolomb(0) // the list's end
		st.MapBits += expGolomb(0)
		// the points take their place's spacing (fewer: the extra ones go)
		for k := range b.pts {
			if p := &b.pts[k]; !p.fixed {
				p.sp = b.spacingAt(p.x, p.y)
			}
		}
	}
	st.Dropped += b.drop()
	b.geometry()
	st.Added += b.add(&nb, &st)
	b.geometry()
	b.fix(&st, &nb, lambda, lmin)
	st.Bytes = (nb + 7) / 8
	st.Points = len(b.pts)
	var out [3][]byte
	for k := 0; k < 3; k++ {
		out[k] = make([]byte, w*h)
		for i, x := range b.c[k] {
			out[k][i] = byte(math.Min(255, math.Max(0, math.Round(x))))
		}
	}
	var se float64
	for i := range b.t[0] {
		d := b.t[0][i] - float64(out[0][i])
		se += d * d
	}
	st.PSNR = 10 * math.Log10(255*255/math.Max(se/float64(w*h), 1e-9))
	return out, st
}

// levels: each block's density for the price: the lowest level past which
// the frame's detail (its error against its own box mean over the level's
// spacing) no longer pays for the points a level more (margin: the price's
// share asked).
func (b *Blue) levels(lambda, margin float64) []int8 {
	w, h := b.w, b.h
	var ii [3][]float64
	for k := 0; k < 3; k++ {
		ii[k] = integral(b.t[k], w, h)
	}
	// the detail at each level, per block
	det := make([][blueLevels]float64, b.bw*b.bh)
	for l := int8(0); l < blueLevels; l++ {
		r := max(1, int(math.Round(blueSpacing(l)/2)))
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				o := y*w + x
				x0, y0, x1, y1 := max(0, x-r), max(0, y-r), min(w-1, x+r), min(h-1, y+r)
				n := float64((x1 - x0 + 1) * (y1 - y0 + 1))
				var e float64
				for k := 0; k < 3; k++ {
					d := b.t[k][o] - rectSum(ii[k], w, h, x0, y0, x1, y1)/n
					e += wt[k] * d * d
				}
				det[(y/blueBlock)*b.bw+x/blueBlock][l] += e
			}
		}
	}
	out := make([]int8, b.bw*b.bh)
	for i := range out {
		l := int8(0)
		for l < blueLevels-1 {
			sn, so := blueSpacing(l+1), blueSpacing(l)
			newPts := blueBlock * blueBlock * (1/(sn*sn) - 1/(so*so))
			if det[i][l]/2 <= margin*lambda*(1+newPts*3) {
				break
			}
			l++
		}
		out[i] = l
	}
	return out
}

// grid: kept points by 4-pixel cells, for the near checks.
type bgrid struct {
	cw, ch int
	cell   [][]int32
}

func newGrid(w, h int) *bgrid {
	g := &bgrid{cw: (w + 3) / 4, ch: (h + 3) / 4}
	g.cell = make([][]int32, g.cw*g.ch)
	return g
}

func (g *bgrid) at(x, y float64) int {
	return max(0, min(g.ch-1, int(y)/4))*g.cw + max(0, min(g.cw-1, int(x)/4))
}

func (g *bgrid) near(pts []bpoint, x, y, r float64) bool {
	cx0, cx1 := max(0, int(x-r)/4), min(g.cw-1, int(x+r)/4)
	cy0, cy1 := max(0, int(y-r)/4), min(g.ch-1, int(y+r)/4)
	for cy := cy0; cy <= cy1; cy++ {
		for cx := cx0; cx <= cx1; cx++ {
			for _, j := range g.cell[cy*g.cw+cx] {
				if math.Hypot(pts[j].x-x, pts[j].y-y) < r {
					return true
				}
			}
		}
	}
	return false
}

// drop: points out of the frame, or within half their spacing of an older
// one, go (both ends, nothing sent).
func (b *Blue) drop() int {
	g := newGrid(b.w, b.h)
	kept := b.pts[:0]
	dropped := 0
	for _, p := range b.pts {
		if !p.fixed {
			if p.x < 0 || p.y < 0 || p.x > float64(b.w-1) || p.y > float64(b.h-1) ||
				g.near(kept, p.x, p.y, 0.5*p.sp) {
				dropped++
				continue
			}
		}
		kept = append(kept, p)
		g.cell[g.at(p.x, p.y)] = append(g.cell[g.at(p.x, p.y)], int32(len(kept)-1))
	}
	b.pts = kept
	return dropped
}

// add: the mask's points of each block where no point is within 0.7 of
// the block's spacing (both ends), their colours sent.
func (b *Blue) add(nb *int, st *BStats) int {
	g := newGrid(b.w, b.h)
	for i, p := range b.pts {
		g.cell[g.at(p.x, p.y)] = append(g.cell[g.at(p.x, p.y)], int32(i))
	}
	added := 0
	before := *nb
	for by := 0; by < b.bh; by++ {
		for bx := 0; bx < b.bw; bx++ {
			for y := by * blueBlock; y < min(b.h, (by+1)*blueBlock); y++ {
				for x := bx * blueBlock; x < min(b.w, (bx+1)*blueBlock); x++ {
					sp := b.spacingAt(float64(x), float64(y))
					if !b.maskHas(x, y, sp) || g.near(b.pts, float64(x), float64(y), 0.7*sp) {
						continue
					}
					col := b.colourNew(x, y, nb)
					b.pts = append(b.pts, bpoint{x: float64(x), y: float64(y), col: col, sp: sp, mark: b.newMark})
					g.cell[g.at(float64(x), float64(y))] = append(g.cell[g.at(float64(x), float64(y))], int32(len(b.pts)-1))
					added++
				}
			}
		}
	}
	st.NewBits += *nb - before
	return added
}

// geometry: the points' triangles (Delaunay), each pixel's three points and
// weights, the canvas made; a pixel no triangle covers keeps its colour.
func (b *Blue) geometry() {
	w, h := b.w, b.h
	ps := make([]point, len(b.pts))
	for i, p := range b.pts {
		ps[i] = point{p.x, p.y}
	}
	tri := delaunay(ps, float64(w), float64(h))
	for i := range b.pw {
		b.pw[i].n = 0
	}
	for _, t := range tri {
		a, c1, c2 := ps[t[0]], ps[t[1]], ps[t[2]]
		d := (c1.x-a.x)*(c2.y-a.y) - (c1.y-a.y)*(c2.x-a.x)
		if math.Abs(d) < 1e-9 {
			continue
		}
		x0, x1 := max(0, int(math.Floor(min(a.x, c1.x, c2.x)))), min(w-1, int(math.Ceil(max(a.x, c1.x, c2.x))))
		y0, y1 := max(0, int(math.Floor(min(a.y, c1.y, c2.y)))), min(h-1, int(math.Ceil(max(a.y, c1.y, c2.y))))
		for y := y0; y <= y1; y++ {
			fy := float64(y)
			for x := x0; x <= x1; x++ {
				o := y*w + x
				if b.pw[o].n > 0 {
					continue
				}
				fx := float64(x)
				la := ((c1.x-fx)*(c2.y-fy) - (c1.y-fy)*(c2.x-fx)) / d
				lb := ((c2.x-fx)*(a.y-fy) - (c2.y-fy)*(a.x-fx)) / d
				lc := 1 - la - lb
				if la < -1e-6 || lb < -1e-6 || lc < -1e-6 {
					continue
				}
				b.pw[o] = mweight{n: 3, p: [6]int32{int32(t[0]), int32(t[1]), int32(t[2])}, w: [6]float32{float32(la), float32(lb), float32(lc)}}
			}
		}
	}
	n := len(b.pts)
	b.supAt = append(b.supAt[:0], make([]int32, n+1)...)
	for _, pw := range b.pw {
		for e := int8(0); e < pw.n; e++ {
			b.supAt[pw.p[e]+1]++
		}
	}
	for i := 0; i < n; i++ {
		b.supAt[i+1] += b.supAt[i]
	}
	b.sup = append(b.sup[:0], make([]int32, b.supAt[n])...)
	fill := append([]int32(nil), b.supAt[:n]...)
	for o, pw := range b.pw {
		for e := int8(0); e < pw.n; e++ {
			b.sup[fill[pw.p[e]]] = int32(o)
			fill[pw.p[e]]++
		}
	}
	for o := range b.pw {
		pw := &b.pw[o]
		if pw.n == 0 {
			continue
		}
		for k := 0; k < 3; k++ {
			var s float64
			for e := int8(0); e < pw.n; e++ {
				s += float64(pw.w[e]) * b.pts[pw.p[e]].col[k]
			}
			b.c[k][o] = s
		}
	}
}

func (b *Blue) weight(o int, p int32) float64 {
	pw := &b.pw[o]
	for e := int8(0); e < pw.n; e++ {
		if pw.p[e] == p {
			return float64(pw.w[e])
		}
	}
	return 0
}

// fix: rounds with the price of a byte halving to lmin: points' colours
// (each its best change over its pixels, kept where worth its bits), then
// blocks whose error would pay for the points a level more get raised.
func (b *Blue) fix(st *BStats, nb *int, lambda, lmin float64) {
	maxBits := 8 * b.MaxB
	if maxBits <= 0 {
		maxBits = math.MaxInt32
	}
	for ; lambda >= lmin && *nb < maxBits; lambda /= 2 {
		st.Lambda = lambda
		last := -1
		for p := range b.pts {
			if *nb >= maxBits {
				break
			}
			var s1 [3]float64
			var s2 float64
			for _, o32 := range b.sup[b.supAt[p]:b.supAt[p+1]] {
				o := int(o32)
				wv := b.weight(o, int32(p))
				s2 += wv * wv
				for k := 0; k < 3; k++ {
					s1[k] += wv * (b.t[k][o] - b.c[k][o])
				}
			}
			if s2 < 1e-9 {
				continue
			}
			var g float64
			var lv [3]int
			cb := 0
			col := b.pts[p].col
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
			bits := expGolomb(uint(p-last-1)) + cb
			if g <= lambda*float64(bits)/8 {
				continue
			}
			for k := 0; k < 3; k++ {
				b.pts[p].col[k] += float64(lv[k]) * colStep[k]
			}
			if b.pts[p].mark < MarkFixed {
				b.pts[p].mark = MarkFixed
			}
			for _, o32 := range b.sup[b.supAt[p]:b.supAt[p+1]] {
				o := int(o32)
				wv := b.weight(o, int32(p))
				for k := 0; k < 3; k++ {
					b.c[k][o] += wv * float64(lv[k]) * colStep[k]
				}
			}
			*nb += bits
			st.FixBits += bits
			st.Fixed++
			last = p
		}
		if *nb >= maxBits {
			break
		}
	}
	b.lastLambda = st.Lambda
}

// Marks: the frame's points and what each did (MarkRebuilt: the border's;
// MarkSplit: new).
func (b *Blue) Marks() []Mark {
	out := make([]Mark, len(b.pts))
	for i, p := range b.pts {
		out[i] = Mark{p.x, p.y, p.mark}
	}
	return out
}

// delaunay: Bowyer-Watson; the triangles (indices into pts) not touching
// the big triangle around the frame.
func delaunay(pts []point, w, h float64) [][3]int {
	n := len(pts)
	all := append(append([]point(nil), pts...),
		point{x: -10 * (w + h), y: -10 * (w + h)}, point{x: 20 * (w + h), y: -10 * (w + h)}, point{x: w / 2, y: 20 * (w + h)})
	cross := func(a, b, c point) float64 { return (b.x-a.x)*(c.y-a.y) - (b.y-a.y)*(c.x-a.x) }
	type tr struct {
		v     [3]int
		nb    [3]int // across the edge v[i] -> v[i+1]
		alive bool
	}
	ts := []tr{{v: [3]int{n, n + 1, n + 2}, nb: [3]int{-1, -1, -1}, alive: true}}
	if cross(all[n], all[n+1], all[n+2]) < 0 {
		ts[0].v = [3]int{n, n + 2, n + 1}
	}
	inCircle := func(t *tr, q point) bool {
		a, b, c := all[t.v[0]], all[t.v[1]], all[t.v[2]]
		ax, ay := a.x-q.x, a.y-q.y
		bx, by := b.x-q.x, b.y-q.y
		cx, cy := c.x-q.x, c.y-q.y
		return (ax*ax+ay*ay)*(bx*cy-cx*by)-(bx*bx+by*by)*(ax*cy-cx*ay)+(cx*cx+cy*cy)*(ax*by-bx*ay) > 1e-9
	}
	order := make([]int, n)
	for i := range order {
		order[i] = i
	}
	sort.SliceStable(order, func(a, b int) bool {
		ba, bb := int(pts[order[a]].y/16), int(pts[order[b]].y/16)
		if ba != bb {
			return ba < bb
		}
		if ba%2 == 0 {
			return pts[order[a]].x < pts[order[b]].x
		}
		return pts[order[a]].x > pts[order[b]].x
	})
	last := 0
	var bad, stack []int
	var mark []bool
	type edge struct{ a, b, out, outEdge int }
	var border []edge
	for _, pi := range order {
		q := all[pi]
		t := last
		for steps := 0; steps < 4*len(ts)+8; steps++ {
			moved := false
			for i := 0; i < 3; i++ {
				a, b := all[ts[t].v[i]], all[ts[t].v[(i+1)%3]]
				if cross(a, b, q) < 0 && ts[t].nb[i] >= 0 {
					t = ts[t].nb[i]
					moved = true
					break
				}
			}
			if !moved {
				break
			}
		}
		for len(mark) < len(ts) {
			mark = append(mark, false)
		}
		bad = bad[:0]
		stack = append(stack[:0], t)
		mark[t] = true
		for len(stack) > 0 {
			u := stack[len(stack)-1]
			stack = stack[:len(stack)-1]
			bad = append(bad, u)
			for i := 0; i < 3; i++ {
				if nb := ts[u].nb[i]; nb >= 0 && !mark[nb] && inCircle(&ts[nb], q) {
					mark[nb] = true
					stack = append(stack, nb)
				}
			}
		}
		border = border[:0]
		for _, u := range bad {
			for i := 0; i < 3; i++ {
				nb := ts[u].nb[i]
				if nb >= 0 && mark[nb] {
					continue
				}
				e := edge{a: ts[u].v[i], b: ts[u].v[(i+1)%3], out: nb, outEdge: -1}
				if nb >= 0 {
					for j := 0; j < 3; j++ {
						if ts[nb].nb[j] == u {
							e.outEdge = j
						}
					}
				}
				border = append(border, e)
			}
		}
		for _, u := range bad {
			ts[u].alive = false
			mark[u] = false
		}
		slots := append([]int(nil), bad...)
		byA, byB := map[int]int{}, map[int]int{}
		for k, e := range border {
			var id int
			if k < len(slots) {
				id = slots[k]
			} else {
				ts = append(ts, tr{})
				id = len(ts) - 1
			}
			ts[id] = tr{v: [3]int{e.a, e.b, pi}, nb: [3]int{e.out, -1, -1}, alive: true}
			if e.out >= 0 && e.outEdge >= 0 {
				ts[e.out].nb[e.outEdge] = id
			}
			byA[e.a], byB[e.b] = id, id
			last = id
		}
		for _, e := range border {
			id := byA[e.a]
			ts[id].nb[1] = byA[e.b]
			ts[id].nb[2] = byB[e.a]
		}
	}
	var out [][3]int
	for _, t := range ts {
		if t.alive && t.v[0] < n && t.v[1] < n && t.v[2] < n {
			out = append(out, t.v)
		}
	}
	return out
}

// subField: as motionField, in quarter pixels (the points': slow motion,
// under a pixel a frame, is followed too). The whole-pixel search as there,
// then a parabola through the error a pixel either way gives the fraction;
// a vector is kept where its error (the parabola's least) beats none's by
// 5%. Bytes: 1, a bit a node, 12 bits a moving node.
func subField(cur, prev []float64, w, h int) (vx, vy []float64, nx, ny, bytes int) {
	nx, ny = (w+MotionStep-1)/MotionStep+1, (h+MotionStep-1)/MotionStep+1
	hw, hh := w/2, h/2
	half := func(p []float64) []float64 {
		o := make([]float64, hw*hh)
		for y := 0; y < hh; y++ {
			for x := 0; x < hw; x++ {
				i := 2*y*w + 2*x
				o[y*hw+x] = (p[i] + p[i+1] + p[i+w] + p[i+w+1]) / 4
			}
		}
		return o
	}
	ch, ph := half(cur), half(prev)
	sad := func(c, p []float64, pw, pph, cx, cy, r, dx, dy, step int) float64 {
		var s float64
		n := 0
		for y := max(0, cy-r); y < min(pph, cy+r); y += step {
			sy := y - dy
			if sy < 0 || sy >= pph {
				continue
			}
			for x := max(0, cx-r); x < min(pw, cx+r); x += step {
				sx := x - dx
				if sx < 0 || sx >= pw {
					continue
				}
				s += math.Abs(c[y*pw+x] - p[sy*pw+sx])
				n++
			}
		}
		if n == 0 {
			return math.Inf(1)
		}
		return s / float64(n)
	}
	vx, vy = make([]float64, nx*ny), make([]float64, nx*ny)
	var wg sync.WaitGroup
	for j := 0; j < ny; j++ {
		wg.Add(1)
		go func(j int) {
			defer wg.Done()
			for i := 0; i < nx; i++ {
				cx, cy := min(w-1, i*MotionStep), min(h-1, j*MotionStep)
				r := MotionStep
				best, bdx, bdy := sad(ch, ph, hw, hh, cx/2, cy/2, r/2, 0, 0, 2), 0, 0
				for dy := -motionMax / 2; dy <= motionMax/2; dy++ {
					for dx := -motionMax / 2; dx <= motionMax/2; dx++ {
						if s := sad(ch, ph, hw, hh, cx/2, cy/2, r/2, dx, dy, 2); s < best {
							best, bdx, bdy = s, dx, dy
						}
					}
				}
				fdx, fdy := 2*bdx, 2*bdy
				if bdx == 0 && bdy == 0 {
					fdx, fdy = 0, 0
				}
				best = sad(cur, prev, w, h, cx, cy, r, fdx, fdy, 2)
				for dy := -1; dy <= 1; dy++ {
					for dx := -1; dx <= 1; dx++ {
						if s := sad(cur, prev, w, h, cx, cy, r, 2*bdx+dx, 2*bdy+dy, 2); s < best {
							best, fdx, fdy = s, 2*bdx+dx, 2*bdy+dy
						}
					}
				}
				z := sad(cur, prev, w, h, cx, cy, r, 0, 0, 2)
				// the fraction each way, by a parabola through the
				// neighbours' errors
				frac := func(sm, sp float64) (float64, float64) {
					den := sm - 2*best + sp
					if den <= 1e-9 || math.IsInf(sm, 0) || math.IsInf(sp, 0) {
						return 0, 0
					}
					f := math.Max(-0.5, math.Min(0.5, (sm-sp)/(2*den)))
					return f, (sm - sp) * (sm - sp) / (8 * den)
				}
				fx, gx := frac(sad(cur, prev, w, h, cx, cy, r, fdx-1, fdy, 2), sad(cur, prev, w, h, cx, cy, r, fdx+1, fdy, 2))
				fy, gy := frac(sad(cur, prev, w, h, cx, cy, r, fdx, fdy-1, 2), sad(cur, prev, w, h, cx, cy, r, fdx, fdy+1, 2))
				ex := math.Round((float64(fdx)+fx)*4) / 4
				ey := math.Round((float64(fdy)+fy)*4) / 4
				if (ex != 0 || ey != 0) && best-gx-gy < 0.95*z-0.1 {
					vx[j*nx+i] = math.Max(-motionMax, math.Min(motionMax-0.25, ex))
					vy[j*nx+i] = math.Max(-motionMax, math.Min(motionMax-0.25, ey))
				}
			}
		}(j)
	}
	wg.Wait()
	moved := 0
	for n := range vx {
		if vx[n] != 0 || vy[n] != 0 {
			moved++
		}
	}
	bytes = 1
	if moved > 0 {
		bytes += (nx*ny+7)/8 + (12*moved+7)/8
	}
	return vx, vy, nx, ny, bytes
}

// fieldAtF: fieldAt for a field in fractions of a pixel.
func fieldAtF(vx, vy []float64, nx, ny int, x, y float64) (float64, float64) {
	fy := y / MotionStep
	j := max(0, min(ny-2, int(fy)))
	ty := fy - float64(j)
	fx := x / MotionStep
	i := max(0, min(nx-2, int(fx)))
	tx := fx - float64(i)
	a, b, c, d := j*nx+i, j*nx+i+1, (j+1)*nx+i, (j+1)*nx+i+1
	dx := (1-ty)*((1-tx)*vx[a]+tx*vx[b]) + ty*((1-tx)*vx[c]+tx*vx[d])
	dy := (1-ty)*((1-tx)*vy[a]+tx*vy[b]) + ty*((1-tx)*vy[c]+tx*vy[d])
	return dx, dy
}
