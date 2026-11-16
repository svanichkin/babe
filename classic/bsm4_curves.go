package classic

// Edge curves (experimental, Encoder.Curves, -curves=N). The encoder finds
// the edges of luma (Gaussian blur, Sobel, thinning, hysteresis), links them
// into chains, keeps their points within a tolerance (Douglas-Peucker) and
// samples the colours on both sides of each point. The decoder draws each
// curve through its points (Catmull-Rom) and corrects the decoded image
// beside it: the side colours less the decoded ones are fixed one pixel off
// the curve and spread by screened diffusion within a band, so an edge the
// tree blurred comes back sharp. The curves follow the hybrid's classic
// layer in their own context-coded section; the low bit of that layer's
// length says whether they are there. Float arithmetic: not yet bit-exact
// across architectures.

import (
	"math"
	"sort"
)

type crvPt struct{ x, y float64 }

type crvCurve struct {
	p    []crvPt
	dirs []int    // turtle: the direction of each step
	l, r [][3]int // quantized YCbCr per point, left and right
}

type crvParams struct {
	sigma, hi, lo, tol, side, sideC, alpha float64
	// A curve is kept with at most maxDensity points per 10 pixels (0: any)
	// and a mean luma step across it of at least minContrast.
	maxDensity, minContrast float64
	// cstep is the least length of curve between points carrying colours
	// (the others interpolate them; 0: every point), grid the grid of the
	// points' coordinates.
	cstep float64
	grid  int
	// step (0: points kept by tol instead) and smooth: turtle curves.
	step, smooth   float64
	minLen, qy, qc int
	// outer keeps the outer curves alone (Encoder.CurveOuter).
	outer bool
}

// crvLevel is the parameters of level 1 (main curves) to 4 (detailed).
func crvLevel(l int) crvParams {
	p := crvParams{side: 2, sideC: 4, alpha: 0.02, lo: 0.5, sigma: 1.5, cstep: 12, grid: 2, step: 5, smooth: 3}
	switch l {
	case 1:
		p.hi, p.minLen, p.tol, p.qy, p.qc, p.sigma = 0.6, 40, 3, 32, 32, 2.5
	case 2:
		p.hi, p.minLen, p.tol, p.qy, p.qc = 0.85, 20, 2, 24, 16
	case 3:
		p.hi, p.minLen, p.tol, p.qy, p.qc = 0.85, 12, 1.5, 16, 16
	default:
		p.hi, p.lo, p.minLen, p.tol, p.qy, p.qc, p.sigma = 0.7, 0.4, 8, 1, 12, 12, 1.2
		p.minContrast = 20
		// Full precision: every point's colours, coordinates in pixels.
		p.cstep, p.grid, p.step = 0, 1, 0
	}
	return p
}

func (p *crvParams) quant(c [3]float64) [3]int {
	q := [3]float64{float64(p.qy), float64(p.qc), float64(p.qc)}
	return [3]int{int(math.Round(c[0] / q[0])), int(math.Round(c[1] / q[1])), int(math.Round(c[2] / q[2]))}
}

func (p *crvParams) dequant(c [3]int) [3]float64 {
	q := [3]int{p.qy, p.qc, p.qc}
	var o [3]float64
	for k := range o {
		o[k] = math.Min(255, float64(c[k]*q[k]))
	}
	return o
}

// findCurves finds the curves of level of the w x h planes (cb, cr nil:
// grey).
func findCurves(p *crvParams, yp, cb, cr []byte, W, H int) []crvCurve {
	Y := make([]float64, W*H)
	for i, v := range yp[:W*H] {
		Y[i] = float64(v)
	}
	if cb == nil {
		cb, cr = make([]byte, W*H), make([]byte, W*H)
		for i := range cb {
			cb[i], cr[i] = 128, 128
		}
	}
	var out []crvCurve
	for _, c := range crvLink(crvCanny(p, Y, W, H), W, H) {
		if len(c) < p.minLen {
			continue
		}
		if p.step > 0 {
			pts, dirs := crvTurtlePath(c, p, float64(p.grid))
			if pts == nil {
				continue
			}
			cv := crvCurve{p: pts, dirs: dirs}
			crvSides(p, &cv, Y, cb, cr, W, H)
			if crvKeep(p, &cv) {
				out = append(out, cv)
			}
			continue
		}
		pts := crvSimplify(p, c)
		if g := float64(p.grid); g > 1 {
			// Points on the coarser grid, repeats dropped.
			q := pts[:0:0]
			for _, t := range pts {
				t = crvPt{math.Round(t.x/g) * g, math.Round(t.y/g) * g}
				if len(q) == 0 || q[len(q)-1] != t {
					q = append(q, t)
				}
			}
			if len(q) < 2 {
				continue
			}
			pts = q
		}
		cv := crvCurve{p: pts}
		crvSides(p, &cv, Y, cb, cr, W, H)
		if crvKeep(p, &cv) {
			out = append(out, cv)
		}
	}
	if p.outer {
		out = crvOuter(out, W, H)
	}
	// By their starts, row-major: the starts code as steps.
	sort.SliceStable(out, func(i, j int) bool {
		a, b := out[i].p[0], out[j].p[0]
		return a.y < b.y || a.y == b.y && a.x < b.x
	})
	return out
}

// crvKeys marks the points of p that carry colours: the ends and the first
// point at least step along the curve from the last marked.
func crvKeys(p []crvPt, step float64) []bool {
	k := make([]bool, len(p))
	k[0], k[len(p)-1] = true, true
	run := 0.0
	for j := 1; j < len(p)-1; j++ {
		run += math.Hypot(p[j].x-p[j-1].x, p[j].y-p[j-1].y)
		if run >= step {
			k[j], run = true, 0
		}
	}
	return k
}

// crvFill interpolates the colours of the points between keys by length.
func crvFill(c *crvCurve, key []bool) {
	last := 0
	for j := 1; j < len(c.p); j++ {
		if !key[j] {
			continue
		}
		total := 0.0
		for i := last + 1; i <= j; i++ {
			total += math.Hypot(c.p[i].x-c.p[i-1].x, c.p[i].y-c.p[i-1].y)
		}
		run := 0.0
		for i := last + 1; i < j; i++ {
			run += math.Hypot(c.p[i].x-c.p[i-1].x, c.p[i].y-c.p[i-1].y)
			t := run / max(total, 1e-9)
			for k := 0; k < 3; k++ {
				c.l[i][k] = int(math.Round(float64(c.l[last][k]) + t*float64(c.l[j][k]-c.l[last][k])))
				c.r[i][k] = int(math.Round(float64(c.r[last][k]) + t*float64(c.r[j][k]-c.r[last][k])))
			}
		}
		last = j
	}
}

// crvStats returns the length of curve c, its points per 10 pixels of
// length (how wiggly) and its mean luma step across.
func crvStats(p *crvParams, c *crvCurve) (length, density, contrast float64) {
	for j := 1; j < len(c.p); j++ {
		length += math.Hypot(c.p[j].x-c.p[j-1].x, c.p[j].y-c.p[j-1].y)
	}
	for j := range c.p {
		contrast += math.Abs(float64(c.l[j][0]-c.r[j][0]) * float64(p.qy))
	}
	return length, 10 * float64(len(c.p)) / max(length, 1), contrast / float64(len(c.p))
}

// crvKeep reports whether curve c passes the filters.
func crvKeep(p *crvParams, c *crvCurve) bool {
	_, d, ct := crvStats(p, c)
	return (p.maxDensity == 0 || d <= p.maxDensity) && ct >= p.minContrast
}

// crvOuter keeps the curves seen from outside: the curves drawn on a map,
// gaps of up to crvOuterGap pixels closed, the map filled from the image's
// border without crossing them; a curve is outer when at least half its
// drawn pixels have filled ones within crvOuterNear pixels.
func crvOuter(cs []crvCurve, W, H int) []crvCurve {
	const crvOuterGap, crvOuterNear = 4, 3
	wall := make([]bool, W*H)
	var own [][]int32 // the pixels of each curve
	for i := range cs {
		var px []int32
		c := &cs[i]
		for j := 0; j+1 < len(c.p); j++ {
			a, b := c.p[j], c.p[j+1]
			n := max(1, int(math.Ceil(math.Hypot(b.x-a.x, b.y-a.y)*2)))
			for s := 0; s <= n; s++ {
				t := float64(s) / float64(n)
				x, y := int(math.Round(a.x+t*(b.x-a.x))), int(math.Round(a.y+t*(b.y-a.y)))
				if x >= 0 && y >= 0 && x < W && y < H {
					wall[y*W+x] = true
					px = append(px, int32(y*W+x))
				}
			}
		}
		own = append(own, px)
	}
	// Closing: dilate by the gap's half, fill, then the walls are the
	// dilated ones (gaps up to crvOuterGap no longer leak).
	r := crvOuterGap / 2
	thick := make([]bool, W*H)
	for i, on := range wall {
		if !on {
			continue
		}
		x, y := i%W, i/W
		for dy := -r; dy <= r; dy++ {
			for dx := -r; dx <= r; dx++ {
				if xx, yy := x+dx, y+dy; xx >= 0 && yy >= 0 && xx < W && yy < H {
					thick[yy*W+xx] = true
				}
			}
		}
	}
	outside := make([]bool, W*H)
	var stack []int32
	push := func(x, y int) {
		i := y*W + x
		if !thick[i] && !outside[i] {
			outside[i] = true
			stack = append(stack, int32(i))
		}
	}
	for x := 0; x < W; x++ {
		push(x, 0)
		push(x, H-1)
	}
	for y := 0; y < H; y++ {
		push(0, y)
		push(W-1, y)
	}
	for len(stack) > 0 {
		i := int(stack[len(stack)-1])
		stack = stack[:len(stack)-1]
		x, y := i%W, i/W
		if x > 0 {
			push(x-1, y)
		}
		if x < W-1 {
			push(x+1, y)
		}
		if y > 0 {
			push(x, y-1)
		}
		if y < H-1 {
			push(x, y+1)
		}
	}
	near := r + crvOuterNear
	var out []crvCurve
	for i, px := range own {
		hit := 0
		for _, q := range px {
			x, y := int(q)%W, int(q)/W
			found := false
			for dy := -near; dy <= near && !found; dy++ {
				for dx := -near; dx <= near; dx++ {
					if xx, yy := x+dx, y+dy; xx >= 0 && yy >= 0 && xx < W && yy < H && outside[yy*W+xx] {
						found = true
						break
					}
				}
			}
			if found {
				hit++
			}
		}
		if 2*hit >= len(px) {
			out = append(out, cs[i])
		}
	}
	return out
}

// crvSides samples the colours beside the points of cv.
func crvSides(p *crvParams, cv *crvCurve, Y []float64, cb, cr []byte, W, H int) {
	pts := cv.p
	cv.l, cv.r = cv.l[:0], cv.r[:0]
	for i := range pts {
		n := crvNormalAt(pts, i)
		// Luma beside the edge, chroma (blurred in most sources) farther.
		l := crvSample(Y, cb, cr, W, H, pts[i].x+n.x*p.side, pts[i].y+n.y*p.side)
		r := crvSample(Y, cb, cr, W, H, pts[i].x-n.x*p.side, pts[i].y-n.y*p.side)
		lc := crvSample(Y, cb, cr, W, H, pts[i].x+n.x*p.sideC, pts[i].y+n.y*p.sideC)
		rc := crvSample(Y, cb, cr, W, H, pts[i].x-n.x*p.sideC, pts[i].y-n.y*p.sideC)
		l[1], l[2], r[1], r[2] = lc[1], lc[2], rc[1], rc[2]
		cv.l = append(cv.l, p.quant(l))
		cv.r = append(cv.r, p.quant(r))
	}
}

// Turtle curves (levels 1 to 3): a curve is its start, then steps of
// p.step pixels along the chain smoothed over p.smooth pixels each way, each
// in one of crvDirs directions, coded as turns.

const crvDirs = 16

var crvUnit = func() (t [crvDirs]crvPt) {
	for d := range t {
		a := 2 * math.Pi * float64(d) / crvDirs
		t[d] = crvPt{math.Cos(a), math.Sin(a)}
	}
	return
}()

// crvTurtlePath follows chain c from its first pixel (rounded to the grid)
// in steps of s pixels, each in the direction that lands nearest the
// chain's point at the same length.
func crvTurtlePath(c []crvPt, p *crvParams, g float64) ([]crvPt, []int) {
	s := p.step
	if r := int(p.smooth); r > 0 {
		// The chain smoothed: the staircase of pixels is not the edge.
		sm := make([]crvPt, len(c))
		for i := range c {
			var x, y, n float64
			for j := max(0, i-r); j <= min(len(c)-1, i+r); j++ {
				x, y, n = x+c[j].x, y+c[j].y, n+1
			}
			sm[i] = crvPt{x / n, y / n}
		}
		sm[0], sm[len(c)-1] = c[0], c[len(c)-1]
		c = sm
	}
	cum := make([]float64, len(c))
	for i := 1; i < len(c); i++ {
		cum[i] = cum[i-1] + math.Hypot(c[i].x-c[i-1].x, c[i].y-c[i-1].y)
	}
	n := int(cum[len(c)-1] / s)
	if n < 1 {
		return nil, nil
	}
	at := func(l float64) crvPt {
		i := sort.SearchFloat64s(cum, l)
		if i <= 0 {
			return c[0]
		}
		if i >= len(c) {
			return c[len(c)-1]
		}
		t := (l - cum[i-1]) / max(cum[i]-cum[i-1], 1e-9)
		return crvPt{c[i-1].x + t*(c[i].x-c[i-1].x), c[i-1].y + t*(c[i].y-c[i-1].y)}
	}
	dist2 := func(a, b crvPt) float64 { return (a.x-b.x)*(a.x-b.x) + (a.y-b.y)*(a.y-b.y) }
	// greedy steps cnt times from q, each in the direction nearest its target.
	greedy := func(q crvPt, k, cnt int) ([]int, []crvPt, float64) {
		var ds []int
		var ps []crvPt
		e := 0.0
		for i := 0; i < cnt; i++ {
			tg := at(float64(k+i) * s)
			best, bd := 0, math.Inf(1)
			for d, u := range crvUnit {
				if v := dist2(crvPt{q.x + s*u.x, q.y + s*u.y}, tg); v < bd {
					best, bd = d, v
				}
			}
			q = crvPt{q.x + s*crvUnit[best].x, q.y + s*crvUnit[best].y}
			ds, ps, e = append(ds, best), append(ps, q), e+bd
		}
		return ds, ps, e
	}
	pts := []crvPt{{math.Round(c[0].x/g) * g, math.Round(c[0].y/g) * g}}
	dirs, ps, _ := greedy(pts[0], 1, 1)
	pts = append(pts, ps...)
	for k := 2; k <= n; k++ {
		ds, ps, _ := greedy(pts[k-1], k, 1)
		dirs, pts = append(dirs, ds...), append(pts, ps...)
	}
	return pts, dirs
}

type crvModels struct {
	count, npts uintModel
	sy, sx      uintModel
	sxBits      bitModel
	gz, gs      [2]bitModel
	gm          [2]uintModel
	tz, ts      [5]bitModel
	tm          [5]uintModel
	cz, cs      [6]bitModel
	cm          [6]uintModel
}

func newCrvModels() *crvModels {
	m := &crvModels{}
	resetBitModels(m.count[:])
	resetBitModels(m.npts[:])
	resetBitModels(m.sy[:])
	resetBitModels(m.sx[:])
	m.sxBits = bitModel{prob: 1 << 15}
	for k := 0; k < 2; k++ {
		m.gz[k], m.gs[k] = bitModel{prob: 1 << 15}, bitModel{prob: 1 << 15}
		resetBitModels(m.gm[k][:])
	}
	for k := 0; k < 5; k++ {
		m.tz[k], m.ts[k] = bitModel{prob: 1 << 15}, bitModel{prob: 1 << 15}
		resetBitModels(m.tm[k][:])
	}
	for k := 0; k < 6; k++ {
		m.cz[k], m.cs[k] = bitModel{prob: 1 << 15}, bitModel{prob: 1 << 15}
		resetBitModels(m.cm[k][:])
	}
	return m
}

// crvRef samples the decoded image pix around (x, y): YCbCr, 3 x 3 mean.
func crvRef(pix []byte, stride, W, H int, x, y float64) [3]float64 {
	var v [3]float64
	cx, cy := int(math.Round(x)), int(math.Round(y))
	for dy := -1; dy <= 1; dy++ {
		for dx := -1; dx <= 1; dx++ {
			o := min(H-1, max(0, cy+dy))*stride + min(W-1, max(0, cx+dx))*4
			r, g, b := float64(pix[o]), float64(pix[o+1]), float64(pix[o+2])
			v[0] += 0.299*r + 0.587*g + 0.114*b
			v[1] += -0.168736*r - 0.331264*g + 0.5*b + 128
			v[2] += 0.5*r - 0.418688*g - 0.081312*b + 128
		}
	}
	return [3]float64{v[0] / 9, v[1] / 9, v[2] / 9}
}

// codeCurves codes the curves of level (encoder: cs given; decoder: read);
// their colours as differences from the decoded image pix (nil: none).
func codeCurves(sc *symCoder, level int, cs []crvCurve, pix []byte, stride, W, H int) (int, []crvCurve) {
	level = int(sc.direct(uint32(level-1), 2)) + 1
	p := crvLevel(level)
	m := newCrvModels()
	n := int(sc.uint(&m.count, uint32(len(cs))))
	if sc.d != nil {
		if n > W*H {
			return level, nil
		}
		cs = make([]crvCurve, n)
	}
	xbits := 0
	for 1<<xbits < (W+p.grid-1)/p.grid {
		xbits++
	}
	mid := [3]int{128 / p.qy, 128 / p.qc, 128 / p.qc}
	prevStart := crvPt{0, 0}
	for i := range cs {
		c := &cs[i]
		statsCat = statCurveGeo
		np := int(sc.uint(&m.npts, uint32(max(0, len(c.p)-2)))) + 2
		if sc.d != nil {
			if np > W*H {
				return level, nil
			}
			c.p, c.l, c.r = make([]crvPt, np), make([][3]int, np), make([][3]int, np)
		}
		// The start: rows down from the last start, then across (from it on
		// the same row).
		g := p.grid
		dy := int(sc.uint(&m.sy, uint32(int(c.p[0].y-prevStart.y)/g)))
		y := int(prevStart.y) + dy*g
		var x int
		if dy == 0 {
			x = int(prevStart.x) + g*int(sc.uint(&m.sx, uint32(int(c.p[0].x-prevStart.x)/g)))
		} else {
			x = g * int(sc.direct(uint32(int(c.p[0].x)/g), xbits))
		}
		c.p[0] = crvPt{float64(x), float64(y)}
		prevStart = c.p[0]
		if p.step > 0 {
			// The first direction, then each turn in the context of the last.
			if sc.d != nil {
				c.dirs = make([]int, np-1)
			}
			d := int(sc.direct(uint32(c.dirs[0]), 4))
			c.dirs[0] = d
			last := 0
			for j := 1; j < np-1; j++ {
				t := (c.dirs[j]-d+crvDirs+crvDirs/2)%crvDirs - crvDirs/2
				ctx := max(-2, min(2, last)) + 2
				t = sc.signed(&m.tz[ctx], &m.ts[ctx], &m.tm[ctx], t)
				d = (d + t + crvDirs) % crvDirs
				c.dirs[j], last = d, t
			}
			for j := 1; j < np; j++ {
				u := crvUnit[c.dirs[j-1]]
				c.p[j] = crvPt{c.p[j-1].x + p.step*u.x, c.p[j-1].y + p.step*u.y}
			}
		} else {
			for j := 1; j < np; j++ {
				dx := sc.signed(&m.gz[0], &m.gs[0], &m.gm[0], int(c.p[j].x-c.p[j-1].x)/g)
				dy := sc.signed(&m.gz[1], &m.gs[1], &m.gm[1], int(c.p[j].y-c.p[j-1].y)/g)
				c.p[j] = crvPt{c.p[j-1].x + float64(dx*g), c.p[j-1].y + float64(dy*g)}
			}
		}
		// Colours, at the key points: the differences from the decoded image
		// beside the point (none without it), each from the last key's.
		statsCat = statCurveCol
		key := crvKeys(c.p, p.cstep)
		var lastL, lastR [3]int
		for j := 0; j < np; j++ {
			if !key[j] {
				continue
			}
			var refL, refR [3]int
			if pix != nil {
				n := crvNormalAt(c.p, j)
				q := c.p[j]
				l := crvRef(pix, stride, W, H, q.x+n.x*p.side, q.y+n.y*p.side)
				r := crvRef(pix, stride, W, H, q.x-n.x*p.side, q.y-n.y*p.side)
				lc := crvRef(pix, stride, W, H, q.x+n.x*p.sideC, q.y+n.y*p.sideC)
				rc := crvRef(pix, stride, W, H, q.x-n.x*p.sideC, q.y-n.y*p.sideC)
				l[1], l[2], r[1], r[2] = lc[1], lc[2], rc[1], rc[2]
				refL, refR = p.quant(l), p.quant(r)
			} else {
				refL, refR = mid, mid
			}
			for k := 0; k < 3; k++ {
				dl := c.l[j][k] - refL[k]
				dl = lastL[k] + sc.signed(&m.cz[k], &m.cs[k], &m.cm[k], dl-lastL[k])
				c.l[j][k], lastL[k] = refL[k]+dl, dl
				dr := c.r[j][k] - refR[k]
				dr = lastR[k] + sc.signed(&m.cz[3+k], &m.cs[3+k], &m.cm[3+k], dr-lastR[k])
				c.r[j][k], lastR[k] = refR[k]+dr, dr
			}
		}
		if sc.d != nil {
			crvFill(c, key)
		}
	}
	return level, cs
}

// curveCellMasks marks, as the hybrid's classic cells, the cells the curves
// of level of luma yp pass through (the curves themselves are not coded).
func curveCellMasks(level int, outer bool, yp []byte, W, H int) []uint64 {
	const s, n = bsm4HybridSide, bsm3Tile / bsm4HybridSide
	p := crvLevel(level)
	p.outer = outer
	cs := findCurves(&p, yp, nil, nil, W, H)
	tilesX, tilesY := (W+bsm3Tile-1)/bsm3Tile, (H+bsm3Tile-1)/bsm3Tile
	masks := make([]uint64, tilesX*tilesY)
	for i := range cs {
		crvWalk(&p, &cs[i], func(q, _ crvPt, _, _ [3]float64) {
			x, y := int(math.Round(q.x)), int(math.Round(q.y))
			if x < 0 || y < 0 || x >= W || y >= H {
				return
			}
			cx, cy := x/s*s, y/s*s
			if cx+s > W || cy+s > H {
				return
			}
			tx, ty := x/bsm3Tile, y/bsm3Tile
			masks[ty*tilesX+tx] |= 1 << ((y%bsm3Tile)/s*n + (x%bsm3Tile)/s)
		})
	}
	return masks
}

// curveWeight is the error weight of the block (x, y, w, h) of a tile:
// 1 plus (curveW - 1) times the share of its cells on edge curves.
func (c *bsm3Coder) curveWeight(x, y, w, h int) float64 {
	if c.curveMasks == nil {
		return 1
	}
	const s, n = bsm4HybridSide, bsm3Tile / bsm4HybridSide
	tilesX := (c.ch.w + bsm3Tile - 1) / bsm3Tile
	m := c.curveMasks[(y/bsm3Tile)*tilesX+x/bsm3Tile]
	if m == 0 {
		return 1
	}
	lx, ly := x%bsm3Tile, y%bsm3Tile
	on, all := 0, 0
	for cy := ly / s; cy <= min(n-1, (ly+h-1)/s); cy++ {
		for cx := lx / s; cx <= min(n-1, (lx+w-1)/s); cx++ {
			// The block's pixels in the cell.
			px := min(lx+w, (cx+1)*s) - max(lx, cx*s)
			py := min(ly+h, (cy+1)*s) - max(ly, cy*s)
			all += px * py
			if m>>(cy*n+cx)&1 != 0 {
				on += px * py
			}
		}
	}
	return 1 + (c.curveW-1)*float64(on)/float64(all)
}

// encodeCurves is the section of the curves of level of the planes.
func encodeCurves(level int, outer bool, yp, cb, cr, pix []byte, stride, W, H int) []byte {
	p := crvLevel(level)
	p.outer = outer
	cs := findCurves(&p, yp, cb, cr, W, H)
	e := newCtxEncoder(nil)
	codeCurves(&symCoder{e: e}, level, cs, pix, stride, W, H)
	return e.finishShort()
}

// drawCurves decodes the curves section data and corrects the w x h RGBA
// image pix beside them.
func drawCurves(data []byte, pix []byte, stride, W, H int) error {
	d := newCtxDecoder(data)
	level, cs := codeCurves(&symCoder{d: d}, 1, nil, pix, stride, W, H)
	if err := d.err(); err != nil {
		return err
	}
	p := crvLevel(level)
	crvCorrect(&p, cs, pix, stride, W, H)
	return nil
}

// crvCorrect corrects pix beside the curves cs.
func crvCorrect(prm *crvParams, cs []crvCurve, pix []byte, stride, W, H int) {
	var c [3][]float32
	for k := range c {
		c[k] = make([]float32, W*H)
	}
	state := make([]uint8, W*H) // 1 fixed, 2 in the band
	var fixed []int32
	ycc := func(i int) (float64, float64, float64) {
		o := (i/W)*stride + (i%W)*4
		r, g, b := float64(pix[o]), float64(pix[o+1]), float64(pix[o+2])
		return 0.299*r + 0.587*g + 0.114*b, -0.168736*r - 0.331264*g + 0.5*b + 128, 0.5*r - 0.418688*g - 0.081312*b + 128
	}
	set := func(x, y float64, v [3]float64) {
		xi, yi := int(math.Round(x)), int(math.Round(y))
		if xi >= 0 && yi >= 0 && xi < W && yi < H {
			i := yi*W + xi
			yy, cb, cr := ycc(i)
			c[0][i], c[1][i], c[2][i] = float32(v[0]-yy), float32(v[1]-cb), float32(v[2]-cr)
			if state[i] != 1 {
				state[i] = 1
				fixed = append(fixed, int32(i))
			}
		}
	}
	for i := range cs {
		crvWalk(prm, &cs[i], func(p, tan crvPt, l, r [3]float64) {
			tl := math.Hypot(tan.x, tan.y)
			if tl == 0 {
				return
			}
			n := crvPt{-tan.y / tl, tan.x / tl}
			set(p.x+n.x, p.y+n.y, l)
			set(p.x-n.x, p.y-n.y, r)
		})
	}
	band := 12 + int(4/math.Sqrt(prm.alpha))
	front := fixed
	var cells [2][]int32 // the band by parity
	for d := 0; d < band && len(front) > 0; d++ {
		var next []int32
		for _, i := range front {
			x, y := int(i)%W, int(i)/W
			for _, q := range [4][2]int{{1, 0}, {-1, 0}, {0, 1}, {0, -1}} {
				xx, yy := x+q[0], y+q[1]
				if xx < 0 || yy < 0 || xx >= W || yy >= H {
					continue
				}
				j := yy*W + xx
				if state[j] == 0 {
					state[j] = 2
					next = append(next, int32(j))
					cells[(xx+yy)&1] = append(cells[(xx+yy)&1], int32(j))
				}
			}
		}
		front = next
	}
	kk := float32(1 + prm.alpha)
	for it := 0; it < 60; it++ {
		for par := 0; par < 2; par++ {
			for _, i := range cells[par] {
				x, y := int(i)%W, int(i)/W
				for k := 0; k < 3; k++ {
					ck := c[k]
					var s, n float32
					if x > 0 {
						s, n = s+ck[i-1], n+1
					}
					if x < W-1 {
						s, n = s+ck[i+1], n+1
					}
					if y > 0 {
						s, n = s+ck[int(i)-W], n+1
					}
					if y < H-1 {
						s, n = s+ck[int(i)+W], n+1
					}
					ck[i] = s / (n * kk)
				}
			}
		}
	}
	for i, st := range state {
		if st == 0 {
			continue
		}
		yy, cb, cr := ycc(i)
		y := yy + float64(c[0][i])
		u := cb + float64(c[1][i]) - 128
		v := cr + float64(c[2][i]) - 128
		o := (i/W)*stride + (i%W)*4
		for k, val := range [3]float64{y + 1.402*v, y - 0.344136*u - 0.714136*v, y + 1.772*u} {
			pix[o+k] = uint8(math.Max(0, math.Min(255, math.Round(val))))
		}
	}
}

func crvCanny(p *crvParams, Y []float64, W, H int) []bool {
	b := crvBlur(Y, W, H, p.sigma)
	mag := make([]float64, W*H)
	dir := make([]uint8, W*H)
	at := func(x, y int) float64 { return b[min(H-1, max(0, y))*W+min(W-1, max(0, x))] }
	for y := 0; y < H; y++ {
		for x := 0; x < W; x++ {
			gx := at(x+1, y-1) + 2*at(x+1, y) + at(x+1, y+1) - at(x-1, y-1) - 2*at(x-1, y) - at(x-1, y+1)
			gy := at(x-1, y+1) + 2*at(x, y+1) + at(x+1, y+1) - at(x-1, y-1) - 2*at(x, y-1) - at(x+1, y-1)
			mag[y*W+x] = math.Hypot(gx, gy)
			a := math.Atan2(gy, gx) * 180 / math.Pi
			if a < 0 {
				a += 180
			}
			switch {
			case a < 22.5 || a >= 157.5:
				dir[y*W+x] = 0
			case a < 67.5:
				dir[y*W+x] = 1
			case a < 112.5:
				dir[y*W+x] = 2
			default:
				dir[y*W+x] = 3
			}
		}
	}
	nms := make([]float64, W*H)
	var vals []float64
	for y := 1; y < H-1; y++ {
		for x := 1; x < W-1; x++ {
			m := mag[y*W+x]
			var a, c float64
			switch dir[y*W+x] {
			case 0:
				a, c = mag[y*W+x-1], mag[y*W+x+1]
			case 1:
				a, c = mag[(y-1)*W+x-1], mag[(y+1)*W+x+1]
			case 2:
				a, c = mag[(y-1)*W+x], mag[(y+1)*W+x]
			default:
				a, c = mag[(y-1)*W+x+1], mag[(y+1)*W+x-1]
			}
			if m >= a && m >= c && m > 4 {
				nms[y*W+x] = m
				vals = append(vals, m)
			}
		}
	}
	sort.Float64s(vals)
	hi := 1e9
	if len(vals) > 0 {
		hi = vals[min(len(vals)-1, int(p.hi*float64(len(vals))))]
	}
	lo := hi * p.lo
	e := make([]bool, W*H)
	var stack []int
	for i, m := range nms {
		if m >= hi {
			e[i] = true
			stack = append(stack, i)
		}
	}
	for len(stack) > 0 {
		i := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		x, y := i%W, i/W
		for dy := -1; dy <= 1; dy++ {
			for dx := -1; dx <= 1; dx++ {
				xx, yy := x+dx, y+dy
				if xx < 0 || yy < 0 || xx >= W || yy >= H {
					continue
				}
				j := yy*W + xx
				if !e[j] && nms[j] >= lo {
					e[j] = true
					stack = append(stack, j)
				}
			}
		}
	}
	return e
}

func crvBlur(Y []float64, W, H int, s float64) []float64 {
	r := int(math.Ceil(3 * s))
	k := make([]float64, 2*r+1)
	sum := 0.0
	for i := range k {
		d := float64(i - r)
		k[i] = math.Exp(-d * d / (2 * s * s))
		sum += k[i]
	}
	for i := range k {
		k[i] /= sum
	}
	t := make([]float64, W*H)
	o := make([]float64, W*H)
	for y := 0; y < H; y++ {
		for x := 0; x < W; x++ {
			v := 0.0
			for i, w := range k {
				v += w * Y[y*W+min(W-1, max(0, x+i-r))]
			}
			t[y*W+x] = v
		}
	}
	for y := 0; y < H; y++ {
		for x := 0; x < W; x++ {
			v := 0.0
			for i, w := range k {
				v += w * t[min(H-1, max(0, y+i-r))*W+x]
			}
			o[y*W+x] = v
		}
	}
	return o
}

func crvLink(e []bool, W, H int) [][]crvPt {
	seen := make([]bool, W*H)
	nb := func(i int) []int {
		x, y := i%W, i/W
		var out []int
		// 4-neighbours first.
		for _, d := range [8][2]int{{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {-1, 1}, {1, -1}, {-1, -1}} {
			xx, yy := x+d[0], y+d[1]
			if xx >= 0 && yy >= 0 && xx < W && yy < H && e[yy*W+xx] {
				out = append(out, yy*W+xx)
			}
		}
		return out
	}
	trace := func(s int) []crvPt {
		var c []crvPt
		i := s
		for {
			seen[i] = true
			c = append(c, crvPt{float64(i % W), float64(i / W)})
			next := -1
			for _, j := range nb(i) {
				if !seen[j] {
					next = j
					break
				}
			}
			if next < 0 {
				return c
			}
			i = next
		}
	}
	var out [][]crvPt
	for pass := 0; pass < 2; pass++ {
		for i := range e {
			if !e[i] || seen[i] {
				continue
			}
			if pass == 0 {
				free := 0
				for _, j := range nb(i) {
					if !seen[j] {
						free++
					}
				}
				if free != 1 {
					continue
				}
			}
			out = append(out, trace(i))
		}
	}
	return out
}

func crvSimplify(p *crvParams, c []crvPt) []crvPt {
	keep := make([]bool, len(c))
	keep[0], keep[len(c)-1] = true, true
	var rec func(a, b int)
	rec = func(a, b int) {
		best, bd := -1, p.tol
		dx, dy := c[b].x-c[a].x, c[b].y-c[a].y
		l := math.Hypot(dx, dy)
		for i := a + 1; i < b; i++ {
			var d float64
			if l == 0 {
				d = math.Hypot(c[i].x-c[a].x, c[i].y-c[a].y)
			} else {
				d = math.Abs(dy*(c[i].x-c[a].x)-dx*(c[i].y-c[a].y)) / l
			}
			if d > bd {
				best, bd = i, d
			}
		}
		if best >= 0 {
			keep[best] = true
			rec(a, best)
			rec(best, b)
		}
	}
	rec(0, len(c)-1)
	var out []crvPt
	for i, k := range keep {
		if k {
			out = append(out, c[i])
		}
	}
	return out
}

func crvNormalAt(p []crvPt, i int) crvPt {
	a, b := p[max(0, i-1)], p[min(len(p)-1, i+1)]
	dx, dy := b.x-a.x, b.y-a.y
	l := math.Hypot(dx, dy)
	if l == 0 {
		return crvPt{0, 0}
	}
	return crvPt{-dy / l, dx / l}
}

func crvSample(Y []float64, cb, cr []uint8, W, H int, x, y float64) [3]float64 {
	var v [3]float64
	cx, cy := int(math.Round(x)), int(math.Round(y))
	for dy := -1; dy <= 1; dy++ {
		for dx := -1; dx <= 1; dx++ {
			i := min(H-1, max(0, cy+dy))*W + min(W-1, max(0, cx+dx))
			v[0] += Y[i]
			v[1] += float64(cb[i])
			v[2] += float64(cr[i])
		}
	}
	return [3]float64{v[0] / 9, v[1] / 9, v[2] / 9}
}

func crvCatmull(p []crvPt, i int, t float64) crvPt {
	p0, p1, p2, p3 := p[max(0, i-1)], p[i], p[min(len(p)-1, i+1)], p[min(len(p)-1, i+2)]
	t2, t3 := t*t, t*t*t
	f := func(a, b, c, d float64) float64 {
		return 0.5 * (2*b + (-a+c)*t + (2*a-5*b+4*c-d)*t2 + (-a+3*b-3*c+d)*t3)
	}
	return crvPt{f(p0.x, p1.x, p2.x, p3.x), f(p0.y, p1.y, p2.y, p3.y)}
}

func crvWalk(prm *crvParams, c *crvCurve, fn func(p, tan crvPt, l, r [3]float64)) {
	if len(c.p) == 1 {
		return
	}
	for i := 0; i+1 < len(c.p); i++ {
		l := math.Hypot(c.p[i+1].x-c.p[i].x, c.p[i+1].y-c.p[i].y)
		n := max(1, int(l*4))
		la, lb := prm.dequant(c.l[i]), prm.dequant(c.l[i+1])
		ra, rb := prm.dequant(c.r[i]), prm.dequant(c.r[i+1])
		for s := 0; s <= n; s++ {
			t := float64(s) / float64(n)
			p := crvCatmull(c.p, i, t)
			q := crvCatmull(c.p, i, math.Min(1, t+0.01))
			if t >= 0.99 {
				q = p
				p = crvCatmull(c.p, i, t-0.01)
			}
			tan := crvPt{q.x - p.x, q.y - p.y}
			var lc, rc [3]float64
			for k := 0; k < 3; k++ {
				lc[k] = la[k] + (lb[k]-la[k])*t
				rc[k] = ra[k] + (rb[k]-ra[k])*t
			}
			fn(p, tan, lc, rc)
		}
	}
}
