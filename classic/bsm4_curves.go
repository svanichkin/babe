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
// length says whether they are there. Everything the decoder computes is in
// integers (points in 1/16 pixel), so it draws the same on every
// architecture; only the encoder's search uses floats.

import (
	"image/color"
	"math"
	"runtime"
	"sort"
	"sync"
	"sync/atomic"
)

// crvPt is a point of the encoder's search (pixels, float).
type crvPt struct{ x, y float64 }

// crvQ is a point of a coded curve, in 1/16 pixel.
type crvQ struct{ x, y int32 }

// crvQOf rounds p to 1/16 pixel.
func crvQOf(p crvPt) crvQ {
	return crvQ{int32(math.Round(p.x * 16)), int32(math.Round(p.y * 16))}
}

func (q crvQ) f() crvPt { return crvPt{float64(q.x) / 16, float64(q.y) / 16} }

// isqrt is the floor of the square root of n >= 0.
func isqrt(n int64) int64 {
	if n <= 0 {
		return 0
	}
	r := int64(math.Sqrt(float64(n))) // near; made exact below
	for r*r > n {
		r--
	}
	for (r+1)*(r+1) <= n {
		r++
	}
	return r
}

// rdiv is a / b rounded to nearest (halves away from zero), b > 0.
func rdiv(a, b int64) int64 {
	if a >= 0 {
		return (a + b/2) / b
	}
	return -((-a + b/2) / b)
}

// crvLen is the length of b - a in 1/16 pixel.
func crvLen(a, b crvQ) int64 {
	dx, dy := int64(b.x-a.x), int64(b.y-a.y)
	return isqrt(dx*dx + dy*dy)
}

// crvChromaEvery: the curves' chroma is kept at every crvChromaEvery-th
// colour key (chroma changes slowly along an edge; 4 looks the same as 1,
// 12% smaller).
const crvChromaEvery = 4

// crvUint codes v with m (which holds values below 1<<17), values from
// crvBig on as crvBig then the rest in 32 direct bits.
func crvUint(sc *symCoder, m *uintModel, v uint32) uint32 {
	const crvBig = 1<<16 - 1
	if u := sc.uint(m, min(v, crvBig)); u < crvBig {
		return u
	}
	return crvBig + sc.direct(v-crvBig, 32)
}

// crvKeepLost drops the edge pixels the decoded luma p.dec kept: the step
// across the edge (between ±3 px along the luma gradient) there is at most
// p.lost levels below the source's.
func crvKeepLost(p *crvParams, e []bool, Y []float64, W, H int) {
	at := func(f func(i int) float64, x, y float64) float64 {
		x, y = max(0, min(float64(W-1), x)), max(0, min(float64(H-1), y))
		x0, y0 := int(x), int(y)
		x1, y1 := min(W-1, x0+1), min(H-1, y0+1)
		fx, fy := x-float64(x0), y-float64(y0)
		a := f(y0*W+x0)*(1-fx) + f(y0*W+x1)*fx
		b := f(y1*W+x0)*(1-fx) + f(y1*W+x1)*fx
		return a*(1-fy) + b*fy
	}
	src := func(i int) float64 { return Y[i] }
	dec := func(i int) float64 { return float64(p.dec[i]) }
	py := func(x, y int) float64 { return Y[min(H-1, max(0, y))*W+min(W-1, max(0, x))] }
	for i, on := range e {
		if !on {
			continue
		}
		x, y := i%W, i/W
		gx := py(x+1, y-1) + 2*py(x+1, y) + py(x+1, y+1) - py(x-1, y-1) - 2*py(x-1, y) - py(x-1, y+1)
		gy := py(x-1, y+1) + 2*py(x, y+1) + py(x+1, y+1) - py(x-1, y-1) - 2*py(x, y-1) - py(x+1, y-1)
		g := math.Hypot(gx, gy)
		if g == 0 {
			e[i] = false
			continue
		}
		nx, ny := 3*gx/g, 3*gy/g
		fx, fy := float64(x), float64(y)
		cs := at(src, fx+nx, fy+ny) - at(src, fx-nx, fy-ny)
		cd := at(dec, fx+nx, fy+ny) - at(dec, fx-nx, fy-ny)
		// The step lost (a reversed one counts as lost too).
		if math.Abs(cs)-cd*math.Copysign(1, cs) < p.lost {
			e[i] = false
		}
	}
}

// median3 is the middle of a, b and c.
func median3(a, b, c int) int { return max(min(a, b), min(max(a, b), c)) }

// crvPix is the pixel nearest a coordinate in 1/16 pixel.
func crvPix(v int64) int { return int((v + 8) >> 4) }

type crvCurve struct {
	p    []crvQ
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
	// minPx and maxTurn (Encoder.CurveMin, CurveCalm) keep the curves at
	// least minPx pixels long turning at most maxTurn degrees per 10 pixels
	// (0: any).
	minPx, maxTurn float64
	// luma draws the curves in luma alone (no chroma coded).
	luma bool
	// iters and band (decoder, 0: the defaults) are the diffusion's sweeps
	// and its band around the curves in pixels.
	iters, band int
	// parallel (encoder) runs the edge search on row bands in parallel.
	parallel bool
	// lost (Encoder.CurveLost) keeps the edges whose luma step across the
	// decoded image dec lost at least lost levels (0: all edges).
	lost float64
	dec  []byte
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

// quantI is quant of integer values (the decoder's references).
func (p *crvParams) quantI(c [3]int) [3]int {
	q := [3]int{p.qy, p.qc, p.qc}
	var o [3]int
	for k := range o {
		o[k] = (c[k] + q[k]/2) / q[k]
	}
	return o
}

func (p *crvParams) dequant(c [3]int) [3]int {
	q := [3]int{p.qy, p.qc, p.qc}
	var o [3]int
	for k := range o {
		o[k] = max(0, min(255, c[k]*q[k]))
	}
	return o
}

// findCurves finds the curves of level of the w x h planes (cb, cr nil:
// grey).
// crvF64 keeps the edge search's image-sized float buffers between
// searches: allocated afresh each time they cost about as much as the
// search's arithmetic (the pages committed again).
var crvF64 sync.Pool

// crvGetF64 returns a buffer of n floats (contents undefined).
func crvGetF64(n int) []float64 {
	if v, ok := crvF64.Get().(*[]float64); ok && cap(*v) >= n {
		return (*v)[:n]
	}
	return make([]float64, n)
}

// crvPutF64 gives a buffer back.
func crvPutF64(b []float64) { crvF64.Put(&b) }

func findCurves(p *crvParams, yp, cb, cr []byte, W, H int) []crvCurve {
	Y := crvGetF64(W * H)
	defer crvPutF64(Y)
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
	edges := crvCanny(p, Y, W, H)
	if p.lost > 0 && p.dec != nil {
		crvKeepLost(p, edges, Y, W, H)
	}
	links := crvLink(edges, W, H)
	// A chain of n pixels is at most n·√2 long: shorter than minPx/√2 it
	// cannot pass crvKeepShape, so it is not simplified.
	minLen := max(p.minLen, int(p.minPx/math.Sqrt2))
	for _, c := range links {
		if len(c) < minLen {
			continue
		}
		if p.step > 0 {
			pts, dirs := crvTurtlePath(c, p, float64(p.grid))
			if pts == nil {
				continue
			}
			cv := crvCurve{p: pts, dirs: dirs}
			if !crvKeepShape(p, &cv) {
				continue
			}
			crvSides(p, &cv, Y, cb, cr, W, H)
			if crvKeep(p, &cv) {
				out = append(out, cv)
			}
			continue
		}
		// Points on the grid (whole pixels at least), repeats dropped.
		g := float64(p.grid)
		var pts []crvQ
		for _, t := range crvSimplify(p, c) {
			q := crvQOf(crvPt{math.Round(t.x/g) * g, math.Round(t.y/g) * g})
			if len(pts) == 0 || pts[len(pts)-1] != q {
				pts = append(pts, q)
			}
		}
		if len(pts) < 2 {
			continue
		}
		cv := crvCurve{p: pts}
		if !crvKeepShape(p, &cv) {
			continue
		}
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
// point at least step pixels along the curve from the last marked.
func crvKeys(p []crvQ, step float64) []bool {
	k := make([]bool, len(p))
	k[0], k[len(p)-1] = true, true
	s16 := int64(step * 16)
	run := int64(0)
	for j := 1; j < len(p)-1; j++ {
		run += crvLen(p[j-1], p[j])
		if run >= s16 {
			k[j], run = true, 0
		}
	}
	return k
}

// crvFill interpolates the colours of the points between keys by length.
func crvFill(c *crvCurve, key []bool, k0, k1 int) {
	last := 0
	for j := 1; j < len(c.p); j++ {
		if !key[j] {
			continue
		}
		total := int64(0)
		for i := last + 1; i <= j; i++ {
			total += crvLen(c.p[i-1], c.p[i])
		}
		run := int64(0)
		for i := last + 1; i < j; i++ {
			run += crvLen(c.p[i-1], c.p[i])
			for k := k0; k < k1; k++ {
				if total == 0 {
					c.l[i][k], c.r[i][k] = c.l[last][k], c.r[last][k]
					continue
				}
				c.l[i][k] = c.l[last][k] + int(rdiv(int64(c.l[j][k]-c.l[last][k])*run, total))
				c.r[i][k] = c.r[last][k] + int(rdiv(int64(c.r[j][k]-c.r[last][k])*run, total))
			}
		}
		last = j
	}
}

// crvStats returns the length of curve c, its points per 10 pixels of
// length (how wiggly) and its mean luma step across.
func crvStats(p *crvParams, c *crvCurve) (length, density, contrast float64) {
	for j := 1; j < len(c.p); j++ {
		length += float64(crvLen(c.p[j-1], c.p[j])) / 16
	}
	for j := range c.p {
		contrast += math.Abs(float64(c.l[j][0]-c.r[j][0]) * float64(p.qy))
	}
	return length, 10 * float64(len(c.p)) / max(length, 1), contrast / float64(len(c.p))
}

// crvKeep reports whether curve c passes the filters.
func crvKeep(p *crvParams, c *crvCurve) bool {
	l, d, ct := crvStats(p, c)
	return (p.maxDensity == 0 || d <= p.maxDensity) && ct >= p.minContrast &&
		l >= p.minPx && (p.maxTurn == 0 || crvTurn(c, l) <= p.maxTurn)
}

// crvKeepShape is the part of crvKeep that needs no colours (length,
// density, turning): the side colours are sampled only for the curves that
// pass it (most chains are short).
func crvKeepShape(p *crvParams, c *crvCurve) bool {
	var l float64
	for j := 1; j < len(c.p); j++ {
		l += float64(crvLen(c.p[j-1], c.p[j])) / 16
	}
	d := 10 * float64(len(c.p)) / max(l, 1)
	return (p.maxDensity == 0 || d <= p.maxDensity) && l >= p.minPx && (p.maxTurn == 0 || crvTurn(c, l) <= p.maxTurn)
}

// crvTurn is how much curve c (length l) turns: the sum of the angles
// between its segments, in degrees per 10 pixels.
func crvTurn(c *crvCurve, l float64) float64 {
	sum := 0.0
	for j := 1; j+1 < len(c.p); j++ {
		a, b, d := c.p[j-1].f(), c.p[j].f(), c.p[j+1].f()
		t := math.Atan2(d.y-b.y, d.x-b.x) - math.Atan2(b.y-a.y, b.x-a.x)
		for t > math.Pi {
			t -= 2 * math.Pi
		}
		for t < -math.Pi {
			t += 2 * math.Pi
		}
		sum += math.Abs(t)
	}
	return sum * 180 / math.Pi * 10 / max(l, 1)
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
			a, b := c.p[j].f(), c.p[j+1].f()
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
		// Luma beside the edge, chroma (blurred in most sources) farther.
		at := func(d float64) [3]float64 {
			ox, oy := crvOffset(pts, i, int64(d*16))
			return crvSample(Y, cb, cr, W, H, float64(int64(pts[i].x)+ox)/16, float64(int64(pts[i].y)+oy)/16)
		}
		l, r := at(p.side), at(-p.side)
		lc, rc := at(p.sideC), at(-p.sideC)
		l[1], l[2], r[1], r[2] = lc[1], lc[2], rc[1], rc[2]
		cv.l = append(cv.l, p.quant(l))
		cv.r = append(cv.r, p.quant(r))
	}
}

// Turtle curves (levels 1 to 3): a curve is its start, then steps of
// p.step pixels along the chain smoothed over p.smooth pixels each way, each
// in one of crvDirs directions, coded as turns.

const crvDirs = 16

// crvUnitQ is the unit step of each direction in 1/4096: the cosine and
// sine of d·22.5 degrees, rounded (constants, the same everywhere).
var crvUnitQ = [crvDirs][2]int64{
	{4096, 0}, {3784, 1567}, {2896, 2896}, {1567, 3784},
	{0, 4096}, {-1567, 3784}, {-2896, 2896}, {-3784, 1567},
	{-4096, 0}, {-3784, -1567}, {-2896, -2896}, {-1567, -3784},
	{0, -4096}, {1567, -3784}, {2896, -2896}, {3784, -1567},
}

// crvStep is the point a step of s pixels from q in direction d.
func crvStep(q crvQ, s float64, d int) crvQ {
	s16 := int64(s * 16)
	u := crvUnitQ[d]
	return crvQ{q.x + int32(rdiv(s16*u[0], 4096)), q.y + int32(rdiv(s16*u[1], 4096))}
}

// crvTurtlePath follows chain c from its first pixel (rounded to the grid)
// in steps of s pixels, each in the direction that lands nearest the
// chain's point at the same length.
func crvTurtlePath(c []crvPt, p *crvParams, g float64) ([]crvQ, []int) {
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
	pts := []crvQ{crvQOf(crvPt{math.Round(c[0].x/g) * g, math.Round(c[0].y/g) * g})}
	var dirs []int
	for k := 1; k <= n; k++ {
		// The step as the decoder takes it, the nearest to its target.
		tg := at(float64(k) * s)
		q := pts[k-1]
		best, bd := 0, math.Inf(1)
		for d := range crvUnitQ {
			t := crvStep(q, s, d).f()
			if v := (t.x-tg.x)*(t.x-tg.x) + (t.y-tg.y)*(t.y-tg.y); v < bd {
				best, bd = d, v
			}
		}
		dirs, pts = append(dirs, best), append(pts, crvStep(q, s, best))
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
	cz, cs      [12]bitModel
	cm          [12]uintModel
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
	for k := 0; k < 12; k++ {
		m.cz[k], m.cs[k] = bitModel{prob: 1 << 15}, bitModel{prob: 1 << 15}
		resetBitModels(m.cm[k][:])
	}
	return m
}

// crvRef samples the planes pl around pixel (x, y): YCbCr, 3 x 3 mean, in
// integers.
func crvRef(pl *crvPlanes, W, H, x, y int) [3]int {
	var v [3]int
	for dy := -1; dy <= 1; dy++ {
		for dx := -1; dx <= 1; dx++ {
			i := min(H-1, max(0, y+dy))*W + min(W-1, max(0, x+dx))
			v[0] += int(pl.y[i])
			if pl.cb == nil {
				v[1], v[2] = v[1]+128, v[2]+128
			} else {
				v[1], v[2] = v[1]+int(pl.cb[i]), v[2]+int(pl.cr[i])
			}
		}
	}
	return [3]int{(v[0] + 4) / 9, (v[1] + 4) / 9, (v[2] + 4) / 9}
}

// codeCurves codes the curves of level (encoder: cs given; decoder: read);
// their colours as differences from predictions by the planes pl as the
// tree left them (nil: none). Encoder and decoder have those planes without
// drawing the image.
func codeCurves(sc *symCoder, level int, luma bool, cs []crvCurve, pl *crvPlanes, W, H int) (int, bool, []crvCurve) {
	level = int(sc.direct(uint32(level-1), 2)) + 1
	// Luma alone: the side colours without chroma, drawn in luma.
	luma = sc.direct(b2u(luma), 1) != 0
	p := crvLevel(level)
	m := newCrvModels()
	n := int(crvUint(sc, &m.count, uint32(len(cs))))
	if sc.d != nil {
		if n > W*H {
			return level, luma, nil
		}
		cs = make([]crvCurve, n)
	}
	xbits := 0
	for 1<<xbits < (W+p.grid-1)/p.grid {
		xbits++
	}
	mid := [3]int{128 / p.qy, 128 / p.qc, 128 / p.qc}
	prevStart := crvQ{0, 0}
	for i := range cs {
		c := &cs[i]
		statsCat = statCurveGeo
		np := int(crvUint(sc, &m.npts, uint32(max(0, len(c.p)-2)))) + 2
		if sc.d != nil {
			if np > W*H {
				return level, luma, nil
			}
			c.p, c.l, c.r = make([]crvQ, np), make([][3]int, np), make([][3]int, np)
		}
		// The start: rows down from the last start, then across (from it on
		// the same row).
		// On the grid of g pixels, 16·g in 1/16.
		g := int32(p.grid * 16)
		dy := int32(sc.uint(&m.sy, uint32((c.p[0].y-prevStart.y)/g)))
		y := prevStart.y + dy*g
		var x int32
		if dy == 0 {
			x = prevStart.x + g*int32(sc.uint(&m.sx, uint32((c.p[0].x-prevStart.x)/g)))
		} else {
			x = g * int32(sc.direct(uint32(c.p[0].x/g), xbits))
		}
		c.p[0] = crvQ{x, y}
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
				c.p[j] = crvStep(c.p[j-1], p.step, c.dirs[j-1])
			}
		} else {
			for j := 1; j < np; j++ {
				dx := int32(sc.signed(&m.gz[0], &m.gs[0], &m.gm[0], int((c.p[j].x-c.p[j-1].x)/g)))
				dy := int32(sc.signed(&m.gz[1], &m.gs[1], &m.gm[1], int((c.p[j].y-c.p[j-1].y)/g)))
				c.p[j] = crvQ{c.p[j-1].x + dx*g, c.p[j-1].y + dy*g}
			}
		}
		// Colours, at the key points (chroma at every crvChromaEvery-th and
		// the last, interpolated between), each side's YCbCr predicted: at the
		// first key by the decoded image beside the point (none without
		// it), then chroma by the last key's, luma by the median of the
		// last key's, the decoded image's and that plus the last key's
		// difference from it.
		statsCat = statCurveCol
		key := crvKeys(c.p, p.cstep)
		var lastL, lastR, resL, resR [3]int
		first := true
		keyC := make([]bool, np)
		for j, nk := 0, 0; j < np; j++ {
			if !key[j] {
				continue
			}
			keyC[j] = !luma && (nk%crvChromaEvery == 0 || j == np-1)
			nk++
			refL, refR := mid, mid
			if pl != nil {
				q := c.p[j]
				at := func(d float64) [3]int {
					ox, oy := crvOffset(c.p, j, int64(d*16))
					return crvRef(pl, W, H, crvPix(int64(q.x)+ox), crvPix(int64(q.y)+oy))
				}
				l, r := at(p.side), at(-p.side)
				if first {
					lc, rc := at(p.sideC), at(-p.sideC)
					l[1], l[2], r[1], r[2] = lc[1], lc[2], rc[1], rc[2]
				}
				refL, refR = p.quantI(l), p.quantI(r)
			}
			ctx := 0
			predL, predR := refL, refR
			if !first {
				ctx = 6
				predL, predR = lastL, lastR
				predL[0] = median3(lastL[0], refL[0], refL[0]+resL[0])
				predR[0] = median3(lastR[0], refR[0], refR[0]+resR[0])
			}
			for k := 0; k < 3; k++ {
				if k > 0 && !keyC[j] {
					break
				}
				c.l[j][k] = predL[k] + sc.signed(&m.cz[ctx+k], &m.cs[ctx+k], &m.cm[ctx+k], c.l[j][k]-predL[k])
				c.r[j][k] = predR[k] + sc.signed(&m.cz[ctx+3+k], &m.cs[ctx+3+k], &m.cm[ctx+3+k], c.r[j][k]-predR[k])
				lastL[k], lastR[k] = c.l[j][k], c.r[j][k]
			}
			resL[0], resR[0] = c.l[j][0]-refL[0], c.r[j][0]-refR[0]
			first = false
		}
		if sc.d != nil {
			crvFill(c, key, 0, 1)
			crvFill(c, keyC, 1, 3)
		}
	}
	return level, luma, cs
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
		crvWalk(&p, &cs[i], func(q crvQ, _, _ int64, _, _ [3]int) {
			x, y := crvPix(int64(q.x)), crvPix(int64(q.y))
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

// crvPrepared is the source-only part of the curve search. It can run
// alongside the tree planner; colour prediction and ranking still wait
// for the exact base reconstruction.
type crvPrepared struct {
	p          crvParams
	yp, cb, cr []byte
	f, w, h    int
	curves     []crvCurve
}

func prepareCurves(level int, outer bool, minPx, maxTurn float64, yp, cb, cr []byte, W, H int) *crvPrepared {
	p := crvLevel(level)
	p.outer = outer
	f := crvScale(W, H)
	p.minPx, p.maxTurn = minPx/float64(f), maxTurn
	if f > 1 {
		yp = crvShrink(yp, W, W, H, f, 1)
		if cb != nil {
			cb, cr = crvShrink(cb, W, W, H, f, 1), crvShrink(cr, W, W, H, f, 1)
		}
	}
	return &crvPrepared{p: p, yp: yp, cb: cb, cr: cr, f: f, w: (W + f - 1) / f, h: (H + f - 1) / f}
}

// encodeCurves is the section of the curves of level of the planes.
func encodeCurves(level int, outer, luma bool, budget int, lost, minPx, maxTurn float64, yp, cb, cr, pix []byte, stride, W, H int, pl *crvPlanes, prepared *crvPrepared) []byte {
	ready := prepared != nil
	if prepared == nil {
		prepared = prepareCurves(level, outer, minPx, maxTurn, yp, cb, cr, W, H)
	}
	p := prepared.p
	f, sw, sh := prepared.f, prepared.w, prepared.h
	yp, cb, cr = prepared.yp, prepared.cb, prepared.cr
	pl = pl.shrink(W, H, f)
	if lost > 0 && f > 1 {
		pix, stride = crvShrink(pix, stride, W, H, f, 4), sw*4
	}
	if lost > 0 {
		// The decoded luma, to keep the edges it lost.
		p.lost, p.dec = lost, make([]byte, sw*sh)
		for i := range p.dec {
			o := (i/sw)*stride + (i%sw)*4
			p.dec[i], _, _ = color.RGBToYCbCr(pix[o], pix[o+1], pix[o+2])
		}
	}
	cs := prepared.curves
	if !ready {
		cs = findCurves(&p, yp, cb, cr, sw, sh)
	}
	code := func(cs []crvCurve) []byte {
		e := newCtxEncoder(nil)
		sc := &symCoder{e: e}
		sc.direct(uint32(f-1), 4)
		codeCurves(sc, level, luma, cs, pl, sw, sh)
		return e.finishShort()
	}
	if budget > 0 && len(cs) > 0 {
		// The most valuable curves that fit the budget: by the luma step
		// the tree lost along them.
		dec := pl.y[:sw*sh]
		Y := make([]float64, sw*sh)
		for i, v := range yp[:sw*sh] {
			Y[i] = float64(v)
		}
		val := make([]float64, len(cs))
		order := make([]int, len(cs))
		for i := range cs {
			val[i], order[i] = crvValue(&cs[i], Y, dec, sw, sh), i
		}
		sort.SliceStable(order, func(a, b int) bool { return val[order[a]] > val[order[b]] })
		pick := func(n int) []crvCurve {
			idx := append([]int(nil), order[:n]...)
			sort.Ints(idx) // back in start order
			out := make([]crvCurve, n)
			for k, i := range idx {
				out[k] = cs[i]
			}
			return out
		}
		lo, hi := 0, len(cs) // the most curves within the budget
		for lo < hi {
			mid := (lo + hi + 1) / 2
			if len(code(pick(mid))) <= budget {
				lo = mid
			} else {
				hi = mid - 1
			}
		}
		cs = pick(lo)
	}
	return code(cs)
}

// crvValue is what curve c is worth: the sum along it (per pixel) of the
// luma step across it (±3 px) the decoded luma dec lost against Y.
func crvValue(c *crvCurve, Y []float64, dec []byte, W, H int) float64 {
	at := func(f func(i int) float64, x, y float64) float64 {
		x, y = max(0, min(float64(W-1), x)), max(0, min(float64(H-1), y))
		x0, y0 := int(x), int(y)
		x1, y1 := min(W-1, x0+1), min(H-1, y0+1)
		fx, fy := x-float64(x0), y-float64(y0)
		a := f(y0*W+x0)*(1-fx) + f(y0*W+x1)*fx
		b := f(y1*W+x0)*(1-fx) + f(y1*W+x1)*fx
		return a*(1-fy) + b*fy
	}
	src := func(i int) float64 { return Y[i] }
	dc := func(i int) float64 { return float64(dec[i]) }
	v := 0.0
	for j := range c.p {
		ox, oy := crvOffset(c.p, j, 48)
		nx, ny := float64(ox)/16, float64(oy)/16
		x, y := float64(c.p[j].x)/16, float64(c.p[j].y)/16
		s := at(src, x+nx, y+ny) - at(src, x-nx, y-ny)
		d := at(dc, x+nx, y+ny) - at(dc, x-nx, y-ny)
		seg := 0.0
		if j > 0 {
			seg += float64(crvLen(c.p[j-1], c.p[j])) / 32
		}
		if j+1 < len(c.p) {
			seg += float64(crvLen(c.p[j], c.p[j+1])) / 32
		}
		v += max(0, math.Abs(s)-d*math.Copysign(1, s)) * seg
	}
	return v
}

// crvArea is about the area (pixels) the curves work at: a larger image is
// shrunk by the whole factor crvScale (at most 16) to no less, so a photo
// has the curves of its smaller copy, not of its every hair.
const crvArea = 1 << 20

func crvScale(W, H int) int {
	return int(max(1, min(16, isqrt(int64(W)*int64(H)/crvArea))))
}

// crvShrink is the w x h image of n bytes per pixel (stride bytes a row)
// shrunk f times, each pixel the rounded mean of its (up to) f x f; n is 1
// or 4 (RGBA: the alpha left as it is).
func crvShrink(pix []byte, stride, w, h, f, n int) []byte {
	sw, sh := (w+f-1)/f, (h+f-1)/f
	out := make([]byte, sw*sh*n)
	for sy := 0; sy < sh; sy++ {
		for sx := 0; sx < sw; sx++ {
			var sum [4]int
			cnt := 0
			for y := sy * f; y < min(h, sy*f+f); y++ {
				for x := sx * f; x < min(w, sx*f+f); x++ {
					o := y*stride + x*n
					for k := 0; k < n; k++ {
						sum[k] += int(pix[o+k])
					}
					cnt++
				}
			}
			o := (sy*sw + sx) * n
			for k := 0; k < n; k++ {
				out[o+k] = byte((sum[k] + cnt/2) / cnt)
			}
		}
	}
	return out
}

// drawCurves decodes the curves section data and corrects the w x h RGBA
// image pix beside them.
//
// The side colours are predicted from ref, the planes as unpacked.
// With paths set, drawCurves also adds each curve's path in the full
// image's pixels (-blockmap).
func drawCurves(data []byte, pix []byte, stride, W, H int, ref *crvPlanes, iters, band int, parallel bool, paths *[][][2]float64) error {
	d := newCtxDecoder(data)
	sc := &symCoder{d: d}
	f := int(sc.direct(0, 4)) + 1
	sw, sh := (W+f-1)/f, (H+f-1)/f
	small, sstride := pix, stride
	if f > 1 {
		small, sstride = crvShrink(pix, stride, W, H, f, 4), sw*4
	}
	level, luma, cs := codeCurves(sc, 1, false, nil, ref.shrink(W, H, f), sw, sh)
	if err := d.err(); err != nil {
		return err
	}
	p := crvLevel(level)
	p.luma = luma
	p.iters, p.band = iters, band
	crvCorrect(&p, cs, small, sstride, sw, sh, pix, stride, W, H, f, parallel)
	if paths != nil {
		for i := range cs {
			var path [][2]float64
			crvWalk(&p, &cs[i], func(q crvQ, _, _ int64, _, _ [3]int) {
				path = append(path, [2]float64{float64(q.x) / 16 * float64(f), float64(q.y) / 16 * float64(f)})
			})
			*paths = append(*paths, path)
		}
	}
	return nil
}

// crvPlanes are the planes the curves' colours are predicted from (Cb and
// Cr nil: grey).
type crvPlanes struct{ y, cb, cr []byte }

// shrink is pl of a W x H image shrunk f times (pl itself when f is 1).
func (pl *crvPlanes) shrink(W, H, f int) *crvPlanes {
	if f == 1 {
		return pl
	}
	out := &crvPlanes{y: crvShrink(pl.y, W, W, H, f, 1)}
	if pl.cb != nil {
		out.cb, out.cr = crvShrink(pl.cb, W, W, H, f, 1), crvShrink(pl.cr, W, W, H, f, 1)
	}
	return out
}

// crvCorrect corrects pix beside the curves cs, in integers: the side
// colours less the decoded ones (in 1/256 level) fixed a pixel off the
// curve, spread within crvBand pixels by screened diffusion (Gauss-Seidel,
// each pixel the sum of its n neighbours times crvSpread[n]/65536; the
// pixels of one parity depend only on the other's, so they update in
// parallel with the same result).
//
// The curves are of the image shrunk f times (pix, W x H; the full one
// itself when f is 1); the correction is added to the full image dst, DW x
// DH, enlarged bilinearly.
func crvCorrect(prm *crvParams, cs []crvCurve, pix []byte, stride, W, H int, dst []byte, dstride, DW, DH, f int, parallel bool) {
	c := make([]int32, 4*W*H)   // Y/Cb/Cr corrections plus a zero padding lane for SIMD
	state := make([]uint8, W*H) // 1 fixed, 2 in the band
	var fixed []int32
	set := func(x, y int, v [3]int) {
		if x >= 0 && y >= 0 && x < W && y < H {
			i := y*W + x
			o := y*stride + x*4
			yy, cb, cr := color.RGBToYCbCr(pix[o], pix[o+1], pix[o+2])
			c[4*i] = (int32(v[0]) - int32(yy)) * 256
			if !prm.luma {
				c[4*i+1] = (int32(v[1]) - int32(cb)) * 256
				c[4*i+2] = (int32(v[2]) - int32(cr)) * 256
			}
			if state[i] != 1 {
				state[i] = 1
				fixed = append(fixed, int32(i))
			}
		}
	}
	for i := range cs {
		crvWalk(prm, &cs[i], func(p crvQ, nx, ny int64, l, r [3]int) {
			set(crvPix(int64(p.x)+nx), crvPix(int64(p.y)+ny), l)
			set(crvPix(int64(p.x)-nx), crvPix(int64(p.y)-ny), r)
		})
	}
	// The band by parity, the pixels with four neighbours apart.
	var edge [2][]int32
	front := fixed
	band, iters := crvBand, crvIters
	if prm.band > 0 {
		band = prm.band
	}
	if prm.iters > 0 {
		iters = prm.iters
	}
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
					if xx == 0 || yy == 0 || xx == W-1 || yy == H-1 {
						edge[(xx+yy)&1] = append(edge[(xx+yy)&1], int32(j))
					}
				}
			}
		}
		front = next
	}
	// The inner cells of each parity as runs along rows (every other
	// pixel), in chunks of about crvChunk cells; the order within a parity
	// does not change the result.
	var runs [2][]crvRun
	var chunks [2][]int // the first run of each chunk, then len(runs)
	for par := range 2 {
		cells := 0
		for y := 1; y < H-1; y++ {
			for x := 1 + (y+1+par)&1; x < W-1; x += 2 {
				if state[y*W+x] != 2 {
					continue
				}
				if l := len(runs[par]) - 1; l >= 0 && runs[par][l].y == int32(y) && int(runs[par][l].x)+2*int(runs[par][l].n) == x {
					runs[par][l].n++
				} else {
					if cells >= len(chunks[par])*crvChunk {
						chunks[par] = append(chunks[par], len(runs[par]))
					}
					runs[par] = append(runs[par], crvRun{int32(y), int32(x), 1})
				}
				cells++
			}
		}
		chunks[par] = append(chunks[par], len(runs[par]))
	}
	// Chroma stays 0 in luma-only curves.
	nc := 3
	if prm.luma {
		nc = 1
	}
	team := newCrvTeam(parallel, min(len(chunks[0]), len(chunks[1]))-1, func(par, t, k int) {
		rs, ch := runs[par], chunks[par]
		for i := t; i < len(ch)-1; i += k {
			crvDiffuse(c, rs[ch[i]:ch[i+1]], W, nc)
		}
	})
	defer team.stop()
	w4 := 4 * W
	for it := 0; it < iters; it++ {
		for par := 0; par < 2; par++ {
			team.run()
			for _, i := range edge[par] {
				x, y := int(i)%W, int(i)/W
				o := 4 * int(i)
				for k := o; k < o+nc; k++ {
					var s int64
					n := 0
					if x > 0 {
						s, n = s+int64(c[k-4]), n+1
					}
					if x < W-1 {
						s, n = s+int64(c[k+4]), n+1
					}
					if y > 0 {
						s, n = s+int64(c[k-w4]), n+1
					}
					if y < H-1 {
						s, n = s+int64(c[k+w4]), n+1
					}
					c[k] = int32((s*crvSpread[n] + 1<<15) >> 16)
				}
			}
		}
	}
	if f == 1 {
		parallelRows(parallel, W, H, func(y0, y1 int) {
			for y := y0; y < y1; y++ {
				for x := 0; x < W; x++ {
					if i := y*W + x; state[i] != 0 {
						crvAdd(dst[y*dstride+x*4:], c[4*i]<<2, c[4*i+1]<<2, c[4*i+2]<<2)
					}
				}
			}
		})
		return
	}
	// The pixel centres of dst in the small image, in 1/(2f): (2x + 1 - f);
	// the weights of the two nearest columns (rows) sum to 2f.
	f2 := int32(2 * f)
	at := func(x, n int) (int, int, int32) {
		t := 2*x + 1 - f
		x0 := t / int(f2)
		if t < 0 {
			x0 = -1
		}
		w := int32(t - x0*int(f2))
		return max(0, x0), min(n-1, x0+1), w
	}
	parallelRows(parallel, DW, DH, func(y0, y1 int) {
		for y := y0; y < y1; y++ {
			ya, yb, wy := at(y, H)
			for x := 0; x < DW; x++ {
				xa, xb, wx := at(x, W)
				i00, i10, i01, i11 := ya*W+xa, ya*W+xb, yb*W+xa, yb*W+xb
				if state[i00]|state[i10]|state[i01]|state[i11] == 0 {
					continue
				}
				// Bilinear, in 1/(256·4f²) level, then to 1/1024.
				var v [3]int32
				for k := 0; k < 3; k++ {
					top := int64(c[4*i00+k])*int64(f2-wx) + int64(c[4*i10+k])*int64(wx)
					bot := int64(c[4*i01+k])*int64(f2-wx) + int64(c[4*i11+k])*int64(wx)
					v[k] = int32(rdiv((top*int64(f2-wy)+bot*int64(wy))*4, int64(f2)*int64(f2)))
				}
				crvAdd(dst[y*dstride+x*4:], v[0], v[1], v[2])
			}
		}
	})
}

// crvAdd adds a YCbCr correction (in 1/1024 level) to the RGB pixel p.
func crvAdd(p []byte, dy, dcb, dcr int32) {
	yy, cb, cr := color.RGBToYCbCr(p[0], p[1], p[2])
	v0 := max(0, min(255, int32(yy)+(dy+512)>>10))
	v1 := max(0, min(255, int32(cb)+(dcb+512)>>10))
	v2 := max(0, min(255, int32(cr)+(dcr+512)>>10))
	p[0], p[1], p[2] = color.YCbCrToRGB(uint8(v0), uint8(v1), uint8(v2))
}

// crvBand is how far the correction spreads from the curves and crvIters
// the Gauss-Seidel sweeps spreading it; crvSpread[n] is 65536 / (n·(1 +
// α)), the weight of the sum of n neighbours (the screening α = 0.02).
// Eight sweeps over eight pixels were 60 over 40 (12 + 4/√α) before: within
// 45-62 dB of those, -0.01 to +0.15 dB against the sources (1-4.jpg, q12-q40),
// in 1/25 of the time.
const (
	crvBand  = 8
	crvIters = 8
)

// crvRun is n inner band cells of one parity in row y from column x on,
// every other pixel. The diffusion takes chunks of about crvChunk cells, in
// parallel when there are at least two. Coarser tasks amortize the 120
// sweep barriers and the faster SIMD kernel.
type crvRun struct{ y, x, n int32 }

const crvChunk = 1 << 11

// crvTeam runs the 120 half sweeps of the diffusion on k goroutines that
// stay for all of them: starting goroutines for each half sweep costs more
// than a half sweep of a small image. The helpers wait for the next half
// sweep spinning (yielding now and then).
type crvTeam struct {
	k     int
	fn    func(par, t, k int) // member t of k does its share of parity par
	phase atomic.Int32        // the half sweeps started; -1 stops the helpers
	done  atomic.Int32        // the helpers done with the last one
}

// crvTeamMax is the most members of a team (4 measured faster than 6 and 8).
const crvTeamMax = 4

func newCrvTeam(parallel bool, chunks int, fn func(par, t, k int)) *crvTeam {
	t := &crvTeam{k: 1, fn: fn}
	if parallel {
		t.k = max(1, min(crvTeamMax, runtime.GOMAXPROCS(0), chunks))
	}
	for m := 1; m < t.k; m++ {
		go func() {
			seen := int32(0)
			for i := 0; ; i++ {
				p := t.phase.Load()
				if p == seen {
					if i&(1<<14-1) == 1<<14-1 {
						runtime.Gosched()
					}
					continue
				}
				if p < 0 {
					return
				}
				seen = p
				t.fn(int(p-1)&1, m, t.k)
				t.done.Add(1)
			}
		}()
	}
	return t
}

// run does the next half sweep: parities 0, 1, 0, 1...
func (t *crvTeam) run() {
	t.done.Store(0)
	p := t.phase.Add(1)
	t.fn(int(p-1)&1, 0, t.k)
	for i := 0; int(t.done.Load()) < t.k-1; i++ {
		if i&(1<<14-1) == 1<<14-1 {
			runtime.Gosched()
		}
	}
}

func (t *crvTeam) stop() { t.phase.Store(-1) }

var crvSpread = [5]int64{0, 64250, 32125, 21417, 16063}

func crvCanny(p *crvParams, Y []float64, W, H int) []bool {
	n, rows := crvBands(p.parallel, W, H)
	b := crvBlur(Y, W, H, p.sigma, n, rows)
	mag := crvGetF64(W * H)
	defer crvPutF64(mag)
	dir := make([]uint8, W*H)
	// The gradient's direction, in four sectors of 45° about 0°, 45°, 90°
	// and 135° (modulo 180°), by the tangents of 22.5° and 67.5°.
	const t1, t2 = math.Sqrt2 - 1, math.Sqrt2 + 1
	runParallel(n, n > 1, func(k int) {
		for y := rows(k, 0, H); y < rows(k+1, 0, H); y++ {
			um, r, dm := max(0, y-1)*W, y*W, min(H-1, y+1)*W
			for x := 0; x < W; x++ {
				l, rr := max(0, x-1), min(W-1, x+1)
				gx := b[um+rr] + 2*b[r+rr] + b[dm+rr] - b[um+l] - 2*b[r+l] - b[dm+l]
				gy := b[dm+l] + 2*b[dm+x] + b[dm+rr] - b[um+l] - 2*b[um+x] - b[um+rr]
				mag[r+x] = gx*gx + gy*gy // squared: the order is the same, no root
				ax, ay := gx, gy
				if ay < 0 {
					ax, ay = -ax, -ay
				}
				switch {
				case ay <= t1*math.Abs(ax):
					dir[r+x] = 0
				case ay >= t2*math.Abs(ax):
					dir[r+x] = 2
				case ax > 0:
					dir[r+x] = 1
				default:
					dir[r+x] = 3
				}
			}
		}
	})
	crvPutF64(b)
	nms := crvGetF64(W * H)
	clear(nms)
	defer crvPutF64(nms)
	bandVals := make([][]float64, n)
	bandIdx := make([][]int32, n) // where the candidates are: hysteresis visits only them
	runParallel(n, n > 1, func(k int) {
		var vals []float64
		var idx []int32
		for y := rows(k, 1, H-1); y < rows(k+1, 1, H-1); y++ {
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
				if m >= a && m >= c && m > 16 {
					nms[y*W+x] = m
					vals = append(vals, m)
					idx = append(idx, int32(y*W+x))
				}
			}
		}
		bandVals[k], bandIdx[k] = vals, idx
	})
	var vals []float64
	for _, v := range bandVals {
		vals = append(vals, v...)
	}
	hi := 1e9
	if len(vals) > 0 {
		hi = crvSelect(vals, min(len(vals)-1, int(p.hi*float64(len(vals)))))
	}
	lo := hi * p.lo * p.lo // squared magnitudes
	e := make([]bool, W*H)
	stack := make([]int, 0, len(vals))
	for _, idx := range bandIdx {
		for _, i32 := range idx {
			if i := int(i32); nms[i] >= hi {
				e[i] = true
				stack = append(stack, i)
			}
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

func crvBlur(Y []float64, W, H int, s float64, n int, rows func(k, y0, y1 int) int) []float64 {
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
	t := crvGetF64(W * H)
	defer crvPutF64(t)
	o := crvGetF64(W * H)
	clear(o)
	runParallel(n, n > 1, func(b int) {
		for y := rows(b, 0, H); y < rows(b+1, 0, H); y++ {
			row := Y[y*W : y*W+W]
			for x := 0; x < W; x++ {
				v := 0.0
				if x >= r && x+r < W {
					s := row[x-r : x+r+1]
					// The kernel is symmetric: pairs share a weight.
					v = k[r] * s[r]
					for i := 0; i < r; i++ {
						v += k[i] * (s[i] + s[2*r-i])
					}
				} else {
					for i, w := range k {
						v += w * row[min(W-1, max(0, x+i-r))]
					}
				}
				t[y*W+x] = v
			}
		}
	})
	// Row by row, each pixel's sum in the same order.
	runParallel(n, n > 1, func(b int) {
		for y := rows(b, 0, H); y < rows(b+1, 0, H); y++ {
			out := o[y*W : y*W+W]
			mid := t[y*W:][:W]
			for x, v := range mid {
				out[x] = k[r] * v
			}
			for i := 0; i < r; i++ {
				a := t[min(H-1, max(0, y+i-r))*W:][:W]
				b := t[min(H-1, max(0, y+r-i))*W:][:W]
				w := k[i]
				for x := range out {
					out[x] += w * (a[x] + b[x])
				}
			}
		}
	})
	return o
}

// crvBands splits the edge search's rows into n bands (one without
// parallel or on a small image): band k of the rows [y0, y1) starts at
// rows(k, y0, y1). Every row is computed as it would be alone, so the bands
// do not change the result.
func crvBands(parallel bool, W, H int) (int, func(k, y0, y1 int) int) {
	n := 1
	if parallel && W*H >= 1<<15 {
		n = min(crvSearchBands, max(1, H/16))
	}
	return n, func(k, y0, y1 int) int { return y0 + (y1-y0)*k/n }
}

// crvSearchBands is the most row bands of the edge search.
const crvSearchBands = 8

// crvSelect is the k-th smallest of v (reordering v): what v[k] would be
// after sorting it.
func crvSelect(v []float64, k int) float64 {
	lo, hi := 0, len(v)-1
	for lo < hi {
		p := v[(lo+hi)/2]
		i, j := lo, hi
		for i <= j {
			for v[i] < p {
				i++
			}
			for v[j] > p {
				j--
			}
			if i <= j {
				v[i], v[j] = v[j], v[i]
				i++
				j--
			}
		}
		switch {
		case k <= j:
			hi = j
		case k >= i:
			lo = i
		default:
			return v[k]
		}
	}
	return v[k]
}

func crvLink(e []bool, W, H int) [][]crvPt {
	seen := make([]bool, W*H)
	// nb fills buf with the edge neighbours of pixel i, 4-neighbours first,
	// and returns how many (no allocation: it runs for every edge pixel).
	nb := func(i int, buf *[8]int) int {
		x, y := i%W, i/W
		n := 0
		for _, d := range [8][2]int{{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {-1, 1}, {1, -1}, {-1, -1}} {
			xx, yy := x+d[0], y+d[1]
			if xx >= 0 && yy >= 0 && xx < W && yy < H && e[yy*W+xx] {
				buf[n] = yy*W + xx
				n++
			}
		}
		return n
	}
	var buf [8]int
	trace := func(s int) []crvPt {
		var c []crvPt
		i := s
		for {
			seen[i] = true
			c = append(c, crvPt{float64(i % W), float64(i / W)})
			next := -1
			for _, j := range buf[:nb(i, &buf)] {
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
				for _, j := range buf[:nb(i, &buf)] {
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

// crvOffset is the offset (in 1/16 pixel) d along the normal at point i of
// p, d in 1/16 pixel, left of the direction of travel (0 when the
// neighbours coincide).
func crvOffset(p []crvQ, i int, d int64) (int64, int64) {
	a, b := p[max(0, i-1)], p[min(len(p)-1, i+1)]
	dx, dy := int64(b.x-a.x), int64(b.y-a.y)
	l := isqrt(dx*dx + dy*dy)
	if l == 0 {
		return 0, 0
	}
	return rdiv(-dy*d, l), rdiv(dx*d, l)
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

// crvCatmull is the point t/65536 of the way along the Catmull-Rom segment
// from p[i] to p[i+1], in 1/16 pixel (Horner, rounded at each step).
func crvCatmull(p []crvQ, i int, t int64) crvQ {
	p0, p1, p2, p3 := p[max(0, i-1)], p[i], p[min(len(p)-1, i+1)], p[min(len(p)-1, i+2)]
	f := func(a, b, c, d int32) int32 {
		A, B, C, D := int64(a), int64(b), int64(c), int64(d)
		v := 3*B - A - 3*C + D
		v = (v*t+1<<15)>>16 + 2*A - 5*B + 4*C - D
		v = (v*t+1<<15)>>16 + C - A
		v = (v*t+1<<15)>>16 + 2*B
		return int32((v + 1) >> 1)
	}
	return crvQ{f(p0.x, p1.x, p2.x, p3.x), f(p0.y, p1.y, p2.y, p3.y)}
}

// crvWalk calls fn at the points of curve c, about every 1/4 pixel, with
// the offset (in 1/16 pixel) of one pixel along the normal there and the
// side colours interpolated, all in integers.
func crvWalk(prm *crvParams, c *crvCurve, fn func(p crvQ, nx, ny int64, l, r [3]int)) {
	if len(c.p) == 1 {
		return
	}
	for i := 0; i+1 < len(c.p); i++ {
		n := max(1, crvLen(c.p[i], c.p[i+1])/4)
		la, lb := prm.dequant(c.l[i]), prm.dequant(c.l[i+1])
		ra, rb := prm.dequant(c.r[i]), prm.dequant(c.r[i+1])
		at := func(s int64) crvQ { return crvCatmull(c.p, i, (s<<16+n/2)/n) }
		prev, cur := at(0), at(0)
		for s := int64(0); s <= n; s++ {
			next := cur
			if s < n {
				next = at(s + 1)
			}
			// The tangent from the neighbouring samples.
			tx, ty := int64(next.x-prev.x), int64(next.y-prev.y)
			if tl := isqrt(tx*tx + ty*ty); tl > 0 {
				var lc, rc [3]int
				for k := 0; k < 3; k++ {
					lc[k] = la[k] + int(rdiv(int64(lb[k]-la[k])*s, n))
					rc[k] = ra[k] + int(rdiv(int64(rb[k]-ra[k])*s, n))
				}
				fn(cur, rdiv(-ty*16, tl), rdiv(tx*16, tl), lc, rc)
			}
			prev, cur = cur, next
		}
	}
}
