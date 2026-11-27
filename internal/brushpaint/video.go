package brushpaint

import (
	"math"
	"runtime"
	"sort"
	"sync"
	"sync/atomic"
)

// Video paints a stream with brushes: the canvas (the decoder's picture) is
// kept from frame to frame. A frame: the canvas moves with the picture (a
// smooth field of motion on nodes every MotionStep pixels, the vectors
// between them blended, no blocks), then brushes paint what still differs,
// the largest error first, up to MaxB bytes and Work units of work. The
// first frame starts from a wash (colours on nodes every WashStep pixels,
// blended) instead of one flat colour.
//
// Work is counted, not timed (mask samples looked at and places scanned), so
// the counter and BabeCam paint the same under the same limit.
type Video struct {
	MaxB      int     // bytes a frame (stamps, motion; the wash on the first)
	LambdaMin float64 // the error a byte must take away at the least
	Work      int64   // work a frame, 0: none
	Motion    bool
	Wash      bool
	Probes    int     // 0: all 28 a place, 1: 12 (the turn found, no ±1)
	Sub       bool    // sizes of r >= 4 choose among their probes on every other pixel (the winner then exact)
	SmallTurn bool    // sizes of r < 4 try the found turn only (no ±1)
	Sparse    bool    // big brushes' places looked at every quarter cell; motion found on every other pixel
	Hex       bool    // hexagons in place of round dabs
	Prio      int     // the order places get the work: 0 the most error, 1 error per sample of the window, 2 error per side
	Gate      float64 // a place is tried only if one colour over its window or a half of it takes away Gate x a stamp's price; 0: no gate
	Coded     bool    // the stamps' bytes as an adaptive range coder tells them (stampcode.go), not 6 B each
	// MotionCoded: the motion field told by an adaptive range coder (a node
	// "as it was the frame before", its context the left and upper nodes;
	// else its difference from the left node's, or the upper's)
	MotionCoded bool
	// PlaceCells: a coded stamp's place as its size's search cell and its
	// place in it (else x, y)
	PlaceCells bool
	// RDChoice: with Coded, a place's stamp chosen by its gain less its
	// price (lambda x its coded bytes), and laid only when its gain is
	// over its own price (else every stamp priced 6 B)
	RDChoice bool
	// HexWash (0: the nodes' wash): the first frame begins from hexagons
	// this many pixels apart, each its cell's mean colour; HexSmooth: the
	// colours blended between the cells' centres (else flat)
	HexWash   float64
	HexSmooth bool
	// DownWash (0: none): the first frame begins from the frame made this
	// many times smaller each way, sent, and stretched back (bilinear)
	DownWash int
	// Debug: count what the stamps' areas become (VStats.Dbg*); nothing sent changes
	Debug   bool
	owner   []int32 // the stamp that last covered a pixel (+1)
	sframe  []int   // each stamp's frame
	sarea   []int   // each stamp's covered area
	frameNo int
	// MotionMinB: the motion is sent only when the frame may spend at least
	// this many bytes (a tight traffic: the canvas waits, the stamps catch up)
	MotionMinB int
	// Refine: where the picture stands still the price of a byte falls
	// (halving every RefineEvery frames still, at most RefineMax times):
	// the detail builds up there, then nothing is left to send
	Refine      bool
	RefineEvery int
	RefineMax   float64
	still       []int     // frames each 32 x 32 block has stood still
	rw          []float64 // the weight a pixel (the price there / its own)
	irw         []float64 // its integral
	mv          motionCode
	sm          stampModel

	w, h       int
	cv         canvas
	prevY      []float64
	started    bool
	cells      [][]vcell
	buf        vbuf
	lastLambda float64
	old        [3][]float64
}

type vcell struct {
	bx, by    int
	bv, fix   float64
	best      stamp
	bg        float64
	cost      float64 // its best stamp's bytes as priced
	evaluated bool
}

// Stamp as sent: kind (round, oval, line, edge), size (0 the largest of 9),
// turn of 64, hardness, half opacity, the place, the colour (Y in steps of
// 4, Cb and Cr of 8, as levels).
type Stamp struct {
	Kind, Size, Turn, Hard, Half, X, Y int
	Col                                [3]int
	Pre                                [3]int // the canvas under its centre before it (levels)
}

// VStats of a frame.
type VStats struct {
	Laid          []Stamp // the frame's stamps as sent, in the order laid
	Bytes, Stamps int
	ByKind        [kinds]int
	MotionBytes   int
	Moved         int // nodes moved
	WashBytes     int
	WashPSNR      float64 // the wash alone (Y)
	StampBytes    int     // the stamps' bytes as counted (6 B each, or coded)
	// Debug: the stamps' covered area laid; still theirs at the frame's end;
	// for the stamps laid 10 frames ago, their area then and still theirs;
	// the stamps by gain over their price (<1.5, 1.5-3, 3-10, more); laid
	// on a moving block
	DbgArea, DbgKeep0, DbgAged, DbgKeep10 int
	DbgRatio                              [4]int
	DbgMoving                             int
	Work                                  int64
	LevelWork                             [9]int64 // mask samples looked at by brush size
	Lambda                                float64  // the price of a byte where the frame stopped
	PSNR                                  float64  // Y
}

// BrushStep: the brushes' motion nodes apart (pixels); BilinearMove: the
// canvas moved by sampling the old one between its pixels (else the
// nearest).
var (
	BrushStep    = 32
	BilinearMove = false
)

const (
	MotionStep = 32
	WashStep   = 64
	motionMax  = 8
)

// Reset forgets the canvas (the next frame starts afresh).
func (v *Video) Reset() {
	v.started, v.lastLambda, v.sm, v.mv = false, 0, stampModel{}, motionCode{}
}

// Frame codes a frame (Y, Cb, Cr planes, w x h) and returns the canvas as
// the decoder has it.
func (v *Video) Frame(src [3][]byte, w, h int) ([3][]byte, VStats) {
	tableOnce.Do(makeTables)
	if w != v.w || h != v.h {
		v.w, v.h, v.started, v.lastLambda, v.sm = w, h, false, 0, stampModel{}
		v.cv = canvas{w: w, h: h}
		for k := 0; k < 3; k++ {
			v.cv.t[k] = make([]float64, w*h)
			v.cv.c[k] = make([]float64, w*h)
		}
		v.prevY = make([]float64, w*h)
	}
	cv := &v.cv
	for k := 0; k < 3; k++ {
		for i := range cv.t[k] {
			cv.t[k][i] = float64(src[k][i])
		}
	}
	var st VStats
	switch {
	case !v.started && v.Wash && v.DownWash > 0:
		st.WashBytes = v.downWash(v.DownWash)
		st.WashPSNR = cv.psnrY()
	case !v.started && v.Wash && v.HexWash > 0:
		st.WashBytes = v.hexWash(v.HexWash, v.HexSmooth)
		st.WashPSNR = cv.psnrY()
	case !v.started && v.Wash:
		st.WashBytes = v.wash()
		st.WashPSNR = cv.psnrY()
	case !v.started:
		for k := 0; k < 3; k++ {
			var m float64
			for _, x := range cv.t[k] {
				m += x
			}
			m = math.Round(m / float64(w*h))
			for i := range cv.c[k] {
				cv.c[k][i] = m
			}
		}
		st.WashBytes = 3
	case v.Motion && v.MaxB >= v.MotionMinB:
		st.MotionBytes, st.Moved = v.move()
	}
	if v.Refine && v.started {
		v.stillUpdate()
	}
	v.started = true
	copy(v.prevY, cv.t[0])
	st.Bytes = st.WashBytes + st.MotionBytes
	v.paint(&st)
	if v.Debug {
		v.dbgEnd(&st)
	} else {
		v.frameNo++
	}
	st.StampBytes = st.Stamps * StampBytes
	if v.Coded {
		var bits float64
		for _, s := range st.Laid {
			bits += v.sm.bits(s)
		}
		st.StampBytes = int(math.Ceil(bits / 8))
	}
	st.Bytes = st.WashBytes + st.MotionBytes + st.StampBytes
	var out [3][]byte
	for k := 0; k < 3; k++ {
		out[k] = make([]byte, w*h)
		for i, x := range cv.c[k] {
			out[k][i] = byte(math.Min(255, math.Max(0, math.Round(x))))
		}
	}
	var se float64
	for i := range cv.t[0] {
		d := cv.t[0][i] - float64(out[0][i])
		se += d * d
	}
	st.PSNR = 10 * math.Log10(255*255/math.Max(se/float64(w*h), 1e-9))
	return out, st
}

// wash: the canvas blended from node colours (tent-weighted means of the
// frame around each node, quantised as stamps' colours); 3 bytes a node.
func (v *Video) wash() int {
	cv, w, h := &v.cv, v.w, v.h
	nx, ny := (w+WashStep-1)/WashStep+1, (h+WashStep-1)/WashStep+1
	var node [3][]float64
	for k := 0; k < 3; k++ {
		node[k] = make([]float64, nx*ny)
		sw := make([]float64, nx*ny)
		for y := 0; y < h; y++ {
			fy := float64(y) / WashStep
			j := int(fy)
			ty := fy - float64(j)
			for x := 0; x < w; x++ {
				fx := float64(x) / WashStep
				i := int(fx)
				tx := fx - float64(i)
				t := cv.t[k][y*w+x]
				for _, c := range [4]struct {
					n  int
					wt float64
				}{{j*nx + i, (1 - tx) * (1 - ty)}, {j*nx + i + 1, tx * (1 - ty)}, {(j+1)*nx + i, (1 - tx) * ty}, {(j+1)*nx + i + 1, tx * ty}} {
					node[k][c.n] += c.wt * t
					sw[c.n] += c.wt
				}
			}
		}
		q := []float64{4, 8, 8}[k]
		for n := range node[k] {
			if sw[n] > 0 {
				node[k][n] = math.Min(255, math.Max(0, q*math.Round(node[k][n]/sw[n]/q)))
			} else {
				node[k][n] = 128
			}
		}
		for y := 0; y < h; y++ {
			fy := float64(y) / WashStep
			j := int(fy)
			ty := fy - float64(j)
			for x := 0; x < w; x++ {
				fx := float64(x) / WashStep
				i := int(fx)
				tx := fx - float64(i)
				n := node[k]
				cv.c[k][y*w+x] = (1-ty)*((1-tx)*n[j*nx+i]+tx*n[j*nx+i+1]) + ty*((1-tx)*n[(j+1)*nx+i]+tx*n[(j+1)*nx+i+1])
			}
		}
	}
	return 3 * nx * ny
}

// motionField: a vector a node every MotionStep pixels (from prev to cur:
// coarse on a half-size picture, then a pixel's step), kept where it fits
// better than none.
func motionField(cur, prev []float64, w, h int, sparse bool) (vx, vy []int, nx, ny int) {
	nx, ny = (w+BrushStep-1)/BrushStep+1, (h+BrushStep-1)/BrushStep+1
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
	// sad: cur(x) against prev(x - d) over the node's window (every other
	// pixel), in a picture of pw x pph with the node at (cx, cy).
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
	vx, vy = make([]int, nx*ny), make([]int, nx*ny)
	var wg sync.WaitGroup
	for j := 0; j < ny; j++ {
		wg.Add(1)
		go func(j int) {
			defer wg.Done()
			for i := 0; i < nx; i++ {
				cx, cy := min(w-1, i*BrushStep), min(h-1, j*BrushStep)
				r := BrushStep
				cs := 1
				if sparse {
					cs = 2
				}
				best, bdx, bdy := sad(ch, ph, hw, hh, cx/2, cy/2, r/2, 0, 0, cs), 0, 0
				zero := best
				for dy := -motionMax / 2; dy <= motionMax/2; dy++ {
					for dx := -motionMax / 2; dx <= motionMax/2; dx++ {
						if s := sad(ch, ph, hw, hh, cx/2, cy/2, r/2, dx, dy, cs); s < best {
							best, bdx, bdy = s, dx, dy
						}
					}
				}
				fdx, fdy := 2*bdx, 2*bdy
				best = sad(cur, prev, w, h, cx, cy, r, fdx, fdy, 2)
				for dy := -1; dy <= 1; dy++ {
					for dx := -1; dx <= 1; dx++ {
						if s := sad(cur, prev, w, h, cx, cy, r, 2*bdx+dx, 2*bdy+dy, 2); s < best {
							best, fdx, fdy = s, 2*bdx+dx, 2*bdy+dy
						}
					}
				}
				z := sad(cur, prev, w, h, cx, cy, r, 0, 0, 2)
				_ = zero
				if best < 0.85*z-0.5 {
					vx[j*nx+i] = max(-motionMax, min(motionMax-1, fdx))
					vy[j*nx+i] = max(-motionMax, min(motionMax-1, fdy))
				}
			}
		}(j)
	}
	wg.Wait()
	return vx, vy, nx, ny
}

// fieldAt: the field at (x, y), blended between its nodes.
func fieldAt(vx, vy []int, nx, ny int, x, y float64) (float64, float64) {
	fy := y / MotionStep
	j := max(0, min(ny-2, int(fy)))
	ty := fy - float64(j)
	fx := x / MotionStep
	i := max(0, min(nx-2, int(fx)))
	tx := fx - float64(i)
	a, b, c, d := j*nx+i, j*nx+i+1, (j+1)*nx+i, (j+1)*nx+i+1
	dx := (1-ty)*((1-tx)*float64(vx[a])+tx*float64(vx[b])) + ty*((1-tx)*float64(vx[c])+tx*float64(vx[d]))
	dy := (1-ty)*((1-tx)*float64(vy[a])+tx*float64(vy[b])) + ty*((1-tx)*float64(vy[c])+tx*float64(vy[d]))
	return dx, dy
}

// move: the field found (see motionField), the canvas moved by it. Bytes: 1
// (moved or not), then a bit a node and a byte a moving node.
func (v *Video) move() (int, int) {
	cv, w, h := &v.cv, v.w, v.h
	vx, vy, nx, ny := motionField(cv.t[0], v.prevY, w, h, v.Sparse)
	moved := 0
	for n := range vx {
		if vx[n] != 0 || vy[n] != 0 {
			moved++
		}
	}
	bytes := 1 + (nx*ny+7)/8 + moved
	if moved == 0 {
		bytes = 1
	}
	if v.MotionCoded {
		bytes = int(math.Ceil(v.mv.bits(vx, vy, nx, ny) / 8))
	}
	if moved == 0 {
		return bytes, 0
	}
	// the canvas moved (nearest sample of the old canvas at x - field(x))
	old := &v.old
	for k := 0; k < 3; k++ {
		old[k] = append(old[k][:0], cv.c[k]...)
	}
	for y := 0; y < h; y++ {
		fy := float64(y) / float64(BrushStep)
		j := min(ny-2, int(fy))
		ty := fy - float64(j)
		for x := 0; x < w; x++ {
			fx := float64(x) / float64(BrushStep)
			i := min(nx-2, int(fx))
			tx := fx - float64(i)
			a, b, c, d := j*nx+i, j*nx+i+1, (j+1)*nx+i, (j+1)*nx+i+1
			dx := (1-ty)*((1-tx)*float64(vx[a])+tx*float64(vx[b])) + ty*((1-tx)*float64(vx[c])+tx*float64(vx[d]))
			dy := (1-ty)*((1-tx)*float64(vy[a])+tx*float64(vy[b])) + ty*((1-tx)*float64(vy[c])+tx*float64(vy[d]))
			if BilinearMove {
				// the old canvas between its pixels at x - field(x)
				fx := math.Max(0, math.Min(float64(w-1), float64(x)-dx))
				fy := math.Max(0, math.Min(float64(h-1), float64(y)-dy))
				x0, y0 := int(fx), int(fy)
				x1, y1 := min(w-1, x0+1), min(h-1, y0+1)
				ax, ay := fx-float64(x0), fy-float64(y0)
				for k := 0; k < 3; k++ {
					o := old[k]
					cv.c[k][y*w+x] = (1-ay)*((1-ax)*o[y0*w+x0]+ax*o[y0*w+x1]) + ay*((1-ax)*o[y1*w+x0]+ax*o[y1*w+x1])
				}
				continue
			}
			sx := max(0, min(w-1, int(math.Round(float64(x)-dx))))
			sy := max(0, min(h-1, int(math.Round(float64(y)-dy))))
			for k := 0; k < 3; k++ {
				cv.c[k][y*w+x] = old[k][sy*w+sx]
			}
		}
	}
	return bytes, moved
}

// evalFast: as eval, in one pass (the gain from five sums a channel).
func (cv *canvas) evalFast(s *stamp) (float64, int) { return cv.evalStep(s, 1) }

// evalStep: as evalFast on every step-th pixel each way (the gain then an
// estimate, step^2 times too small).
func (cv *canvas) evalStep(s *stamp, step int) (float64, int) {
	r := boxR(s.lvl)
	side := 2*r + 1
	tab := ftab[tabIndex(s.kind, s.lvl, s.ang, s.hard)]
	sc := 1.0
	if s.half == 1 {
		sc = 0.5
	}
	var s3 float64
	var s1, s2, s4, s5 [3]float64
	x0, x1 := max(0, s.x-r), min(cv.w-1, s.x+r)
	y0, y1 := max(0, s.y-r), min(cv.h-1, s.y+r)
	t0, t1, t2 := cv.t[0], cv.t[1], cv.t[2]
	c0, c1, c2 := cv.c[0], cv.c[1], cv.c[2]
	for y := y0; y <= y1; y += step {
		base := (y-s.y+r)*side + r - s.x
		row := y * cv.w
		for x := x0; x <= x1; x += step {
			m := tab[base+x] * sc
			if m <= 0 {
				continue
			}
			o := row + x
			s3 += m * m
			c := c0[o]
			e := t0[o] - c
			mc := m * c
			s1[0] += m * e
			s2[0] += mc * e
			s4[0] += m * mc
			s5[0] += mc * mc
			c = c1[o]
			e = t1[o] - c
			mc = m * c
			s1[1] += m * e
			s2[1] += mc * e
			s4[1] += m * mc
			s5[1] += mc * mc
			c = c2[o]
			e = t2[o] - c
			mc = m * c
			s1[2] += m * e
			s2[2] += mc * e
			s4[2] += m * mc
			s5[2] += mc * mc
		}
	}
	work := ((x1-x0)/step + 1) * ((y1-y0)/step + 1)
	if s3 < 1e-6 {
		return 0, work
	}
	var g float64
	for k, q := range [3]float64{4, 8, 8} {
		col := math.Min(255, math.Max(0, q*math.Round((s1[k]+s4[k])/s3/q)))
		s.col[k] = col
		g += wt[k] * (2*col*s1[k] - 2*s2[k] - col*col*s3 + 2*col*s4[k] - s5[k])
	}
	return g, work
}

func (v *Video) probes(p []stamp, lvl, ag, x, y int) []stamp {
	ds := []int{-1, 0, 1}
	if v.Probes == 1 || (v.SmallTurn && radii[lvl] < 4) {
		ds = []int{0}
	}
	for hard := 0; hard < 2; hard++ {
		for half := 0; half < 2; half++ {
			kr := kRound
			if v.Hex {
				kr = kHex
			}
			p = append(p, stamp{kind: kr, lvl: lvl, hard: hard, half: half, x: x, y: y})
		}
		for _, d := range ds {
			p = append(p, stamp{kind: kOval, lvl: lvl, hard: hard, ang: ag + d, x: x, y: y},
				stamp{kind: kLine, lvl: lvl, hard: hard, ang: ag + d, x: x, y: y},
				stamp{kind: kEdge, lvl: lvl, hard: hard, ang: ag + d, x: x, y: y},
				stamp{kind: kEdge, lvl: lvl, hard: hard, ang: ag + d + turns/2, x: x, y: y})
		}
	}
	for i := range p {
		p[i].ang = ((p[i].ang % turns) + turns) % turns
	}
	return p
}

// flat tables: tables by index (no map on the hot path)
var (
	ftab     [][]float64
	ftabOnce sync.Once
)

func tabIndex(kind, lvl, ang, hard int) int {
	return ((kind*len(radii)+lvl)*turns+ang)*2 + hard
}

func makeFlat() {
	tableOnce.Do(makeTables)
	ftab = make([][]float64, kinds*len(radii)*turns*2)
	for k, t := range tables {
		ftab[tabIndex(k[0], k[1], k[2], k[3])] = t
	}
}

// parallel runs fn(i) for i < n on all cores, in this goroutine when n is
// small.
func parallel(n int, fn func(i int)) {
	if n < 16 {
		for i := 0; i < n; i++ {
			fn(i)
		}
		return
	}
	var next atomic.Int64
	var wg sync.WaitGroup
	nw := min(runtime.NumCPU(), n)
	for t := 0; t < nw; t++ {
		wg.Add(1)
		go func() {
			defer wg.Done()
			for {
				i := int(next.Add(1)) - 1
				if i >= n {
					return
				}
				fn(i)
			}
		}()
	}
	wg.Wait()
}

func integralInto(s, v []float64, w, h int) {
	clear(s[:w+1])
	for y := 0; y < h; y++ {
		var row float64
		s[(y+1)*(w+1)] = 0
		for x := 0; x < w; x++ {
			row += v[y*w+x]
			s[(y+1)*(w+1)+x+1] = s[y*(w+1)+x+1] + row
		}
	}
}

type vbuf struct {
	errm, gxx, gyy, gxy, dirty, touched []float64
	ie, ixx, iyy, ixy, idirty, itouched []float64
	res, ires                           [3][]float64
}

// fixable: the error one colour takes away over the window of radius r at
// (x, y), or over its left, right, top or bottom half (the best of them).
func fixable(ires *[3][]float64, w, h, x, y, r int) float64 {
	best := 0.0
	for _, q := range [5][4]int{{-r, -r, r, r}, {-r, -r, 0, r}, {0, -r, r, r}, {-r, -r, r, 0}, {-r, 0, r, r}} {
		x0, y0, x1, y1 := max(0, x+q[0]), max(0, y+q[1]), min(w-1, x+q[2]), min(h-1, y+q[3])
		n := float64((x1 - x0 + 1) * (y1 - y0 + 1))
		if n <= 0 {
			continue
		}
		var f float64
		for k := 0; k < 3; k++ {
			sm := rectSum(ires[k], w, h, x0, y0, x1, y1)
			f += wt[k] * sm * sm
		}
		best = max(best, f/n)
	}
	return best
}

// paint: greedy rounds (the price of a byte from 4e5, or 16 times where the
// frame before stopped, halving to LambdaMin) over the canvas as it is, up
// to the frame's bytes and work.
func (v *Video) paint(st *VStats) {
	ftabOnce.Do(makeFlat)
	cv, w, h := &v.cv, v.w, v.h
	if v.cells == nil {
		v.cells = make([][]vcell, len(radii))
	}
	b := &v.buf
	if len(b.errm) != w*h {
		mk := func(n int) []float64 { return make([]float64, n) }
		n, n1 := w*h, (w+1)*(h+1)
		*b = vbuf{mk(n), mk(n), mk(n), mk(n), mk(n), mk(n), mk(n1), mk(n1), mk(n1), mk(n1), mk(n1), mk(n1),
			[3][]float64{mk(n), mk(n), mk(n)}, [3][]float64{mk(n1), mk(n1), mk(n1)}}
	}
	// the refining weight: a still block's error counts more (its byte
	// cheaper)
	wq := func(o int) float64 { return 1 }
	wmean := func(x, y, r int) float64 { return 1 }
	if v.Refine && len(v.rw) == w*h {
		wq = func(o int) float64 { return v.rw[o] }
		wmean = func(x, y, r int) float64 {
			x0, y0, x1, y1 := max(0, x-r), max(0, y-r), min(w, x+r+1), min(h, y+r+1)
			return boxSum(v.irw, w, h, x, y, r) / float64(max(1, (x1-x0)*(y1-y0)))
		}
	}
	errm := b.errm
	for i := range errm {
		var e float64
		for k := 0; k < 3; k++ {
			d := cv.t[k][i] - cv.c[k][i]
			b.res[k][i] = d
			e += wt[k] * d * d
		}
		errm[i] = e * wq(i)
	}
	for y := 1; y < h-1; y++ {
		for x := 1; x < w-1; x++ {
			o := y*w + x
			gx := cv.t[0][o+1] - cv.t[0][o-1]
			gy := cv.t[0][o+w] - cv.t[0][o-w]
			b.gxx[o], b.gyy[o], b.gxy[o] = gx*gx, gy*gy, gx*gy
		}
	}
	integralInto(b.ixx, b.gxx, w, h)
	integralInto(b.iyy, b.gyy, w, h)
	integralInto(b.ixy, b.gxy, w, h)
	ixx, iyy, ixy := b.ixx, b.iyy, b.ixy
	dirty, touched := b.dirty, b.touched
	work := int64(0)
	out := func() bool { return v.Work > 0 && work >= v.Work }
	lambda := 4e5
	if v.lastLambda > 0 {
		lambda = min(4e5, 16*v.lastLambda)
	}
	lmin := max(0.5, v.LambdaMin)
	np := 28
	if v.Probes == 1 {
		np = 12
	}
	// sbytes: a stamp's price in bytes (6, or what it costs coded now)
	v.sm.Cells, v.sm.Sparse, v.sm.W, v.sm.H = v.PlaceCells, v.Sparse, w, h
	sbytes := func(s *stamp) float64 {
		if !v.RDChoice || !v.Coded {
			return StampBytes
		}
		var pre [3]int
		if o := s.y*w + s.x; s.x >= 0 && s.y >= 0 && s.x < w && s.y < h {
			for k, q := range [3]float64{4, 8, 8} {
				pre[k] = int(math.Max(0, math.Min(255, math.Round(cv.c[k][o])))) / int(q)
			}
		}
		return v.sm.cost(Stamp{s.kind, s.lvl, s.ang, s.hard, s.half, s.x, s.y,
			[3]int{int(s.col[0]) / 4, int(s.col[1]) / 8, int(s.col[2]) / 8}, pre}) / 8
	}
	// the bytes spent so far (the stamps at their price as counted), the
	// least a stamp costs (the cap's check)
	spent := float64(st.Bytes)
	minCost := float64(StampBytes)
	if v.RDChoice && v.Coded {
		minCost = 2
	}
	type job struct{ lvl, ci int }
	var todo []job
	scanWork := make([]int64, len(radii))
	// lay: the evaluated places' best stamps worth more than lambda a byte,
	// the most gain first (fresh: a new round, nothing painted under them yet)
	lay := func(lambda float64, fresh bool) {
		var cands []stamp
		var gains, costs []float64
		for lvl := range v.cells {
			for ci := range v.cells[lvl] {
				if c := &v.cells[lvl][ci]; c.evaluated && c.bv > lambda*StampBytes && c.bg > lambda*c.cost {
					cands = append(cands, c.best)
					gains = append(gains, c.bg)
					costs = append(costs, c.cost)
				}
			}
		}
		idx := make([]int, len(cands))
		for i := range idx {
			idx[i] = i
		}
		sort.SliceStable(idx, func(a, b int) bool { return gains[idx[a]] > gains[idx[b]] })
		if fresh {
			clear(dirty)
			clear(touched)
		}
		for _, i := range idx {
			s := cands[i]
			g := gains[i]
			rr := boxR(s.lvl)
			// looked at again only where a stamp of this round has painted
			// under it (else its colour and gain stand)
			hit := false
			for y := max(0, s.y-rr); y <= min(h-1, s.y+rr) && !hit; y++ {
				for x := max(0, s.x-rr); x <= min(w-1, s.x+rr); x++ {
					if touched[y*w+x] != 0 {
						hit = true
						break
					}
				}
			}
			if hit {
				var wk int
				g, wk = cv.evalFast(&s)
				g *= wmean(s.x, s.y, rr)
				work += int64(wk)
			}
			if g <= lambda*costs[i] {
				continue
			}
			if spent+costs[i] > float64(v.MaxB) {
				continue
			}
			var pre [3]int
			if o := s.y*w + s.x; s.x >= 0 && s.y >= 0 && s.x < w && s.y < h {
				for k, q := range [3]float64{4, 8, 8} {
					pre[k] = int(math.Max(0, math.Min(255, math.Round(cv.c[k][o])))) / int(q)
				}
			}
			cv.apply(&s)
			if v.Debug {
				v.dbgCover(&s, st)
				r := g / math.Max(1e-9, lambda*costs[i])
				switch {
				case r < 1.5:
					st.DbgRatio[0]++
				case r < 3:
					st.DbgRatio[1]++
				case r < 10:
					st.DbgRatio[2]++
				default:
					st.DbgRatio[3]++
				}
				if b := (s.y/32)*((w+31)/32) + s.x/32; len(v.still) > b && v.still[b] == 0 {
					st.DbgMoving++
				}
			}
			touch := func(s *stamp) {
				rr := boxR(s.lvl)
				for y := max(0, s.y-rr); y <= min(h-1, s.y+rr); y++ {
					for x := max(0, s.x-rr); x <= min(w-1, s.x+rr); x++ {
						o := y*w + x
						dirty[o], touched[o] = 1, 1
						var e float64
						for k := 0; k < 3; k++ {
							d := cv.t[k][o] - cv.c[k][o]
							b.res[k][o] = d
							e += wt[k] * d * d
						}
						errm[o] = e * wq(o)
					}
				}
			}
			touch(&s)
			st.Bytes += StampBytes
			spent += costs[i]
			st.Stamps++
			st.ByKind[s.kind]++
			st.Laid = append(st.Laid, Stamp{s.kind, s.lvl, s.ang, s.hard, s.half, s.x, s.y,
				[3]int{int(s.col[0]) / 4, int(s.col[1]) / 8, int(s.col[2]) / 8}, pre})
			if spent+minCost > float64(v.MaxB) {
				break
			}
		}
	}
	for round := 0; spent+minCost <= float64(v.MaxB) && lambda >= lmin && !out(); round++ {
		integralInto(b.ie, errm, w, h)
		ie := b.ie
		if round > 0 {
			integralInto(b.idirty, dirty, w, h)
		}
		idirty := b.idirty
		if v.Gate > 0 {
			parallel(3, func(k int) { integralInto(b.ires[k], b.res[k], w, h) })
		}
		// each size's places: looked at again where the round before painted
		parallel(len(radii), func(lvl int) {
			a := radii[lvl]
			r := int(math.Ceil(a))
			g := max(1, int(a))
			gw, gh := (w+g-1)/g, (h+g-1)/g
			if len(v.cells[lvl]) != gw*gh {
				v.cells[lvl] = make([]vcell, gw*gh)
			}
			cl := v.cells[lvl]
			sd := 1 // places looked at a step apart in big cells
			if v.Sparse && g >= 8 {
				sd = g / 4
			}
			var sw int64
			for cy := 0; cy < h; cy += g {
				for cx := 0; cx < w; cx += g {
					c := &cl[(cy/g)*gw+cx/g]
					if round == 0 || rectSum(idirty, w, h, cx-r-1, cy-r-1, cx+g-1+r+1, cy+g-1+r+1) > 0 {
						bx, by, bv := cx, cy, -1.0
						for y := cy + sd/2; y < min(h, cy+g); y += sd {
							for x := cx + sd/2; x < min(w, cx+g); x += sd {
								if s := boxSum(ie, w, h, x, y, r); s > bv {
									bx, by, bv = x, y, s
								}
							}
						}
						sw += int64(min(g, h-cy) * min(g, w-cx) / (sd * sd))
						*c = vcell{bx: bx, by: by, bv: bv}
						if v.Gate > 0 {
							c.fix = fixable(&b.ires, w, h, bx, by, r)
						}
					}
				}
			}
			scanWork[lvl] = sw
		})
		for _, sw := range scanWork {
			work += sw / 16 // a place scanned costs about 1/16 of a mask sample looked at
		}
		todo = todo[:0]
		for lvl := range radii {
			for ci := range v.cells[lvl] {
				if c := &v.cells[lvl][ci]; c.bv > lambda*StampBytes && !c.evaluated && (v.Gate == 0 || c.fix > v.Gate*lambda*StampBytes) {
					todo = append(todo, job{lvl, ci})
				}
			}
		}
		// the places with the most error first; as many as the work left
		// allows (counted before, so the same whatever the threads do)
		key := func(j job) float64 {
			bv := v.cells[j.lvl][j.ci].bv
			side := float64(2*boxR(j.lvl) + 1)
			switch v.Prio {
			case 1:
				return bv / (side * side)
			case 2:
				return bv / side
			}
			return bv
		}
		sort.SliceStable(todo, func(a, b int) bool { return key(todo[a]) > key(todo[b]) })
		n := 0
		for n < len(todo) && (v.Work == 0 || work < v.Work) {
			lvl := todo[n].lvl
			side := 2*boxR(lvl) + 1
			p := np
			if v.SmallTurn && radii[lvl] < 4 {
				p = 12
			}
			wk := int64(p * side * side)
			if v.Sub && radii[lvl] >= 4 {
				wk = int64(p*((side+1)/2)*((side+1)/2) + side*side)
			}
			work += wk
			st.LevelWork[lvl] += wk
			n++
		}
		todo = todo[:n]
		parallel(len(todo), func(ti int) {
			jb := todo[ti]
			c := &v.cells[jb.lvl][jb.ci]
			x, y, r := c.bx, c.by, int(math.Ceil(radii[jb.lvl]))
			jxx, jyy, jxy := boxSum(ixx, w, h, x, y, r+1), boxSum(iyy, w, h, x, y, r+1), boxSum(ixy, w, h, x, y, r+1)
			ag := int(math.Round(0.5*math.Atan2(2*jxy, jxx-jyy)/(2*math.Pi)*turns)) + turns
			var ps [28]stamp
			best, bg, bc, bs := stamp{}, 0.0, float64(StampBytes), math.Inf(-1)
			step := 1
			if v.Sub && radii[jb.lvl] >= 4 {
				step = 2
			}
			wd := wmean(x, y, boxR(jb.lvl))
			for _, s := range v.probes(ps[:0], jb.lvl, ag, x, y) {
				g, _ := cv.evalStep(&s, step)
				g *= wd
				if v.RDChoice && v.Coded {
					// the most gain less its price (the gain an estimate
					// at step: priced the same way)
					sc := sbytes(&s)
					if sg := g - lambda*sc/float64(step*step); g > 0 && sg > bs {
						best, bg, bc, bs = s, g, sc, sg
					}
				} else if g > bg {
					best, bg = s, g
				}
			}
			if step > 1 && bg > 0 {
				bg, _ = cv.evalFast(&best)
				bg *= wd
			}
			c.best, c.bg, c.cost, c.evaluated = best, bg, bc, true
		})
		lay(lambda, true)
		st.Lambda = lambda
		lambda /= 2
	}
	if out() && spent+minCost <= float64(v.MaxB) {
		// the work is spent: what was evaluated is still laid, down to the
		// least price (no new evaluations)
		lay(lmin, false)
	}
	v.lastLambda = st.Lambda
	// a new frame: every place is looked at again
	for lvl := range v.cells {
		for ci := range v.cells[lvl] {
			v.cells[lvl][ci].evaluated = false
		}
	}
	st.Work = work
}

// StampFields: the coded stamps' bits so far by field (kind, size, turn,
// hard+half, place, colour) and the places off their size's grid.
func (v *Video) StampFields() ([6]float64, int) { return v.sm.Field, v.sm.OffGrid }

// stillUpdate: each 32 x 32 block's frames still (its luma changed under
// RefineDY on the mean from the frame before), and the weight a pixel:
// 2^(still/RefineEvery), at most RefineMax, blended between the blocks'
// centres (no square edges).
func (v *Video) stillUpdate() {
	w, h := v.w, v.h
	const bs = 32
	bw, bh := (w+bs-1)/bs, (h+bs-1)/bs
	if len(v.still) != bw*bh {
		v.still = make([]int, bw*bh)
		v.rw, v.irw = make([]float64, w*h), make([]float64, (w+1)*(h+1))
	}
	every := float64(max(1, v.RefineEvery))
	bwt := make([]float64, bw*bh)
	for by := 0; by < bh; by++ {
		for bx := 0; bx < bw; bx++ {
			var d, e float64
			n := 0
			for y := by * bs; y < min(h, (by+1)*bs); y++ {
				for x := bx * bs; x < min(w, (bx+1)*bs); x++ {
					o := y*w + x
					d += math.Abs(v.cv.t[0][o] - v.prevY[o])
					q := v.cv.t[0][o] - v.cv.c[0][o]
					e += q * q
					n++
				}
			}
			b := by*bw + bx
			if d/float64(n) < RefineDY {
				v.still[b]++
			} else {
				v.still[b] = 0
			}
			bwt[b] = math.Min(v.RefineMax, math.Pow(2, float64(v.still[b])/every))
			// drawn well enough already: no cheaper byte (nothing more is
			// sent for it while it stands)
			if e/float64(n) < RefineDone || RefineStop > 0 && v.still[b] > RefineStop {
				bwt[b] = 1
			}
		}
	}
	for y := 0; y < h; y++ {
		fy := math.Max(0, math.Min(float64(bh-1), (float64(y)+0.5)/bs-0.5))
		j := min(bh-2, int(fy))
		if bh == 1 {
			j = 0
		}
		ty := fy - float64(j)
		for x := 0; x < w; x++ {
			fx := math.Max(0, math.Min(float64(bw-1), (float64(x)+0.5)/bs-0.5))
			i := min(bw-2, int(fx))
			if bw == 1 {
				i = 0
			}
			tx := fx - float64(i)
			at := func(i, j int) float64 { return bwt[min(bh-1, j)*bw+min(bw-1, i)] }
			v.rw[y*w+x] = (1-ty)*((1-tx)*at(i, j)+tx*at(i+1, j)) + ty*((1-tx)*at(i, j+1)+tx*at(i+1, j+1))
		}
	}
	integralInto(v.irw, v.rw, w, h)
}

// RefineDY: a block stands still while its luma changes less than this on
// the mean a frame.
var RefineDY = 1.5

// RefineDone: a block whose luma's mean squared error is under this is
// drawn well enough: no cheaper byte there.
var RefineDone = 9.0

// RefineStop (0: none): a block refined for this many frames still is
// left as it is (a burst after a stop, not for ever).
var RefineStop = 40

// dbgCover: stamp s takes the pixels its mask covers (over 0.3).
func (v *Video) dbgCover(s *stamp, st *VStats) {
	w, h := v.w, v.h
	if len(v.owner) != w*h {
		v.owner = make([]int32, w*h)
	}
	id := int32(len(v.sframe))
	v.sframe = append(v.sframe, v.frameNo)
	r := boxR(s.lvl)
	side := 2*r + 1
	tab := tables[[4]int{s.kind, s.lvl, s.ang, s.hard}]
	area := 0
	for y := max(0, s.y-r); y <= min(h-1, s.y+r); y++ {
		for x := max(0, s.x-r); x <= min(w-1, s.x+r); x++ {
			m := tab[(y-s.y+r)*side+x-s.x+r]
			if s.half == 1 {
				m /= 2
			}
			if m > 0.3 {
				v.owner[y*w+x] = id + 1
				area++
			}
		}
	}
	v.sarea = append(v.sarea, area)
	st.DbgArea += area
}

// dbgEnd: what this frame's stamps and those of 10 frames ago still own.
func (v *Video) dbgEnd(st *VStats) {
	cnt := map[int32]int{}
	for _, o := range v.owner {
		if o > 0 {
			if f := v.sframe[o-1]; f == v.frameNo || f == v.frameNo-10 {
				cnt[o-1]++
			}
		}
	}
	for id, f := range v.sframe {
		switch f {
		case v.frameNo:
			st.DbgKeep0 += cnt[int32(id)]
		case v.frameNo - 10:
			st.DbgAged += v.sarea[id]
			st.DbgKeep10 += cnt[int32(id)]
		}
	}
	v.frameNo++
}

// stampPixels: the pixels stamp s covers (its mask over 0.3).
func (v *Video) stampPixels(s *stamp, f func(o int)) {
	w, h := v.w, v.h
	r := boxR(s.lvl)
	side := 2*r + 1
	tab := tables[[4]int{s.kind, s.lvl, s.ang, s.hard}]
	for y := max(0, s.y-r); y <= min(h-1, s.y+r); y++ {
		for x := max(0, s.x-r); x <= min(w-1, s.x+r); x++ {
			m := tab[(y-s.y+r)*side+x-s.x+r]
			if s.half == 1 {
				m /= 2
			}
			if m > 0.3 {
				f(y*w + x)
			}
		}
	}
}

// psnrY: the canvas's luma against the frame's.
func (cv *canvas) psnrY() float64 {
	var se float64
	for i := range cv.t[0] {
		d := cv.t[0][i] - math.Round(cv.c[0][i])
		se += d * d
	}
	return 10 * math.Log10(255*255/math.Max(se/float64(len(cv.t[0])), 1e-9))
}

// hexWash: the canvas from a hexagons' lattice step apart (rows step·√3/2
// apart, every other one half a step over), each cell the mean colour of
// the pixels nearest its centre (Y in 4s, Cb and Cr in 8s), told as each
// one's difference from the cell before in raster order (adaptive). Flat,
// or (smooth) blended between the near centres. The bytes it costs.
func (v *Video) hexWash(step float64, smooth bool) int {
	cv, w, h := &v.cv, v.w, v.h
	rh := step * math.Sqrt(3) / 2
	ny := int(float64(h)/rh) + 2
	nx := int(float64(w)/step) + 2
	centre := func(i, j int) (float64, float64) {
		x := float64(i) * step
		if j%2 == 1 {
			x += step / 2
		}
		return x, float64(j) * rh
	}
	cell := make([]int, w*h)
	var sum [3][]float64
	for k := range sum {
		sum[k] = make([]float64, nx*ny)
	}
	cnt := make([]float64, nx*ny)
	for y := 0; y < h; y++ {
		j0 := int(math.Round(float64(y) / rh))
		for x := 0; x < w; x++ {
			best, bd := 0, math.Inf(1)
			for j := max(0, j0-1); j <= min(ny-1, j0+1); j++ {
				i0 := int(math.Round(float64(x) / step))
				for i := max(0, i0-1); i <= min(nx-1, i0+1); i++ {
					cx, cy := centre(i, j)
					if d := (cx-float64(x))*(cx-float64(x)) + (cy-float64(y))*(cy-float64(y)); d < bd {
						best, bd = j*nx+i, d
					}
				}
			}
			cell[y*w+x] = best
			for k := 0; k < 3; k++ {
				sum[k][best] += cv.t[k][y*w+x]
			}
			cnt[best]++
		}
	}
	var col [3][]float64
	var m [3]adaptN
	bits := 0.0
	prev := [3]int{32, 16, 16}
	for k := range col {
		col[k] = make([]float64, nx*ny)
	}
	for n := range cnt {
		if cnt[n] == 0 {
			continue
		}
		for k, q := range [3]float64{4, 8, 8} {
			l := int(math.Min(255/q, math.Max(0, math.Round(sum[k][n]/cnt[n]/q))))
			r := colRange[k]
			bits += m[k].bits(l-prev[k]+r, 2*r+1)
			prev[k] = l
			col[k][n] = float64(l) * q
		}
	}
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			o := y*w + x
			if !smooth {
				for k := 0; k < 3; k++ {
					cv.c[k][o] = col[k][cell[o]]
				}
				continue
			}
			// the near centres weighed by (1 - d/step)^2
			var acc [3]float64
			var sw float64
			j0 := int(math.Round(float64(y) / rh))
			i0 := int(math.Round(float64(x) / step))
			for j := max(0, j0-1); j <= min(ny-1, j0+1); j++ {
				for i := max(0, i0-1); i <= min(nx-1, i0+1); i++ {
					if cnt[j*nx+i] == 0 {
						continue
					}
					cx, cy := centre(i, j)
					d := math.Hypot(cx-float64(x), cy-float64(y)) / step
					if d >= 1 {
						continue
					}
					wt := (1 - d) * (1 - d)
					for k := 0; k < 3; k++ {
						acc[k] += wt * col[k][j*nx+i]
					}
					sw += wt
				}
			}
			for k := 0; k < 3; k++ {
				if sw > 0 {
					cv.c[k][o] = acc[k] / sw
				} else {
					cv.c[k][o] = col[k][cell[o]]
				}
			}
		}
	}
	return int(math.Ceil(bits / 8))
}

// downWash: the frame's f x f blocks' means (Y in 4s, Cb and Cr in 8s),
// each told as its difference from the one before in raster order
// (adaptive), the canvas from them stretched back (bilinear between the
// blocks' centres). The bytes it costs.
func (v *Video) downWash(f int) int {
	cv, w, h := &v.cv, v.w, v.h
	sw, sh := (w+f-1)/f, (h+f-1)/f
	var small [3][]float64
	var m [3]adaptN
	bits := 0.0
	prev := [3]int{32, 16, 16}
	for k := range small {
		small[k] = make([]float64, sw*sh)
	}
	for by := 0; by < sh; by++ {
		for bx := 0; bx < sw; bx++ {
			for k, q := range [3]float64{4, 8, 8} {
				var sum float64
				n := 0
				for y := by * f; y < min(h, (by+1)*f); y++ {
					for x := bx * f; x < min(w, (bx+1)*f); x++ {
						sum += cv.t[k][y*w+x]
						n++
					}
				}
				l := int(math.Min(255/q, math.Max(0, math.Round(sum/float64(n)/q))))
				r := colRange[k]
				bits += m[k].bits(l-prev[k]+r, 2*r+1)
				prev[k] = l
				small[k][by*sw+bx] = float64(l) * q
			}
		}
	}
	for y := 0; y < h; y++ {
		fy := math.Max(0, math.Min(float64(sh-1), (float64(y)+0.5)/float64(f)-0.5))
		j := min(sh-1, int(fy))
		j1 := min(sh-1, j+1)
		ty := fy - float64(j)
		for x := 0; x < w; x++ {
			fx := math.Max(0, math.Min(float64(sw-1), (float64(x)+0.5)/float64(f)-0.5))
			i := min(sw-1, int(fx))
			i1 := min(sw-1, i+1)
			tx := fx - float64(i)
			for k := 0; k < 3; k++ {
				s := small[k]
				cv.c[k][y*w+x] = (1-ty)*((1-tx)*s[j*sw+i]+tx*s[j*sw+i1]) + ty*((1-tx)*s[j1*sw+i]+tx*s[j1*sw+i1])
			}
		}
	}
	return int(math.Ceil(bits / 8))
}
