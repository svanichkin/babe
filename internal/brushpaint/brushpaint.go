// Package brushpaint paints a still frame with brushes as in a paint
// program (tests/tmp/painter, as it made the crops of 2026-11-26 16:17): soft
// round dabs, ovals, lines, edges of any size, turn and place (no grid), each
// laid over the canvas with its colour (canvas = canvas (1 - m) + colour m).
// The canvas starts as the frame's mean colour; stamps are chosen greedily,
// the largest error first, while a stamp takes away more than its bytes cost
// (the price of a byte halves round by round), up to a byte budget. Slow
// (seconds a frame): a photo, not a video. A stamp as sent is 6 bytes (no
// compression). An experiment (BabeCam shows it).
package brushpaint

import (
	"math"
	"runtime"
	"sort"
	"sync"
)

const StampBytes = 6

var radii = []float64{16, 11, 8, 5.5, 4, 2.8, 2, 1.4, 1}

const (
	kRound = iota
	kOval  // 1 : 2
	kLine  // 1 : 4
	kEdge  // one side of a soft round window
	kHex   // a hexagon (flat top and bottom), no turn
	kinds
)

var kindName = []string{"круглое пятно", "овал", "линия", "край", "шестиугольник"}

const turns = 64

type stamp struct {
	kind, lvl, ang, hard, half int // half: opacity 1/2
	x, y                       int
	col                        [3]float64
}

type canvas struct {
	w, h int
	t, c [3][]float64 // the target, the canvas
}

func fall(r float64, hard int) float64 {
	h := 0.4
	if hard == 1 {
		h = 0.8
	}
	switch {
	case r >= 1:
		return 0
	case r <= h:
		return 1
	}
	t := (r - h) / (1 - h)
	return 1 - t*t*(3-2*t)
}

// mask of st at (dx, dy) from its centre: u across (the turn), v along.
func mask(st *stamp, cs, sn, dx, dy float64) float64 {
	a := radii[st.lvl]
	u, v := cs*dx+sn*dy, -sn*dx+cs*dy
	var m float64
	switch st.kind {
	case kRound:
		m = fall(math.Hypot(u, v)/a, st.hard)
	case kHex:
		m = fall(math.Max(math.Abs(u), math.Abs(u)/2+math.Abs(v)*math.Sqrt(3)/2)/a, st.hard)
	case kOval:
		m = fall(math.Hypot(u/math.Max(0.5, a/2), v/a), st.hard)
	case kLine:
		m = fall(math.Hypot(u/math.Max(0.5, a/4), v/a), st.hard)
	case kEdge:
		sw := math.Max(0.5, a*0.4)
		if st.hard == 1 {
			sw = math.Max(0.5, a*0.12)
		}
		s := math.Min(1, math.Max(0, 0.5+u/(2*sw)))
		m = fall(math.Hypot(u, v)/a, 0) * s * s * (3 - 2*s)
	}
	if st.half == 1 {
		m /= 2
	}
	return m
}

var wt = [3]float64{1, 0.5, 0.5}

// tables: every mask over its (2r+1)^2 box, r = ceil(radius)+1, by kind,
// size, turn and hardness: made once by mask (the same numbers), then only
// read.
var (
	tables    = map[[4]int][]float64{}
	tableOnce sync.Once
)

func boxR(lvl int) int { return int(math.Ceil(radii[lvl])) + 1 }

func makeTables() {
	add := func(kind, lvl, ang, hard int) {
		r := boxR(lvl)
		side := 2*r + 1
		t := make([]float64, side*side)
		th := 2 * math.Pi * float64(ang) / turns
		cs, sn := math.Cos(th), math.Sin(th)
		st := stamp{kind: kind, lvl: lvl, ang: ang, hard: hard}
		for y := 0; y < side; y++ {
			for x := 0; x < side; x++ {
				t[y*side+x] = mask(&st, cs, sn, float64(x-r), float64(y-r))
			}
		}
		tables[[4]int{kind, lvl, ang, hard}] = t
	}
	for lvl := range radii {
		for hard := 0; hard < 2; hard++ {
			add(kRound, lvl, 0, hard)
			add(kHex, lvl, 0, hard)
			for ang := 0; ang < turns; ang++ {
				add(kOval, lvl, ang, hard)
				add(kLine, lvl, ang, hard)
				add(kEdge, lvl, ang, hard)
			}
		}
	}
}

// eval: the stamp's colour (best for the canvas now, quantised) and the error
// it takes away.
func (cv *canvas) eval(st *stamp) float64 {
	r := boxR(st.lvl)
	side := 2*r + 1
	tab := tables[[4]int{st.kind, st.lvl, st.ang, st.hard}]
	half := st.half == 1
	var ww float64
	var num [3]float64
	x0, x1 := max(0, st.x-r), min(cv.w-1, st.x+r)
	y0, y1 := max(0, st.y-r), min(cv.h-1, st.y+r)
	for y := y0; y <= y1; y++ {
		base := (y-st.y+r)*side + r - st.x // tab[base+x]: the mask at x
		for x := x0; x <= x1; x++ {
			m := tab[base+x]
			if half {
				m /= 2
			}
			if m <= 0 {
				continue
			}
			o := y*cv.w + x
			ww += m * m
			for k := 0; k < 3; k++ {
				num[k] += m * (cv.t[k][o] - cv.c[k][o] + m*cv.c[k][o])
			}
		}
	}
	if ww < 1e-6 {
		return 0
	}
	for k, q := range [3]float64{4, 8, 8} {
		st.col[k] = math.Min(255, math.Max(0, q*math.Round(num[k]/ww/q)))
	}
	var g float64
	for y := y0; y <= y1; y++ {
		base := (y-st.y+r)*side + r - st.x // tab[base+x]: the mask at x
		for x := x0; x <= x1; x++ {
			m := tab[base+x]
			if half {
				m /= 2
			}
			if m <= 0 {
				continue
			}
			o := y*cv.w + x
			for k := 0; k < 3; k++ {
				e0 := cv.t[k][o] - cv.c[k][o]
				e1 := e0 - m*(st.col[k]-cv.c[k][o])
				g += wt[k] * (e0*e0 - e1*e1)
			}
		}
	}
	return g
}

func (cv *canvas) apply(st *stamp) {
	r := boxR(st.lvl)
	side := 2*r + 1
	tab := tables[[4]int{st.kind, st.lvl, st.ang, st.hard}]
	for y := max(0, st.y-r); y <= min(cv.h-1, st.y+r); y++ {
		base := (y-st.y+r)*side + r - st.x // tab[base+x]: the mask at x
		for x := max(0, st.x-r); x <= min(cv.w-1, st.x+r); x++ {
			m := tab[base+x]
			if st.half == 1 {
				m /= 2
			}
			if m > 0 {
				o := y*cv.w + x
				for k := 0; k < 3; k++ {
					cv.c[k][o] += m * (st.col[k] - cv.c[k][o])
				}
			}
		}
	}
}

// integral of a w x h map, (w+1) x (h+1)
func integral(v []float64, w, h int) []float64 {
	s := make([]float64, (w+1)*(h+1))
	for y := 0; y < h; y++ {
		var row float64
		for x := 0; x < w; x++ {
			row += v[y*w+x]
			s[(y+1)*(w+1)+x+1] = s[y*(w+1)+x+1] + row
		}
	}
	return s
}

func boxSum(s []float64, w, h, x, y, r int) float64 {
	x0, y0, x1, y1 := max(0, x-r), max(0, y-r), min(w, x+r+1), min(h, y+r+1)
	return s[y1*(w+1)+x1] - s[y0*(w+1)+x1] - s[y1*(w+1)+x0] + s[y0*(w+1)+x0]
}

func rectSum(s []float64, w, h, x0, y0, x1, y1 int) float64 {
	x0, y0, x1, y1 = max(0, x0), max(0, y0), min(w, x1+1), min(h, y1+1)
	if x0 >= x1 || y0 >= y1 {
		return 0
	}
	return s[y1*(w+1)+x1] - s[y0*(w+1)+x1] - s[y1*(w+1)+x0] + s[y0*(w+1)+x0]
}

type use struct {
	n    int
	gain float64
}

// Stats of a painting.
type Stats struct {
	Bytes, Stamps int
	ByKind        [kinds]int
	PSNR          float64 // Y
}

// Paint paints the frame (Y, Cb, Cr planes, w x h) up to maxB bytes and
// returns the canvas.
func Paint(src [3][]byte, w, h, maxB int) ([3][]byte, Stats) {
	tableOnce.Do(makeTables)
	cv := &canvas{w: w, h: h}
	var mean [3]float64
	for k := 0; k < 3; k++ {
		cv.t[k] = make([]float64, w*h)
		cv.c[k] = make([]float64, w*h)
		for i := 0; i < w*h; i++ {
			cv.t[k][i] = float64(src[k][i])
			mean[k] += cv.t[k][i]
		}
		mean[k] /= float64(w * h)
		for i := range cv.c[k] {
			cv.c[k][i] = math.Round(mean[k])
		}
	}
	// the target's gradients for the turns
	gxx, gyy, gxy := make([]float64, w*h), make([]float64, w*h), make([]float64, w*h)
	for y := 1; y < h-1; y++ {
		for x := 1; x < w-1; x++ {
			o := y*w + x
			gx := cv.t[0][o+1] - cv.t[0][o-1]
			gy := cv.t[0][o+w] - cv.t[0][o-w]
			gxx[o], gyy[o], gxy[o] = gx*gx, gy*gy, gx*gy
		}
	}
	ixx, iyy, ixy := integral(gxx, w, h), integral(gyy, w, h), integral(gxy, w, h)
	bytes, stamps := 3, 0
	uses := make([][]use, kinds)
	for k := range uses {
		uses[k] = make([]use, len(radii))
	}
	// Each place (a cell of each size's grid) keeps its best stamp from the
	// round it was made in; a round makes it again only when a stamp of the
	// round before touched what it reads (the cell, the brush's reach and a
	// pixel more): the same stamps as making all again, in less time.
	type cell struct {
		bx, by    int
		bv        float64
		best      stamp
		bg        float64
		evaluated bool
	}
	cells := make([][]cell, len(radii))
	dirty := make([]float64, w*h)
	var idirty []float64
	lambda := 4e5 // the error a byte must take away
	for round := 0; bytes < maxB && lambda > 0.5; round++ {
		errm := make([]float64, w*h)
		for i := range errm {
			for k := 0; k < 3; k++ {
				d := cv.t[k][i] - cv.c[k][i]
				errm[i] += wt[k] * d * d
			}
		}
		ie := integral(errm, w, h)
		if round > 0 {
			idirty = integral(dirty, w, h)
		}
		var cands []stamp
		var gains []float64
		for lvl, a := range radii {
			r := int(math.Ceil(a))
			g := max(1, int(a))
			gw, gh := (w+g-1)/g, (h+g-1)/g
			if cells[lvl] == nil {
				cells[lvl] = make([]cell, gw*gh)
			}
			cl := cells[lvl]
			var todo []int
			for cy := 0; cy < h; cy += g {
				for cx := 0; cx < w; cx += g {
					ci := (cy/g)*gw + cx/g
					c := &cl[ci]
					if round == 0 || rectSum(idirty, w, h, cx-r-1, cy-r-1, cx+g-1+r+1, cy+g-1+r+1) > 0 {
						bx, by, bv := cx, cy, -1.0
						for y := cy; y < min(h, cy+g); y++ {
							for x := cx; x < min(w, cx+g); x++ {
								if v := boxSum(ie, w, h, x, y, r); v > bv {
									bx, by, bv = x, y, v
								}
							}
						}
						*c = cell{bx: bx, by: by, bv: bv}
					}
					if c.bv > lambda*StampBytes && !c.evaluated {
						todo = append(todo, ci)
					}
				}
			}
			var wg sync.WaitGroup
			nw := runtime.NumCPU()
			for t := 0; t < nw; t++ {
				wg.Add(1)
				go func(t int) {
					defer wg.Done()
					for ti := t; ti < len(todo); ti += nw {
						c := &cl[todo[ti]]
						x, y := c.bx, c.by
						jxx, jyy, jxy := boxSum(ixx, w, h, x, y, r+1), boxSum(iyy, w, h, x, y, r+1), boxSum(ixy, w, h, x, y, r+1)
						ag := int(math.Round(0.5*math.Atan2(2*jxy, jxx-jyy)/(2*math.Pi)*turns)) + turns
						best, bg := stamp{}, 0.0
						try := func(s stamp) {
							s.ang = ((s.ang % turns) + turns) % turns
							if g := cv.eval(&s); g > bg {
								best, bg = s, g
							}
						}
						for hard := 0; hard < 2; hard++ {
							for half := 0; half < 2; half++ {
								try(stamp{kind: kRound, lvl: lvl, hard: hard, half: half, x: x, y: y})
							}
							for d := -1; d <= 1; d++ {
								try(stamp{kind: kOval, lvl: lvl, hard: hard, ang: ag + d, x: x, y: y})
								try(stamp{kind: kLine, lvl: lvl, hard: hard, ang: ag + d, x: x, y: y})
								try(stamp{kind: kEdge, lvl: lvl, hard: hard, ang: ag + d, x: x, y: y})
								try(stamp{kind: kEdge, lvl: lvl, hard: hard, ang: ag + d + turns/2, x: x, y: y})
							}
						}
						c.best, c.bg, c.evaluated = best, bg, true
					}
				}(t)
			}
			wg.Wait()
			for ci := range cl {
				if c := &cl[ci]; c.evaluated && c.bv > lambda*StampBytes && c.bg > lambda*StampBytes {
					cands = append(cands, c.best)
					gains = append(gains, c.bg)
				}
			}
		}
		idx := make([]int, len(cands))
		for i := range idx {
			idx[i] = i
		}
		sort.SliceStable(idx, func(a, b int) bool { return gains[idx[a]] > gains[idx[b]] })
		clear(dirty)
		for _, i := range idx {
			s := cands[i]
			g := cv.eval(&s) // the canvas changed under it
			if g <= lambda*StampBytes {
				continue
			}
			cv.apply(&s)
			rr := boxR(s.lvl)
			for y := max(0, s.y-rr); y <= min(h-1, s.y+rr); y++ {
				for x := max(0, s.x-rr); x <= min(w-1, s.x+rr); x++ {
					dirty[y*w+x] = 1
				}
			}
			bytes += StampBytes
			stamps++
			uses[s.kind][s.lvl].n++
			uses[s.kind][s.lvl].gain += g
			if bytes >= maxB {
				break
			}
		}
		lambda /= 2
	}
	var out [3][]byte
	for k := 0; k < 3; k++ {
		out[k] = make([]byte, w*h)
		for i, v := range cv.c[k] {
			out[k][i] = byte(math.Min(255, math.Max(0, math.Round(v))))
		}
	}
	st := Stats{Bytes: bytes, Stamps: stamps}
	for k := range uses {
		for l := range uses[k] {
			st.ByKind[k] += uses[k][l].n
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
