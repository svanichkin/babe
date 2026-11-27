package brushpaint

import "math"

// The stamps told by an adaptive range coder: the code lengths of a model
// both ends keep from frame to frame (the bits an ideal range coder takes;
// a real one is within a fraction of a percent). A stamp: its kind; its size
// (by kind); its turn (kinds that turn, by kind); hardness and half
// opacity; the place as the high bits of x and y (eights, adaptive) and
// their low three bits as they are; the colour as its difference from the
// canvas under the stamp's centre before it (levels, adaptive by channel).

// adaptN: an adaptive model of n symbols.
type adaptN struct {
	c   []float64
	tot float64 // the counts' sum
}

// cost: v's code length now (the model unchanged).
func (a *adaptN) cost(v, n int) float64 {
	if v < 0 || v >= n {
		return 32
	}
	if a.c == nil {
		return math.Log2(float64(n))
	}
	return -math.Log2((a.c[v] + 0.2) / (a.tot + 0.2*float64(n)))
}

func (a *adaptN) bits(v, n int) float64 {
	if a.c == nil {
		a.c = make([]float64, n)
	}
	if v < 0 || v >= n {
		return 32 // out of the alphabet (not seen)
	}
	p := (a.c[v] + 0.2) / (a.tot + 0.2*float64(n))
	a.c[v]++
	a.tot++
	if a.tot > 8193 {
		a.tot = 0
		for i := range a.c {
			a.c[i] /= 2
			a.tot += a.c[i]
		}
	}
	return -math.Log2(p)
}

type stampModel struct {
	kind       adaptN
	size, turn [kinds]adaptN
	hard, half adaptN
	xh, yh     adaptN
	col        [3]adaptN
	// the place by the size's search cells (Cells): the cell's column and
	// row, the place among the cell's looked-at ones
	cx, cy, ox, oy [9]adaptN
	Cells          bool
	Sparse         bool
	W, H           int
	// the bits so far by field: kind, size, turn, hard+half, place, colour;
	// off-grid places (told as x, y)
	Field   [6]float64
	OffGrid int
}

// colRange: a channel's colour levels (Y in 4s, Cb and Cr in 8s).
var colRange = [3]int{64, 32, 32}

// cost: s's code length now, the model unchanged (as bits would tell it).
func (m *stampModel) cost(s Stamp) float64 {
	b := m.kind.cost(s.Kind, kinds) + m.size[s.Kind].cost(s.Size, 9)
	if s.Kind != kRound && s.Kind != kHex {
		b += m.turn[s.Kind].cost(s.Turn, 64)
	}
	b += m.hard.cost(s.Hard, 2) + m.half.cost(s.Half, 2)
	placed := false
	if m.Cells {
		g := max(1, int(radii[s.Size]))
		sd := 1
		if m.Sparse && g >= 8 {
			sd = g / 4
		}
		ox, oy := s.X%g-sd/2, s.Y%g-sd/2
		if ox >= 0 && oy >= 0 && ox%sd == 0 && oy%sd == 0 {
			n := (g + sd - 1) / sd
			b += m.cx[s.Size].cost(s.X/g, (m.W+g-1)/g) + m.cy[s.Size].cost(s.Y/g, (m.H+g-1)/g) +
				m.ox[s.Size].cost(ox/sd, n) + m.oy[s.Size].cost(oy/sd, n)
			placed = true
		}
	}
	if !placed {
		b += m.xh.cost(s.X>>3, 512) + m.yh.cost(s.Y>>3, 512) + 6
	}
	for k := 0; k < 3; k++ {
		n := colRange[k]
		b += m.col[k].cost(s.Col[k]-s.Pre[k]+n, 2*n+1)
	}
	return b
}

// bits: the code length of s (the model learns it).
func (m *stampModel) bits(s Stamp) float64 {
	f := [6]float64{}
	f[0] = m.kind.bits(s.Kind, kinds)
	f[1] = m.size[s.Kind].bits(s.Size, 9)
	if s.Kind != kRound && s.Kind != kHex {
		f[2] = m.turn[s.Kind].bits(s.Turn, 64)
	}
	f[3] = m.hard.bits(s.Hard, 2) + m.half.bits(s.Half, 2)
	f[4] = -1
	if m.Cells {
		// the size's cells: a step g, places looked at every sd from sd/2
		a := radii[s.Size]
		g := max(1, int(a))
		sd := 1
		if m.Sparse && g >= 8 {
			sd = g / 4
		}
		ox, oy := s.X%g-sd/2, s.Y%g-sd/2
		if ox >= 0 && oy >= 0 && ox%sd == 0 && oy%sd == 0 {
			n := (g + sd - 1) / sd
			f[4] = m.cx[s.Size].bits(s.X/g, (m.W+g-1)/g) + m.cy[s.Size].bits(s.Y/g, (m.H+g-1)/g) +
				m.ox[s.Size].bits(ox/sd, n) + m.oy[s.Size].bits(oy/sd, n)
		} else {
			m.OffGrid++
		}
	}
	if f[4] < 0 {
		f[4] = m.xh.bits(s.X>>3, 512) + m.yh.bits(s.Y>>3, 512) + 6
	}
	for k := 0; k < 3; k++ {
		n := colRange[k]
		f[5] += m.col[k].bits(s.Col[k]-s.Pre[k]+n, 2*n+1)
	}
	b := 0.0
	for i, x := range f {
		m.Field[i] += x
		b += x
	}
	return b
}

// motionCode: the brush video's motion field by an adaptive model (both
// ends): each node in raster order, "as the frame before" (by how many of
// the left and upper nodes were); else the vector's difference from the
// left node's (the upper's at a row's start), each part adaptive.
type motionCode struct {
	same   [3]adaptN
	dx, dy adaptN
	px, py []int
}

func (m *motionCode) bits(vx, vy []int, nx, ny int) float64 {
	if len(m.px) != len(vx) {
		m.px, m.py = make([]int, len(vx)), make([]int, len(vy))
	}
	b := 0.0
	same := make([]bool, len(vx))
	for j := 0; j < ny; j++ {
		for i := 0; i < nx; i++ {
			n := j*nx + i
			ctx := 0
			if i > 0 && same[n-1] {
				ctx++
			}
			if j > 0 && same[n-nx] {
				ctx++
			}
			same[n] = vx[n] == m.px[n] && vy[n] == m.py[n]
			if same[n] {
				b += m.same[ctx].bits(1, 2)
				continue
			}
			b += m.same[ctx].bits(0, 2)
			rx, ry := 0, 0
			switch {
			case i > 0:
				rx, ry = vx[n-1], vy[n-1]
			case j > 0:
				rx, ry = vx[n-nx], vy[n-nx]
			}
			b += m.dx.bits(vx[n]-rx+32, 65) + m.dy.bits(vy[n]-ry+32, 65)
		}
	}
	copy(m.px, vx)
	copy(m.py, vy)
	return b
}
