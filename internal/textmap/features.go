// Package textmap classifies 8x8 cells as text/graphics-like or photographic.
// It is an encoder-side experiment, not an OCR engine.
package textmap

const Side = 8
const Inputs = 32
const Hidden = 16
const baseFeatures = 24

type Cell struct {
	F    [baseFeatures]int8
	Skip bool
}

// Features makes cheap contrast/shape descriptors. Pixels outside a partial
// edge cell repeat the last source pixel. No diagonal-only sampling: a thin
// stroke between samples must still reach the classifier.
func Features(src []byte, stride, w, h, x0, y0 int) Cell {
	var p [64]byte
	lo, hi, sum := 255, 0, 0
	if x0+8 <= w && y0+8 <= h {
		for y := 0; y < 8; y++ {
			copy(p[y*8:y*8+8], src[(y0+y)*stride+x0:(y0+y)*stride+x0+8])
		}
	} else {
		for y := 0; y < 8; y++ {
			row := src[min(h-1, y0+y)*stride:]
			for x := 0; x < 8; x++ {
				p[y*8+x] = row[min(w-1, x0+x)]
			}
		}
	}
	lo, hi, sum = cellStats(&p)

	var c Cell
	r := hi - lo
	c.F[0], c.F[1] = int8(r/2), int8(sum/128)
	if r <= 5 {
		c.Skip = true
		return c
	}
	// Reject a near-planar patch only after checking all its pixels.
	planar := true
	dx, dy := int(p[7])-int(p[0]), int(p[56])-int(p[0])
	for y := 0; y < 8 && planar; y++ {
		v := 7*int(p[0]) + dy*y
		for x := 0; x < 8; x++ {
			if abs(7*int(p[y*8+x])-v) > 7 {
				planar = false
				break
			}
			v += dx
		}
	}
	if planar {
		c.Skip = true
		return c
	}
	var hist [8]int
	var qsum, qlo, qhi [4]int
	for i := range qlo {
		qlo[i] = 255
	}
	var gx, gy, cx, cy, ex, ey, zx, zy, equal, sq int
	thr := max(3, r/4)
	binInv := (1<<24)/(r+1) + 1
	for y := 0; y < 8; y++ {
		for x := 0; x < 8; x++ {
			i := y*8 + x
			v := int(p[i])
			sq += (v - lo) * (v - lo)
			hist[min(7, (v-lo)*binInv>>21)]++
			q := y/4*2 + x/4
			qsum[q] += v
			qlo[q] = min(qlo[q], v)
			qhi[q] = max(qhi[q], v)
		}
	}
	for y := 0; y < 8; y++ {
		row := p[y*8 : y*8+8]
		prev := 0
		for x := 1; x < 8; x++ {
			delta := int(row[x]) - int(row[x-1])
			ad := abs(delta)
			gx += ad
			ex += 1 + ((ad - thr) >> 31)
			equal += 1 + ((1 - ad) >> 31)
			if x > 1 {
				cx += abs(prev - delta)
				zx += ((prev * delta) >> 31 & 1) * (1 + ((abs(prev) + ad - thr) >> 31))
			}
			prev = delta
		}
	}
	for x := 0; x < 8; x++ {
		prev := 0
		for y := 1; y < 8; y++ {
			delta := int(p[y*8+x]) - int(p[(y-1)*8+x])
			ad := abs(delta)
			gy += ad
			ey += 1 + ((ad - thr) >> 31)
			equal += 1 + ((1 - ad) >> 31)
			if y > 1 {
				cy += abs(prev - delta)
				zy += ((prev * delta) >> 31 & 1) * (1 + ((abs(prev) + ad - thr) >> 31))
			}
			prev = delta
		}
	}

	put := func(i, n, d int) { c.F[i] = int8(min(127, max(0, n*127/max(1, d)))) }
	// Variance without a square root; all normalization is integer.
	a := sum - 64*lo
	put(2, 64*sq-a*a, 1024*r*r)
	put(3, ex, 56)
	put(4, ey, 56)
	put(5, gx, 56*r)
	put(6, gy, 56*r)
	put(7, cx, 96*r)
	put(8, cy, 96*r)
	put(9, zx, 48)
	put(10, zy, 48)
	put(11, hist[0], 64)
	put(12, hist[7], 64)
	put(13, 64-hist[0]-hist[7], 64)
	nz := 0
	for _, n := range hist {
		if n > 0 {
			nz++
		}
	}
	put(14, nz, 8)
	put(15, equal, 112)
	for q := 0; q < 4; q++ {
		put(16+q, qsum[q]-16*lo, 16*r)
		put(20+q, qhi[q]-qlo[q], r)
	}
	return c
}

func abs(x int) int { m := x >> 31; return (x ^ m) - m }

// Scored reports whether cell (x, y) gets a score: a cell with structure,
// or a flat or planar one beside such a cell (the inside of a button or of
// a large letter, which only its neighbours tell from a photo's sky).
func Scored(cells []Cell, cols, rows, x, y int) bool {
	if !cells[y*cols+x].Skip {
		return true
	}
	for yy := max(0, y-1); yy <= min(rows-1, y+1); yy++ {
		for xx := max(0, x-1); xx <= min(cols-1, x+1); xx++ {
			if !cells[yy*cols+xx].Skip {
				return true
			}
		}
	}
	return false
}

// Input adds context from neighbouring cells without rescanning their pixels.
func Input(cells []Cell, cols, rows, x, y int) (v [Inputs]int8) {
	copy(v[:], cells[y*cols+x].F[:])
	indices := [8]int{0, 3, 4, 7, 8, 11, 12, 14}
	var sums [8]int
	n := 0
	for yy := max(0, y-1); yy <= min(rows-1, y+1); yy++ {
		for xx := max(0, x-1); xx <= min(cols-1, x+1); xx++ {
			if xx == x && yy == y {
				continue
			}
			n++
			for k, i := range indices {
				sums[k] += int(cells[yy*cols+xx].F[i])
			}
		}
	}
	for k, s := range sums {
		v[24+k] = int8(s / max(1, n))
	}
	return
}

func cellStatsGo(p *[64]byte) (lo, hi, sum int) {
	lo = 255
	for _, v := range p {
		n := int(v)
		lo = min(lo, n)
		hi = max(hi, n)
		sum += n
	}
	return
}
