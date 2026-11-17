package textmap

import (
	"math/rand"
	"testing"
)

func TestFeaturesMatchReference(t *testing.T) {
	r := rand.New(rand.NewSource(12))
	for trial := 0; trial < 2000; trial++ {
		w, h := 1+r.Intn(29), 1+r.Intn(29)
		s := w + 3
		p := make([]byte, s*h)
		for i := range p {
			p[i] = byte(r.Intn(256))
			if trial%3 == 0 {
				p[i] = byte(100 + r.Intn(9))
			}
		}
		x, y := r.Intn(w), r.Intn(h)
		if a, b := Features(p, s, w, h, x, y), referenceFeatures(p, s, w, h, x, y); a != b {
			t.Fatalf("trial %d: %v != %v", trial, a, b)
		}
	}
}
func referenceFeatures(src []byte, stride, w, h, x0, y0 int) Cell {
	var p [64]int
	lo, hi, sum := 255, 0, 0
	for y := 0; y < 8; y++ {
		row := src[min(h-1, y0+y)*stride:]
		for x := 0; x < 8; x++ {
			v := int(row[min(w-1, x0+x)])
			p[y*8+x] = v
			lo = min(lo, v)
			hi = max(hi, v)
			sum += v
		}
	}
	var c Cell
	r := hi - lo
	c.F[0], c.F[1] = int8(r/2), int8(sum/128)
	if r <= 5 {
		c.Skip = true
		return c
	}
	// Reject a near-planar patch only after checking all its pixels.
	planar := true
	dx, dy := p[7]-p[0], p[56]-p[0]
	for y := 0; y < 8 && planar; y++ {
		v := 7*p[0] + dy*y
		for x := 0; x < 8; x++ {
			if abs(7*p[y*8+x]-v) > 7 {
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
	for y := 0; y < 8; y++ {
		for x := 0; x < 8; x++ {
			i := y*8 + x
			v := p[i]
			sq += (v - lo) * (v - lo)
			hist[min(7, (v-lo)*8/(r+1))]++
			q := y/4*2 + x/4
			qsum[q] += v
			qlo[q] = min(qlo[q], v)
			qhi[q] = max(qhi[q], v)
			if x > 0 {
				d := v - p[i-1]
				gx += abs(d)
				if abs(d) >= thr {
					ex++
				}
				if abs(d) <= 1 {
					equal++
				}
			}
			if y > 0 {
				d := v - p[i-8]
				gy += abs(d)
				if abs(d) >= thr {
					ey++
				}
				if abs(d) <= 1 {
					equal++
				}
			}
			if x > 0 && x < 7 {
				a, b := v-p[i-1], p[i+1]-v
				cx += abs(a - b)
				if a*b < 0 && abs(a)+abs(b) >= thr {
					zx++
				}
			}
			if y > 0 && y < 7 {
				a, b := v-p[i-8], p[i+8]-v
				cy += abs(a - b)
				if a*b < 0 && abs(a)+abs(b) >= thr {
					zy++
				}
			}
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
