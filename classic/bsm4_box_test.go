package classic

import (
	"math/rand"
	"testing"
)

func TestBoxSmooth3Exact(t *testing.T) {
	rng := rand.New(rand.NewSource(1))
	for _, d := range [][2]int{{1, 1}, {1, 7}, {7, 1}, {2, 2}, {13, 9}, {64, 65}, {320, 320}} {
		w, h := d[0], d[1]
		p := make([]byte, w*h)
		for i := range p {
			p[i] = byte(rng.Intn(256))
		}
		for _, r := range []int{1, 2} {
			bsm4SplitSmoothRadius = r
			got := make([]byte, w*h)
			boxSmooth3(p, w, h, got)
			par := make([]byte, w*h)
			for bands := 2; bands <= 5; bands++ {
				for b := 0; b < bands; b++ {
					boxSmoothRows(p, w, h, par, b*h/bands, (b+1)*h/bands)
				}
				if string(par) != string(got) {
					t.Fatalf("%dx%d r%d: %d bands differ", w, h, r, bands)
				}
			}
			for y := 0; y < h; y++ {
				for x := 0; x < w; x++ {
					sum, n := 0, 0
					for yy := max(0, y-r); yy <= min(h-1, y+r); yy++ {
						for xx := max(0, x-r); xx <= min(w-1, x+r); xx++ {
							sum += int(p[yy*w+xx])
							n++
						}
					}
					if want := byte((sum + n/2) / n); got[y*w+x] != want {
						t.Fatalf("%dx%d r%d at %d,%d: %d want %d", w, h, r, x, y, got[y*w+x], want)
					}
				}
			}
		}
	}
	bsm4SplitSmoothRadius = 1
}
