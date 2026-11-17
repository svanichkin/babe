package classic

import (
	"bytes"
	"math/rand"
	"sync/atomic"
	"testing"
)

func TestBTCGeometryAgainstBilinear(t *testing.T) {
	rng := rand.New(rand.NewSource(71))
	for _, w := range []int{1, 2, 3, 4, 7, 8, 13, 16, 31, 32, 63, 64} {
		for _, h := range []int{1, 2, 3, 7, 8, 16, 31, 64} {
			for k := 0; k <= 6; k++ {
				gx, gy, ok := btcGrid(w, h, k)
				if !ok {
					continue
				}
				var mask texMask
				for i := 0; i < gx*gy; i++ {
					if rng.Intn(2) != 0 {
						mask.set(i)
					}
				}
				var ax btcAxes
				ax.init(w, h, k, &mask)
				S := 2 << k
				at := func(x, y int) int { return int(mask.get(min(gy-1, y)*gx + min(gx-1, x))) }
				sum := 0
				for y := 0; y < h; y++ {
					r0, r1, f := ax.pixelRow(y)
					v := max(0, 2*y+1-S/2)
					j, fy := v/S, v%S
					for x := 0; x < w; x++ {
						u := max(0, 2*x+1-S/2)
						i, fx := u/S, u%S
						want := (S-fy)*((S-fx)*at(i, j)+fx*at(i+1, j)) + fy*((S-fx)*at(i, j+1)+fx*at(i+1, j+1))
						if got := int((int32(S)-f)*r0[x] + f*r1[x]); got != want {
							t.Fatalf("%dx%d k%d at %d,%d: %d != %d", w, h, k, x, y, got, want)
						}
						sum += want
					}
				}
				if ax.sum() != sum {
					t.Fatalf("%dx%d k%d: mean differs", w, h, k)
				}
			}
		}
	}
}

func TestCurvePipelineReuse(t *testing.T) {
	makeEncoder := func(parallel bool) *Encoder {
		e := NewEncoder()
		e.Parallel = parallel
		e.SparseCorners, e.LargeGradients = true, true
		e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
		e.BTCLeaves, e.BTCFine, e.Fast, e.FilmGrain = true, true, true, true
		e.MinSide, e.Curves, e.CurveMin, e.CurveCalm, e.CurveBudget = 4, 4, 8, 60, 100
		return e
	}
	parallel := makeEncoder(true)
	d := NewDecoder()
	for i, w := range []int{64, 130, 63, 192, 64} {
		serial := makeEncoder(false)
		serial.CurveLuma, parallel.CurveLuma = i%2 != 0, i%2 != 0
		serial.CurveLost, parallel.CurveLost = 0, 0
		if i == 3 {
			serial.CurveLost, parallel.CurveLost = 2, 2
		}
		img := smoothTestImage(w, w/2+7)
		for _, bw := range []bool{false, true} {
			want, err := serial.Encode(img, 20, bw)
			if err != nil {
				t.Fatal(err)
			}
			want = bytes.Clone(want)
			got, err := parallel.Encode(img, 20, bw)
			if err != nil {
				t.Fatal(err)
			}
			if !bytes.Equal(want, got) {
				t.Fatalf("w%d bw%v: search or reused base changed stream", w, bw)
			}
			d.Parallel = false
			a, err := d.Decode(want, false)
			if err != nil {
				t.Fatal(err)
			}
			pixels := bytes.Clone(a.Pix)
			d.Parallel = true
			b, err := d.Decode(got, false)
			if err != nil {
				t.Fatal(err)
			}
			if !bytes.Equal(pixels, b.Pix) {
				t.Fatalf("w%d bw%v: parallel pixels differ", w, bw)
			}
		}
	}
}

func TestRunParallelVisitsEachTaskOnce(t *testing.T) {
	for _, n := range []int{0, 1, 2, 7, 8, 9, 129} {
		for _, parallel := range []bool{false, true} {
			counts := make([]atomic.Int32, n)
			runParallel(n, parallel, func(i int) { counts[i].Add(1) })
			for i := range counts {
				if counts[i].Load() != 1 {
					t.Fatalf("n%d parallel%v task%d", n, parallel, i)
				}
			}
		}
	}
}
