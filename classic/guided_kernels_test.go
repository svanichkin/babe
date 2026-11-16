package classic

import (
	"fmt"
	"math"
	"math/rand"
	"testing"
)

func TestGuidedBoxKernelsExact(t *testing.T) {
	rng := rand.New(rand.NewSource(821))
	for _, w := range []int{1, 2, 3, 4, 5, 7, 8, 9, 11, 12, 15, 16, 17, 31, 32, 33, 63, 64, 65, 5152} {
		for _, r := range []int{1, 3, 4} {
			for offset := 0; offset < 4; offset++ {
				ints := make([]int32, w+2*r+offset)[offset:]
				floats := make([]float32, len(ints)+offset)[offset:]
				for i := range ints {
					ints[i] = int32(rng.Intn(65026) - 32512)
					floats[i] = float32(rng.NormFloat64() * 100)
				}
				wi, gi := make([]int32, w), make([]int32, w+2)
				wf, gf := make([]float32, w), make([]float32, w+2)
				gi[0], gi[w+1] = 12345, 67890
				gf[0], gf[w+1] = 12345, 67890
				boxSumI32Go(ints, wi, w, r, 0)
				boxSumI32(ints, gi[1:w+1], w, r)
				boxSumF32Go(floats, wf, w, r, 0)
				boxSumF32(floats, gf[1:w+1], w, r)
				for x := 0; x < w; x++ {
					if wi[x] != gi[x+1] {
						t.Fatalf("w%d r%d offset%d x%d: integer mismatch", w, r, offset, x)
					}
					if math.Float32bits(wf[x]) != math.Float32bits(gf[x+1]) {
						t.Fatalf("w%d r%d offset%d x%d: float mismatch %g != %g", w, r, offset, x, wf[x], gf[x+1])
					}
				}
				if gi[0] != 12345 || gi[w+1] != 67890 || gf[0] != 12345 || gf[w+1] != 67890 {
					t.Fatal("output overrun")
				}
			}
		}
	}
}

func BenchmarkGuidedBoxKernels(b *testing.B) {
	for _, w := range []int{64, 5152} {
		b.Run(fmt.Sprintf("i32/%d", w), func(b *testing.B) {
			src, dst := make([]int32, w+6), make([]int32, w)
			for i := range src {
				src[i] = int32(i % 65026)
			}
			b.SetBytes(int64(w * 4))
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				boxSumI32(src, dst, w, 3)
			}
		})
		b.Run(fmt.Sprintf("f32/%d", w), func(b *testing.B) {
			src, dst := make([]float32, w+6), make([]float32, w)
			for i := range src {
				src[i] = float32(i%128) / 3
			}
			b.SetBytes(int64(w * 4))
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				boxSumF32(src, dst, w, 3)
			}
		})
	}
}

func BenchmarkGuidedFitKernel(b *testing.B) {
	const w = 5152
	acc, add, sub := make([]int32, 6*w), make([]int32, 6*w), make([]int32, 6*w)
	inv, ab := make([]float32, w), make([]float32, 4*w)
	for x := 0; x < w; x++ {
		inv[x] = 1.0 / 7
		acc[x] = 128 * 49
		acc[w+x] = (128*128 + 256) * 49
		acc[2*w+x] = 110 * 49
		acc[3*w+x] = 145 * 49
		acc[4*w+x] = 128 * 110 * 49
		acc[5*w+x] = 128 * 145 * 49
	}
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		guidedFitRow(acc, add, sub, inv, 1.0/7, ab, w)
	}
}

func TestGuidedFitKernelExact(t *testing.T) {
	rng := rand.New(rand.NewSource(46))
	for _, w := range []int{0, 1, 3, 4, 5, 7, 8, 9, 16, 31, 64, 65, 5152} {
		acc, add, sub := make([]int32, 6*w), make([]int32, 6*w), make([]int32, 6*w)
		inv := make([]float32, w)
		for x := 0; x < w; x++ {
			cols := 4 + x%4
			inv[x] = 1 / float32(cols)
			n := cols * 7
			for i := 0; i < n+7; i++ {
				y, cb, cr := int32(rng.Intn(256)), int32(rng.Intn(256)), int32(rng.Intn(256))
				v := [6]int32{y, y * y, cb, cr, y * cb, y * cr}
				for k, z := range v {
					if i < n {
						acc[k*w+x] += z
					} else {
						add[k*w+x] += z
					}
					if i < 7 {
						sub[k*w+x] += z
					}
				}
			}
		}
		wantAcc := append([]int32(nil), acc...)
		want, got := make([]float32, 4*w), make([]float32, 4*w)
		guidedFitRowGo(wantAcc, add, sub, inv, 1.0/7, want, w, 0)
		guidedFitRow(acc, add, sub, inv, 1.0/7, got, w)
		for i := range want {
			if math.Float32bits(want[i]) != math.Float32bits(got[i]) {
				t.Fatalf("w%d i%d: fit %g != %g", w, i, want[i], got[i])
			}
		}
		for i := range acc {
			if acc[i] != wantAcc[i] {
				t.Fatalf("w%d i%d: sums differ", w, i)
			}
		}
	}
}
