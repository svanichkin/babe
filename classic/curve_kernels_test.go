package classic

import (
	"math/rand"
	"slices"
	"testing"
)

func TestCurveDiffusionExact(t *testing.T) {
	rng := rand.New(rand.NewSource(302))
	for _, w := range []int{3, 4, 5, 9, 32, 321} {
		const h = 17
		for _, channels := range []int{1, 3} {
			c := make([]int32, 4*w*h)
			for i := range c {
				if i%4 != 3 {
					c[i] = int32(rng.Intn(2*255*256+1) - 255*256)
				}
			}
			want := slices.Clone(c)
			for pass := range 120 {
				var runs []crvRun
				for y := 1; y < h-1; y++ {
					x := 1 + (y+1+pass)&1
					if x < w-1 {
						runs = append(runs, crvRun{int32(y), int32(x), int32((w - x) / 2)})
					}
				}
				crvDiffuseGo(want, runs, w, channels)
				crvDiffuse(c, runs, w, channels)
				if !slices.Equal(c, want) {
					t.Fatalf("w=%d channels=%d pass=%d", w, channels, pass)
				}
			}
		}
	}
}
