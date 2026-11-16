package classic

import (
	"bytes"
	"testing"
)

func TestBSM4KeptPlanMatchesDirectCoding(t *testing.T) {
	old := bsm4ParallelPlan
	defer func() { bsm4ParallelPlan = old }()
	// Keep the large case within one tile row: automatic band selection
	// belongs to the kept-plan path only. Different band boundaries reset
	// entropy models and predictors, so their streams need not match.
	for _, dims := range [][2]int{{7, 5}, {63, 65}, {130, 66}, {320, 63}} {
		img := smoothTestImage(dims[0], dims[1])
		for _, q := range []int{0, 50, 85} {
			var direct []byte
			for _, kept := range []bool{false, true} {
				bsm4ParallelPlan = kept
				e := NewEncoder()
				e.SparseCorners, e.LargeGradients, e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true, true, true
				data, err := e.Encode(img, q, false)
				if err != nil {
					t.Fatal(err)
				}
				if !kept {
					direct = bytes.Clone(data)
				} else if !bytes.Equal(direct, data) {
					t.Fatalf("%v q%d: kept plan differs from direct coding (bands %d / %d)", dims, q, direct[19], data[19])
				}
			}
		}
	}
}

// Compare every searchable rectangle with direct pixel sums, including
// shifted rectangles and tiles clipped on either edge of the image.
func TestBSM4RectStatsMatchPixels(t *testing.T) {
	for _, dims := range [][2]int{{64, 64}, {63, 49}, {17, 1}, {1, 17}} {
		w, h := dims[0], dims[1]
		c := newBSM3Coder(&symCoder{}, newBSM3Channel(w, h, 16, 16, nil), 0, h, bsm4Split)
		c.src, c.smooth = make([]byte, w*h), make([]byte, w*h)
		for i := range c.src {
			c.src[i], c.smooth[i] = byte(i*73+i/11), byte(i*19+i/7)
		}
		c.buildRectStats(0, 0)
		for a := 0; a < 7; a++ {
			for b := 0; b < 7; b++ {
				bw, bh := 64>>a, 64>>b
				for iy := 0; iy < bsm4RectPos[b]; iy++ {
					for ix := 0; ix < bsm4RectPos[a]; ix++ {
						x, y := ix*max(1, bw/2), iy*max(1, bh/2)
						id := rectID(0, 0, x, y, bw, bh)
						got := c.rectStats(0, id, x, y, bw, bh, min(bw, w-x), min(bh, h-y))
						want := splitStats{lo: 255}
						for py := y; py < min(y+bh, h); py++ {
							for px := x; px < min(x+bw, w); px++ {
								i := py*w + px
								want.add(c.src[i], c.smooth[i], c.src[i])
							}
						}
						if got != want {
							t.Fatalf("image %v rect (%d,%d %dx%d): got %+v want %+v", dims, x, y, bw, bh, got, want)
						}
					}
				}
			}
		}
		c.releasePlan()
	}
}

func TestBSM4SplitDirectionsPreserveOrder(t *testing.T) {
	oldSquare, oldAll, oldAspect := bsm4SplitDir, bsm4SplitDirAll, bsm4MaxAspect
	defer func() { bsm4SplitDir, bsm4SplitDirAll, bsm4MaxAspect = oldSquare, oldAll, oldAspect }()
	for _, square := range []bool{false, true} {
		for _, all := range []bool{false, true} {
			for _, aspect := range []int{0, 1, 4, 8} {
				bsm4SplitDir, bsm4SplitDirAll, bsm4MaxAspect = square, all, aspect
				for w := 1; w <= 64; w *= 2 {
					for h := 1; h <= 64; h *= 2 {
						want := []bool{w < h}
						if square && w == h || all && w > 1 && h > 1 {
							var candidates []bool
							for _, dir := range []bool{false, true} {
								cw, ch := w/2, h
								if dir {
									cw, ch = w, h/2
								}
								if aspect == 0 || max(cw, ch) <= aspect*min(cw, ch) {
									candidates = append(candidates, dir)
								}
							}
							if len(candidates) > 0 {
								want = candidates
							}
						}
						got := splitDirs(w, h)
						if len(got) != len(want) {
							t.Fatalf("%dx%d: %v != %v", w, h, got, want)
						}
						for i := range want {
							if got[i] != want[i] {
								t.Fatalf("%dx%d: %v != %v", w, h, got, want)
							}
						}
					}
				}
			}
		}
	}
}
