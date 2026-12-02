package babe

import "testing"

func TestBSPKeptPlanAndDirectCodingDecode(t *testing.T) {
	old := bspParallelPlan
	defer func() { bspParallelPlan = old }()
	// Keep the large case within one tile row: automatic band selection
	// belongs to the kept-plan path only. Different band boundaries reset
	// entropy models and predictors, so their streams need not match.
	for _, dims := range [][2]int{{7, 5}, {63, 65}, {130, 66}, {320, 63}} {
		img := splitTestImage(dims[0], dims[1])
		for _, q := range []int{0, 50, 85} {
			for _, kept := range []bool{false, true} {
				bspParallelPlan = kept
				e := NewEncoder()
				e.Mode = ModeSplit
				e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
				data, err := e.Encode(img, q, false)
				if err != nil {
					t.Fatal(err)
				}
				// The kept plan's path has the planner's later choices (the
				// leaves' siblings, the copies), the direct one not: their
				// streams differ, each must decode.
				im, err := NewDecoder().Decode(data, false)
				if err != nil || im.Rect.Dx() != dims[0] || im.Rect.Dy() != dims[1] {
					t.Fatalf("%v q%d kept=%v: %v", dims, q, kept, err)
				}
			}
		}
	}
}

// Compare every searchable rectangle with direct pixel sums, including
// shifted rectangles and tiles clipped on either edge of the image.
func TestBSPRectStatsMatchPixels(t *testing.T) {
	for _, dims := range [][2]int{{64, 64}, {63, 49}, {17, 1}, {1, 17}} {
		w, h := dims[0], dims[1]
		c := newBSPCoder(&symCoder{}, newBSPChannel(w, h, 16, 16, nil), 0, h, bspSplit)
		c.src, c.smooth = make([]byte, w*h), make([]byte, w*h)
		for i := range c.src {
			c.src[i], c.smooth[i] = byte(i*73+i/11), byte(i*19+i/7)
		}
		c.buildRectStats(0, 0)
		for a := 0; a < 7; a++ {
			for b := 0; b < 7; b++ {
				bw, bh := 64>>a, 64>>b
				for iy := 0; iy < bspRectPos[b]; iy++ {
					for ix := 0; ix < bspRectPos[a]; ix++ {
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

func TestBSPSplitDirectionsPreserveOrder(t *testing.T) {
	oldSquare, oldAll, oldAspect := bspSplitDir, bspSplitDirAll, bspMaxAspect
	defer func() { bspSplitDir, bspSplitDirAll, bspMaxAspect = oldSquare, oldAll, oldAspect }()
	for _, square := range []bool{false, true} {
		for _, all := range []bool{false, true} {
			for _, aspect := range []int{0, 1, 4, 8} {
				bspSplitDir, bspSplitDirAll, bspMaxAspect = square, all, aspect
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
