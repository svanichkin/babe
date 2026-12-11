package babe

import "testing"

// Compare every searchable rectangle with direct pixel sums, including
// shifted rectangles and tiles clipped on either edge of the image.
func TestBSPRectStatsMatchPixels(t *testing.T) {
	for _, dims := range [][2]int{{64, 64}, {63, 49}, {17, 1}, {1, 17}} {
		w, h := dims[0], dims[1]
		c := newBSPCoder(&symCoder{}, newBSPChannel(w, h, 16, 16, nil), 0, h)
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
