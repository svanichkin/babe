package classic

import (
	"bytes"
	"math/rand"
	"testing"
)

// Verify the row/column frontier against a dense error image while traversing
// irregular binary/ternary trees, clipped tiles, and independent bands.
func TestBSM4WPFrontierMatchesDense(t *testing.T) {
	const width, height = 137, 131
	for seed := int64(0); seed < 10; seed++ {
		rng := rand.New(rand.NewSource(seed))
		ch := newBSM3Channel(width, height, 16, 16, nil)
		for _, band := range [][2]int{{0, 64}, {64, 128}, {128, 131}} {
			c := newBSM3Coder(&symCoder{}, ch, band[0], band[1], bsm4Split)
			c.initWPEdges()
			var dense [4][]uint8
			for k := range dense {
				dense[k] = make([]uint8, width*height)
			}
			var walk func(int, int, int, int)
			walk = func(x, y, w, h int) {
				if x >= width || y >= band[1] {
					return
				}
				if (w > 1 || h > 1) && (w*h > 64 || rng.Intn(3) != 0) {
					dir := h > 1 && (w == 1 || rng.Intn(2) == 0)
					dim := w
					if dir {
						dim = h
					}
					if dim >= 4 && rng.Intn(2) == 0 {
						for _, p := range ternaryParts(x, y, w, h, dir) {
							walk(p[0], p[1], p[2], p[3])
						}
					} else if dir {
						walk(x, y, w, h/2)
						walk(x, y+h/2, w, h/2)
					} else {
						walk(x, y, w/2, h)
						walk(x+w/2, y, w/2, h)
					}
					return
				}
				w, h = min(w, width-x), min(h, band[1]-y)
				if c.avail(x, y-1) && c.avail(x-1, y) {
					for k := range dense {
						if c.wpTop[k][x] != dense[k][(y-1)*width+x] || c.wpLeft[k][y-band[0]] != dense[k][y*width+x-1] {
							t.Fatalf("seed %d band %v leaf %d,%d %dx%d: frontier mismatch", seed, band, x, y, w, h)
						}
					}
				}
				var p [4]int
				for k := range p {
					p[k] = rng.Intn(256)
				}
				v, ok := rng.Intn(256), rng.Intn(4) != 0
				c.wpRecord(x, y, w, h, v, p, ok)
				for k := range dense {
					var err uint8
					if ok {
						err = uint8(absInt(v - p[k]))
					}
					for yy := y; yy < y+h; yy++ {
						for xx := x; xx < x+w; xx++ {
							dense[k][yy*width+xx] = err
						}
					}
				}
				fillLeaf(ch, x, y, w, h, 1, byte(v))
			}
			for x := 0; x < width; x += 64 {
				walk(x, band[0], 64, 64)
			}
		}
	}
}

func TestBSM4DecodeBandBufferReuse(t *testing.T) {
	e, d := NewEncoder(), NewDecoder()
	e.SparseCorners, e.LargeGradients, e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true, true, true
	for _, dims := range [][2]int{{1100, 1000}, {33, 17}, {1100, 1000}, {63, 65}} {
		data, err := e.Encode(smoothTestImage(dims[0], dims[1]), 10, false)
		if err != nil {
			t.Fatal(err)
		}
		for i := 0; i < 2; i++ {
			got, err := d.Decode(data, false)
			if err != nil {
				t.Fatal(err)
			}
			want, err := NewDecoder().Decode(data, false)
			if err != nil {
				t.Fatal(err)
			}
			if !bytes.Equal(got.Pix, want.Pix) {
				t.Fatalf("%v pass %d: reused decoder differs", dims, i)
			}
		}
	}
}
