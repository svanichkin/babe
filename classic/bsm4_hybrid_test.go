package classic

import (
	"bytes"
	"math/rand"
	"testing"
)

// Compare the packed layout with the previous streams, using exactly the
// same cells and quantization. Include partial edge tiles and multiple groups.
func TestHybridCompactPreservesPixels(t *testing.T) {
	rng := rand.New(rand.NewSource(41))
	for _, dims := range [][2]int{{8, 8}, {137, 131}, {1024, 1080}} {
		w, h := dims[0], dims[1]
		tx := (w + 63) / 64
		masks := make([]uint64, tx*((h+63)/64))
		for y := 0; y+8 <= h; y += 8 {
			for x := 0; x+8 <= w; x += 8 {
				if rng.Intn(5) != 0 {
					masks[y/64*tx+x/64] |= 1 << uint(y%64/8*8+x%64/8)
				}
			}
		}
		planes := make([][]byte, 3)
		for k := range planes {
			planes[k] = make([]byte, w*h)
			rng.Read(planes[k])
		}
		qs := []int{0, 10, 21, 50, 55, 90, 99}
		if w > 200 {
			qs = []int{50}
		}
		for _, q := range qs {
			for _, half := range []bool{false, true} {
				for _, flat := range []bool{false, true} {
					recs := func() [][]byte { return [][]byte{make([]byte, w*h), make([]byte, w*h), make([]byte, w*h)} }
					old, modern := recs(), recs()
					legacy := encodeHybridLayer(masks, planes, old, w, h, q, 0, half, flat, false, false, [2]int{}, false)
					data := encodeHybridLayer(masks, planes, modern, w, h, q, 0, half, flat, true, false, [2]int{}, true)
					for k := range old {
						if !bytes.Equal(old[k], modern[k]) {
							t.Fatalf("%v q%d half%v flat%v plane%d: encoder pixels changed", dims, q, half, flat, k)
						}
					}
					original := bytes.Clone(data)
					for _, stream := range [][]byte{legacy, data} {
						for _, parallel := range []bool{false, true} {
							decoded := recs()
							got, err := decodeHybridLayer(stream, decoded, w, h, parallel)
							if err != nil {
								t.Fatalf("%v q%d: %v", dims, q, err)
							}
							for i := range masks {
								if masks[i] != got[i] {
									t.Fatal("cell map changed")
								}
							}
							for k := range old {
								if !bytes.Equal(old[k], decoded[k]) {
									t.Fatalf("%v q%d half%v flat%v plane%d: decoder pixels changed", dims, q, half, flat, k)
								}
							}
						}
					}
					if !bytes.Equal(data, original) {
						t.Fatal("decoder modified its input")
					}
				}
			}
		}
	}
}

func TestHybridCellRelation(t *testing.T) {
	rng := rand.New(rand.NewSource(9))
	for sample := 0; sample < 30; sample++ {
		c := bsm3Coder{tileX: 64, tileY: 128, noisyCells: rng.Uint64()}
		for w := 1; w <= 64; w *= 2 {
			for h := 1; h <= 64; h *= 2 {
				for y := 0; y+h <= 64; y += max(1, h/2) {
					for x := 0; x+w <= 64; x += max(1, w/2) {
						any := false
						for j := y / 8; j <= (y+h-1)/8; j++ {
							for i := x / 8; i <= (x+w-1)/8; i++ {
								any = any || c.noisyCells>>uint(j*8+i)&1 != 0
							}
						}
						want := cellNone
						if any {
							want = cellCovers
							if x%8 != 0 || y%8 != 0 || w%8 != 0 || h%8 != 0 {
								want = cellPartial
							} else if w == 8 && h == 8 {
								want = cellExact
							}
						}
						if got := c.cellRel(x+64, y+128, w, h); got != want {
							t.Fatalf("%d,%d %dx%d got%d want%d", x, y, w, h, got, want)
						}
					}
				}
			}
		}
	}
}

func TestHybridTruncatedLayer(t *testing.T) {
	const w, h = 16, 16
	src := make([]byte, w*h)
	rand.New(rand.NewSource(3)).Read(src)
	masks := []uint64{3 | 3<<8}
	data := encodeHybridLayer(masks, [][]byte{src, src, src}, [][]byte{make([]byte, w*h), make([]byte, w*h), make([]byte, w*h)}, w, h, 50, 0, true, true, true, false, [2]int{}, false)
	for n := 0; n < len(data); n++ {
		if _, err := decodeHybridLayer(data[:n], [][]byte{make([]byte, w*h), make([]byte, w*h), make([]byte, w*h)}, w, h, false); err == nil {
			t.Fatalf("accepted %d of %d bytes", n, len(data))
		}
	}
}
