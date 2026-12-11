package babe

import (
	"bytes"
	"math/rand"
	"testing"
)

// The layer decodes to the encoder's pixels and cells, serial or parallel,
// with partial edge tiles and several groups.
func TestHybridLayerRoundTrip(t *testing.T) {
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
		recs := func() [][]byte { return [][]byte{make([]byte, w*h), make([]byte, w*h), make([]byte, w*h)} }
		for _, q := range qs {
			enc := recs()
			data := encodeHybridLayer(masks, planes, enc, w, h, q, true)
			original := bytes.Clone(data)
			for _, parallel := range []bool{false, true} {
				decoded := recs()
				got, err := decodeHybridLayer(data, decoded, w, h, parallel)
				if err != nil {
					t.Fatalf("%v q%d: %v", dims, q, err)
				}
				for i := range masks {
					if masks[i] != got[i] {
						t.Fatal("cell map changed")
					}
				}
				for k := range enc {
					if !bytes.Equal(enc[k], decoded[k]) {
						t.Fatalf("%v q%d plane%d: decoder pixels differ", dims, q, k)
					}
				}
			}
			if !bytes.Equal(data, original) {
				t.Fatal("decoder modified its input")
			}
		}
	}
}

func TestHybridCellRelation(t *testing.T) {
	rng := rand.New(rand.NewSource(9))
	for sample := 0; sample < 30; sample++ {
		c := bspCoder{tileX: 64, tileY: 128, noisyCells: rng.Uint64()}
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
	data := encodeHybridLayer(masks, [][]byte{src, src, src}, [][]byte{make([]byte, w*h), make([]byte, w*h), make([]byte, w*h)}, w, h, 50, false)
	for n := 0; n < len(data); n++ {
		if _, err := decodeHybridLayer(data[:n], [][]byte{make([]byte, w*h), make([]byte, w*h), make([]byte, w*h)}, w, h, false); err == nil {
			t.Fatalf("accepted %d of %d bytes", n, len(data))
		}
	}
}
