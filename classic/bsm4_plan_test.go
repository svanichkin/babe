package classic

import (
	"bytes"
	"crypto/sha256"
	"encoding/binary"
	"fmt"
	"image"
	"os"
	"testing"
)

func TestBSM4PlanDropsEqualQuantizedChildren(t *testing.T) {
	ch := newBSM3Channel(64, 64, 32, 32, nil)
	c := newBSM3Coder(&symCoder{e: newCtxEncoder(nil)}, ch, 0, 64, bsm4Split)
	c.src = make([]byte, 4096)
	for i := range c.src {
		c.src[i] = byte(84 + (i%3)*3)
	}
	c.smooth = c.src
	c.splitT, c.splitD, c.splitRate = 0.1, 0.1, 0.25
	c.splitPlan = newBSM4Plan()
	c.splitPlan.cur++
	root := c.planSplit(0, 0, 64, 64, 0, 0)
	if root.split || root.level != 96 {
		t.Fatalf("redundant quantized branches remain: %+v", root)
	}
	// A narrow real feature must still produce distinct leaves.
	for i := range c.src {
		c.src[i] = 32
		if i%64 == 31 || i%64 == 32 {
			c.src[i] = 224
		}
	}
	c.splitPlan.cur++
	if root = c.planSplit(0, 0, 64, 64, 0, 0); !root.split {
		t.Fatal("lost narrow high-contrast feature")
	}
}

func TestBSM4EnhancedSplitRoundTripAndReuse(t *testing.T) {
	e, d := NewEncoder(), NewDecoder()
	e.SparseCorners, e.LargeGradients, e.LumaSplit, e.ChromaSplit = true, true, true, true
	for _, dims := range []image.Point{{1, 1}, {1, 97}, {65, 1}, {7, 5}, {63, 65}, {130, 66}, {1100, 1000}} {
		img := smoothTestImage(dims.X, dims.Y)
		for _, q := range []int{0, 10, 50, 99} {
			for _, bw := range []bool{false, true} {
				var serial []byte
				for _, parallel := range []bool{false, true} {
					e.Parallel = parallel
					data, err := e.Encode(img, q, bw)
					if err != nil {
						t.Fatal(err)
					}
					if data[12]&32 == 0 {
						t.Fatal("missing enhanced reconstruction flag")
					}
					if !parallel {
						serial = bytes.Clone(data)
					} else if !bytes.Equal(serial, data) {
						t.Fatalf("%v q%d parallel bitstream mismatch", dims, q)
					}
				}
				d.Parallel = false
				a, err := d.Decode(serial, false)
				if err != nil {
					t.Fatal(err)
				}
				pix := bytes.Clone(a.Pix)
				d.Parallel = true
				b, err := d.Decode(serial, false)
				if err != nil || !bytes.Equal(pix, b.Pix) {
					t.Fatalf("%v q%d parallel decode: %v", dims, q, err)
				}
			}
		}
	}
}

// This fixture was encoded by the unmodified BSM4 split implementation.
func TestBSM4LegacySplitFixture(t *testing.T) {
	data, err := os.ReadFile("testdata/bsm4-split-legacy.babe")
	if err != nil {
		t.Fatal(err)
	}
	d := NewDecoder()
	out, err := d.Decode(data, false)
	if err != nil {
		t.Fatal(err)
	}
	const expected = "7bd01cf5e4eac389f96f4b3ac5385d09b6c2a9c117deaf807e39f86432bdb97f"
	if got := fmt.Sprintf("%x", sha256.Sum256(out.Pix)); got != expected {
		t.Fatalf("legacy pixels changed: %s", got)
	}
}

func TestBSM4RejectsEnhancedFlagWithoutSplit(t *testing.T) {
	e := NewEncoder()
	e.SparseCorners = true
	data, err := e.Encode(smoothTestImage(32, 32), 10, false)
	if err != nil {
		t.Fatal(err)
	}
	data = bytes.Clone(data)
	data[12] |= 32
	binary.BigEndian.PutUint32(data[20:], bsm3Checksum(data))
	if _, err := NewDecoder().Decode(data, false); err == nil {
		t.Fatal("accepted enhanced flag without a split channel")
	}
}

func TestBSM4EnhancedSplitDoesNotChangeLossless(t *testing.T) {
	img := smoothTestImage(33, 17)
	e := NewEncoder()
	e.SparseCorners, e.LargeGradients, e.LumaSplit, e.ChromaSplit = true, true, true, true
	modern, err := e.Encode(img, 100, false)
	if err != nil {
		t.Fatal(err)
	}
	modern = bytes.Clone(modern)
	e.LegacySplit = true
	legacy, err := e.Encode(img, 100, false)
	if err != nil || !bytes.Equal(modern, legacy) {
		t.Fatalf("lossless bitstream changed: %v", err)
	}
	out, err := NewDecoder().Decode(modern, false)
	if err != nil || !bytes.Equal(out.Pix, img.Pix) {
		t.Fatalf("lossless pixels changed: %v", err)
	}
}
