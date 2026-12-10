package babe

import (
	"bytes"
	"encoding/binary"
	"image"
	"testing"
)

func TestBSPPlanDropsEqualQuantizedChildren(t *testing.T) {
	ch := newBSPChannel(64, 64, 32, 32, nil)
	c := newBSPCoder(&symCoder{e: newCtxEncoder(nil)}, ch, 0, 64)
	c.src = make([]byte, 4096)
	for i := range c.src {
		c.src[i] = byte(84 + (i%3)*3)
	}
	c.smooth = c.src
	c.splitT, c.splitD, c.splitRate = 0.1, 0.1, 0.25
	c.splitPlan = newBSPPlan()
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

func TestBSPEnhancedSplitRoundTripAndReuse(t *testing.T) {
	e, d := NewEncoder(), NewDecoder()
	e.Mode = ModeSplit
	for _, dims := range []image.Point{{1, 1}, {1, 97}, {65, 1}, {7, 5}, {63, 65}, {130, 66}, {1100, 1000}} {
		img := splitTestImage(dims.X, dims.Y)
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

// Luma is always an error-split tree (bit 3); the retired quadtrees (bits 1
// and 2) and split chroma apart from the joint tree are refused.
func TestBSPRejectsRetiredFlags(t *testing.T) {
	e := NewEncoder()
	e.Mode = ModeSplit
	data, err := e.Encode(splitTestImage(32, 32), 10, false)
	if err != nil {
		t.Fatal(err)
	}
	for _, set := range []struct{ and, or byte }{{^byte(8), 0}, {0xff, 2}, {0xff, 4}, {^byte(64), 0}} {
		bad := bytes.Clone(data)
		bad[12] = bad[12]&set.and | set.or
		binary.BigEndian.PutUint32(bad[20:], bspChecksum(bad))
		if _, err := NewDecoder().Decode(bad, false); err == nil {
			t.Fatalf("flags %#x accepted", bad[12])
		}
	}
}

func TestBSPEnhancedSplitDoesNotChangeLossless(t *testing.T) {
	img := splitTestImage(33, 17)
	e := NewEncoder()
	e.Mode = ModeSplit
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
