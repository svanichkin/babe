package classic

import (
	"bytes"
	"image"
	"image/color"
	"testing"
)

func TestTextNNRoutingAndRGBPreservation(t *testing.T) {
	e := NewEncoder()
	e.SparseCorners, e.LargeGradients, e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true, true, true
	e.BTCLeaves, e.BTCFine, e.Fast, e.TextNN, e.FilmGrain = true, true, true, true, true
	d := NewDecoder()
	for _, sz := range []image.Point{{128, 64}, {131, 67}, {64, 64}} {
		im := image.NewRGBA(image.Rect(0, 0, sz.X, sz.Y))
		for y := 0; y < sz.Y; y++ {
			for x := 0; x < sz.X; x++ {
				c := color.RGBA{235, 230, 225, 255}
				if x%8 >= 2 && x%8 <= 4 && y%16 >= 3 && y%16 <= 12 {
					c = color.RGBA{25, 40, 65, 255}
				}
				im.SetRGBA(x, y, c)
			}
		}
		var ref []byte
		for _, parallel := range []bool{false, true} {
			e.Parallel = parallel
			b, err := e.Encode(im, 20, false)
			if err != nil {
				t.Fatal(err)
			}
			if !parallel {
				ref = bytes.Clone(b)
			} else if !bytes.Equal(ref, b) {
				t.Fatal("parallel stream differs")
			}
			out, err := d.Decode(b, false)
			if err != nil {
				t.Fatal(err)
			}
			masks, err := e.neuralTextCells(e.yPlane, sz.X, sz.Y)
			if err != nil {
				t.Fatal(err)
			}
			n := 0
			tw := (sz.X + 63) / 64
			for cy := 0; cy < sz.Y/8; cy++ {
				for cx := 0; cx < sz.X/8; cx++ {
					if masks[(cy/8)*tw+cx/8]>>uint((cy%8)*8+cx%8)&1 == 0 {
						continue
					}
					n++
					for y := cy * 8; y < cy*8+8; y++ {
						for x := cx * 8; x < cx*8+8; x++ {
							if out.RGBAAt(x, y) != im.RGBAAt(x, y) {
								t.Fatalf("selected RGB changed at %d,%d", x, y)
							}
						}
					}
				}
			}
			if n == 0 {
				t.Fatal("fixture selected no text cells")
			}
		}
	}
	// Turning the experiment off on a reused encoder must restore baseline behaviour.
	e.TextNN = false
	im := smoothTestImage(64, 64)
	a, err := e.Encode(im, 20, false)
	if err != nil {
		t.Fatal(err)
	}
	a = bytes.Clone(a)
	fresh := NewEncoder()
	fresh.SparseCorners, fresh.LargeGradients, fresh.LumaSplit, fresh.ChromaSplit, fresh.JointSplit = true, true, true, true, true
	fresh.BTCLeaves, fresh.BTCFine, fresh.Fast, fresh.FilmGrain = true, true, true, true
	b, err := fresh.Encode(im, 20, false)
	if err != nil || !bytes.Equal(a, b) {
		t.Fatalf("disabled path changed: %v", err)
	}
}

func TestTextNNThresholdMonotonic(t *testing.T) {
	e := NewEncoder()
	w, h := 96, 96
	plane := make([]byte, w*h)
	for i := range plane {
		plane[i] = byte((i*79 + (i/w)*31) & 255)
	}
	var previous []uint64
	for _, threshold := range []int{1, 128, 160, 192, 224, 255} {
		e.TextNNThreshold = threshold
		m, err := e.neuralTextCells(plane, w, h)
		if err != nil {
			t.Fatal(err)
		}
		if previous != nil {
			for i := range m {
				if m[i]&^previous[i] != 0 {
					t.Fatalf("threshold %d added cells", threshold)
				}
			}
		}
		previous = m
	}
	e.TextNNThreshold = 0
	a, err := e.neuralTextCells(plane, w, h)
	if err != nil {
		t.Fatal(err)
	}
	e.TextNNThreshold = 160
	b, err := e.neuralTextCells(plane, w, h)
	if err != nil {
		t.Fatal(err)
	}
	for i := range a {
		if a[i] != b[i] {
			t.Fatal("default threshold differs from 160")
		}
	}
}
