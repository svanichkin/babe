package classic

import (
	"bytes"
	"image"
	"testing"
)

// The decoder must rebuild exactly the encoder's reconstruction.
func TestBSM3RoundTrip(t *testing.T) {
	for _, v3 := range []bool{false, true} {
		testBSMRoundTrip(t, v3, false, false)
	}
	testBSMRoundTrip(t, false, true, false)
	testBSMRoundTrip(t, false, false, true)
	split = true
	defer func() { split = false }()
	testBSMRoundTrip(t, false, false, false)
	splitColor = true
	defer func() { splitColor = false }()
	testBSMRoundTrip(t, false, false, false)
}

var splitColor bool // test toggle for error-split chroma

var split bool // test toggle for error-split luma

func testBSMRoundTrip(t *testing.T, v3, glyphs, layers bool) {
	for _, dims := range []image.Point{{1, 1}, {7, 5}, {33, 17}, {64, 64}, {130, 66}, {301, 203}, {1100, 1000}} {
		if b := bsm3Bands(dims.X, dims.Y); dims.X == 1100 && b < 2 {
			t.Fatalf("expected several bands, got %d", b)
		}
		img := smoothTestImage(dims.X, dims.Y)
		for _, q := range []int{0, 10, 30, 60, 90, 99} {
			for _, bw := range []bool{false, true} {
				e := NewEncoder()
				e.SparseCorners, e.LargeGradients, e.BSM3, e.LumaGlyphsOnly, e.LumaLayers, e.LumaSplit = true, true, v3, glyphs, layers, split
				e.ChromaSplit = splitColor
				data, err := e.Encode(img, q, bw)
				if err != nil {
					t.Fatalf("%v q%d bw=%v: %v", dims, q, bw, err)
				}
				if want := map[bool]string{false: bsm4Magic, true: bsm3Magic}[v3]; string(data[:4]) != want {
					t.Fatalf("%v q%d: got %q, want %q", dims, q, data[:4], want)
				}
				var chans [4]*bsm3Channel
				_, _, color, err := unpackBSM3(data, &chans, true)
				if err != nil {
					t.Fatalf("%v q%d bw=%v: %v", dims, q, bw, err)
				}
				if color == bw {
					t.Fatalf("%v q%d: colour flag", dims, q)
				}
				for c, ch := range e.bsm3Rec {
					if !bytes.Equal(ch.rec[:dims.X*dims.Y], chans[c].rec[:dims.X*dims.Y]) {
						t.Fatalf("%v q%d bw=%v: channel %d differs", dims, q, bw, c)
					}
				}
				d := NewDecoder()
				if _, err := d.Decode(data, false); err != nil {
					t.Fatal(err)
				}
			}
		}
	}
}

func TestBSM3RejectsDamage(t *testing.T) {
	img := smoothTestImage(130, 66)
	e := NewEncoder()
	e.SparseCorners, e.LargeGradients = true, true
	data, err := e.Encode(img, 20, false)
	if err != nil {
		t.Fatal(err)
	}
	for i := 0; i < len(data); i++ {
		bad := append([]byte(nil), data...)
		bad[i] ^= 0x10
		if _, err := NewDecoder().Decode(bad, false); err == nil {
			t.Fatalf("accepted damage at byte %d", i)
		}
	}
	for n := 0; n < len(data); n += 7 {
		if _, err := NewDecoder().Decode(data[:n], false); err == nil {
			t.Fatalf("accepted truncation to %d bytes", n)
		}
	}
}

// Diagonal edges at 45 degrees put sample points exactly on candidate lines,
// where swapping a line's points does not simply invert its mask.
func TestBSM3DiagonalEdges(t *testing.T) {
	const w, h = 256, 192
	img := image.NewRGBA(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			v := uint8(40)
			if (x+y)%37 < 18 || (x-y+512)%53 < 9 {
				v = 210
			}
			o := y*img.Stride + x*4
			img.Pix[o], img.Pix[o+1], img.Pix[o+2], img.Pix[o+3] = v, v/2+20, 255-v, 255
		}
	}
	for q := 0; q <= 99; q += 7 {
		e := NewEncoder()
		e.SparseCorners, e.LargeGradients = true, true
		data, err := e.Encode(img, q, false)
		if err != nil {
			t.Fatalf("q%d: %v", q, err)
		}
		if _, err := NewDecoder().Decode(data, false); err != nil {
			t.Fatalf("q%d: %v", q, err)
		}
	}
}

func TestBSM4JointSplitRoundTrip(t *testing.T) {
	e, d := NewEncoder(), NewDecoder()
	e.SparseCorners, e.LargeGradients, e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true, true, true
	for _, dims := range []image.Point{{1, 1}, {7, 5}, {63, 65}, {130, 66}, {300, 260}} {
		img := smoothTestImage(dims.X, dims.Y)
		for _, q := range []int{0, 20, 70} {
			var serial []byte
			for _, parallel := range []bool{false, true} {
				e.Parallel = parallel
				data, err := e.Encode(img, q, false)
				if err != nil {
					t.Fatal(err)
				}
				if data[12]&64 == 0 {
					t.Fatalf("%v q%d: joint flag missing", dims, q)
				}
				if !parallel {
					serial = bytes.Clone(data)
				} else if !bytes.Equal(serial, data) {
					t.Fatalf("%v q%d: parallel bitstream mismatch", dims, q)
				}
			}
			out, err := d.Decode(serial, false)
			if err != nil {
				t.Fatalf("%v q%d: %v", dims, q, err)
			}
			// Chroma must be decoded, not left grey.
			var cmax int
			for k := 0; k < len(img.Pix); k += 4 {
				for c := 0; c < 3; c++ {
					cmax = max(cmax, absInt(int(img.Pix[k+c])-int(out.Pix[k+c])))
				}
			}
			if q == 70 && cmax > 96 {
				t.Fatalf("%v q%d: max error %d", dims, q, cmax)
			}
		}
	}
}
