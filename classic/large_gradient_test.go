package classic

import (
	"bytes"
	"image"
	"image/color"
	"math"
	"testing"
)

func TestLargeGradientSelectionAndEdges(t *testing.T) {
	const w, h = 128, 64
	plane := make([]byte, w*h)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			plane[y*w+x] = byte(30 + x/2 + y/2)
		}
	}
	// A high-contrast line must not be swallowed by a selected gradient.
	for y := 0; y < h; y++ {
		plane[y*w+31] = 255
	}
	blocks := selectLargeGradients(plane, w, h, 10)
	hasLarge, hasUnaffectedArea := false, false
	for _, b := range blocks {
		if b.size > 16 {
			hasLarge = true
		}
		if b.x >= 64 {
			hasUnaffectedArea = true
		}
		if b.x <= 31 && b.x+b.size > 31 {
			t.Fatalf("gradient swallowed line: %+v", b)
		}
		for y := b.y; y < b.y+b.size; y++ {
			for x := b.x; x < b.x+b.size; x++ {
				d := int(plane[y*w+x]) - int(gradientAt(b, x, y))
				if d < -18 || d > 18 {
					t.Fatal("gradient exceeds error limit")
				}
			}
		}
	}
	if !hasLarge || !hasUnaffectedArea {
		t.Fatalf("expected gradients in smooth area: %+v", blocks)
	}
	if err := validateLargeGradients(blocks, w, h); err != nil {
		t.Fatal(err)
	}
}

func TestLargeGradientEncodeDecode(t *testing.T) {
	img := image.NewRGBA(image.Rect(0, 0, 128, 64))
	for y := 0; y < 64; y++ {
		for x := 0; x < 128; x++ {
			v := uint8(30 + x/2 + y/2)
			img.SetRGBA(x, y, color.RGBA{v, v, v, 255})
		}
	}
	e := NewEncoder()
	e.LargeGradients = true
	e.SparseCorners = true
	e.CornerMinSize = 5
	e.LegacySmooth = true
	data, err := e.Encode(img, 10, false)
	if err != nil {
		t.Fatal(err)
	}
	data = bytes.Clone(data)
	if string(data[:4]) != compactSharedGradientMagic {
		t.Fatal("expected encoded gradients")
	}
	_, blocks, _, err := unpackSharedGradients(data)
	if err != nil || len(blocks) == 0 {
		t.Fatalf("invalid gradient stream: %v", err)
	}
	a, b := NewDecoder(), NewDecoder()
	a.Smooth, b.Smooth, a.Parallel = true, true, false
	one, err := a.Decode(data, false)
	if err != nil {
		t.Fatal(err)
	}
	two, err := b.Decode(data, false)
	if err != nil || !bytes.Equal(one.Pix, two.Pix) {
		t.Fatalf("parallel mismatch: %v", err)
	}
	for _, point := range []image.Point{{4, 4}, {32, 32}, {96, 32}} {
		r, _, _, _ := one.At(point.X, point.Y).RGBA()
		want := int(img.RGBAAt(point.X, point.Y).R)
		got := int(r >> 8)
		if got-want > 4 || want-got > 4 {
			t.Fatalf("gradient pixel %v got %d want %d", point, got, want)
		}
	}
	broken := bytes.Clone(data)
	broken[len(broken)-1] ^= 1
	if _, err := NewDecoder().Decode(broken, false); err == nil {
		t.Fatal("corrupt gradient data accepted")
	}
	lossless, err := e.Encode(img, 100, false)
	if err != nil {
		t.Fatal(err)
	}
	base, err := NewEncoder().Encode(img, 100, false)
	if err != nil || !bytes.Equal(lossless, base) {
		t.Fatalf("lossless data changed: %v", err)
	}
}

func TestValidateLargeGradients(t *testing.T) {
	block := largeGradient{x: 0, y: 0, size: 32}
	for _, blocks := range [][]largeGradient{{block, block}, {{x: 16, y: 16, size: 64}}} {
		if validateLargeGradients(blocks, 64, 64) == nil {
			t.Fatal("accepted invalid placement")
		}
	}
}

func TestStitchLargeGradientBoundaries(t *testing.T) {
	const w, h = 48, 16
	plane := make([]byte, w*h)
	sizes := make([]byte, w*h)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			i := y*w + x
			switch {
			case x < 16:
				plane[i] = 100
				sizes[i] = 16
			case x < 32:
				plane[i] = 116
				sizes[i] = 16
			default:
				plane[i] = 128
			}
		}
	}
	out := stitchLargeGradients(plane, sizes, w, h, true)
	if got := int(out[8*w+16]) - int(out[8*w+15]); got >= 16 || got < 0 {
		t.Fatalf("gradient seam not reduced: %d", got)
	}
	if out[8*w+31] <= plane[8*w+31] {
		t.Fatal("gradient not anchored to glyph")
	}
	for y := 0; y < h; y++ {
		for x := 32; x < w; x++ {
			if out[y*w+x] != plane[y*w+x] {
				t.Fatal("neighbouring glyph changed")
			}
		}
	}
	if out[8*w+8] != plane[8*w+8] {
		t.Fatal("gradient middle changed")
	}
	for y := 0; y < h; y++ {
		for x := 16; x < 32; x++ {
			plane[y*w+x] = 220
		}
	}
	out = stitchLargeGradients(plane, sizes, w, h, true)
	if out[8*w+15] != 100 || out[8*w+16] != 220 {
		t.Fatal("strong edge was smoothed")
	}
}

// referenceGradientPlane is the direct per-pixel check that
// verifyGradientPlane replaces.
func referenceGradientPlane(plane []byte, w int, b largeGradient, limit float64, maxError int) bool {
	var errSum int64
	for y := b.y; y < b.y+b.size; y++ {
		for x := b.x; x < b.x+b.size; x++ {
			d := int(plane[y*w+x]) - int(gradientAt(b, x, y))
			if d < 0 {
				d = -d
			}
			errSum += int64(d * d)
			if d > maxError || errSum > int64(limit)*int64(b.size*b.size) {
				return false
			}
		}
	}
	return true
}

func TestGradientPlanePrefilterAndVerification(t *testing.T) {
	const w, h = 512, 512
	var state uint32 = 2463534242
	next := func() uint32 {
		state ^= state << 13
		state ^= state >> 17
		state ^= state << 5
		return state
	}
	plane := make([]byte, w*h)
	for trial := 0; trial < 40; trial++ {
		// Planes with varying slopes, noise and clipping.
		base, gx, gy := float64(next()%256), float64(int(next()%9)-4)/4, float64(int(next()%9)-4)/4
		noise := int(next() % 24)
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				v := base + gx*float64(x%256) + gy*float64(y%256)
				if noise > 0 {
					v += float64(int(next()%uint32(2*noise+1)) - noise)
				}
				plane[y*w+x] = byte(max(0, min(255, int(v))))
			}
		}
		stats := makeGradientTileSums(plane, w, h, trial%2 == 0)
		for _, size := range []int{16, 32, 64, 128, 256} {
			for k := 0; k < 8; k++ {
				x0, y0 := int(next()%uint32(w/size))*size, int(next()%uint32(h/size))*size
				b := largeGradient{x: x0, y: y0, size: size}
				for i := range b.corners {
					b.corners[i] = byte(next())
				}
				for _, lim := range [][2]int{{5, 10}, {16, 18}, {36, 26}} {
					limit, maxError := float64(lim[0]), lim[1]
					if got, want := verifyGradientPlane(plane, w, b, limit, maxError), referenceGradientPlane(plane, w, b, limit, maxError); got != want {
						t.Fatalf("trial %d %+v: verify %v, reference %v", trial, b, got, want)
					}
					// The fitted plane: the prefilter may only reject what fails.
					sum, sx, sy, sq := stats.moments(x0, y0, size)
					mean := sum / float64(size*size)
					denom := float64(size*size) * float64(size*size-1) / 3
					dx, dy := sx*float64(size-1)/denom, sy*float64(size-1)/denom
					p := largeGradient{x: x0, y: y0, size: size}
					inRange := true
					for i, v := range [4]float64{mean - dx - dy, mean + dx - dy, mean - dx + dy, mean + dx + dy} {
						inRange = inRange && v >= 0 && v <= 255
						p.corners[i] = byte(max(0, min(255, int(math.Round(v)))))
					}
					if inRange && planeCannotFit(sum, sx, sy, sq, size, limit) && referenceGradientPlane(plane, w, p, limit, maxError) {
						t.Fatalf("trial %d %+v: prefilter rejected a passing plane", trial, p)
					}
				}
			}
		}
	}
}

func TestGradientReciprocalDivision(t *testing.T) {
	for size := 2; size <= 256; size++ {
		den := (size - 1) * (size - 1)
		inv := (uint64(1)<<40)/uint64(den) + 1
		for v := 0; v < 256*den; v++ {
			if int((uint64(v)*inv)>>40) != v/den {
				t.Fatalf("size %d: %d/%d", size, v, den)
			}
		}
	}
}
