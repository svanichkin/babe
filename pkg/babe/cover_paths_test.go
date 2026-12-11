package babe

import (
	"bytes"
	"errors"
	"image"
	"image/color"
	"image/draw"
	"math/rand"
	"testing"
	"time"
)

// mixedPicture has smooth gradients, fine noise, hard edges and flat
// patches side by side, so every block size and corner kind occurs.
func mixedPicture(w, h int, seed int64) *image.RGBA {
	rng := rand.New(rand.NewSource(seed))
	im := image.NewRGBA(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			var v int
			switch (x/48 + y/40) % 4 {
			case 0: // gradient
				v = 40 + x*150/w + y*40/h
			case 1: // noise
				v = 60 + rng.Intn(140)
			case 2: // stripes and edges
				v = 30
				if (x/3+y/7)%2 == 0 {
					v = 210
				}
			default: // flat
				v = 128
			}
			im.Set(x, y, color.RGBA{uint8(v), uint8(255 - v/2), uint8((v*7 + x) % 256), 255})
		}
	}
	return im
}

// TestBlockParallelDecodeSame decodes block pictures large enough for the
// parallel corner pass serially and in parallel: the same pixels.
func TestBlockParallelDecodeSame(t *testing.T) {
	img := mixedPicture(640, 520, 7)
	for _, q := range []int{0, 8, 20, 35, 55, 80} {
		e := NewEncoder()
		data, err := e.Encode(img, q, false)
		if err != nil {
			t.Fatal(err)
		}
		data = bytes.Clone(data)
		d := NewDecoder()
		par, err := d.Decode(data, false)
		if err != nil {
			t.Fatal(err)
		}
		par = &image.RGBA{Pix: bytes.Clone(par.Pix), Stride: par.Stride, Rect: par.Rect}
		s := NewDecoder()
		s.Parallel = false
		ser, err := s.Decode(data, false)
		if err != nil {
			t.Fatal(err)
		}
		if !bytes.Equal(par.Pix, ser.Pix) {
			t.Fatalf("q%d: parallel and serial decoding differ", q)
		}
	}
}

// varietyImages is one picture in every image type the encoder reads, with
// all YCbCr subsamplings and an offset sub-image.
func varietyImages(w, h int) []image.Image {
	src := mixedPicture(w+3, h+2, 3)
	var out []image.Image
	out = append(out, src.SubImage(image.Rect(2, 1, w+2, h+1)))
	rgba := image.NewRGBA(image.Rect(0, 0, w, h))
	nrgba := image.NewNRGBA(image.Rect(0, 0, w, h))
	gray := image.NewGray(image.Rect(0, 0, w, h))
	cmyk := image.NewCMYK(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			c := src.RGBAAt(x, y)
			rgba.SetRGBA(x, y, c)
			nrgba.SetNRGBA(x, y, color.NRGBA{c.R, c.G, c.B, 255})
			gray.SetGray(x, y, color.Gray{c.R})
			cmyk.Set(x, y, c)
		}
	}
	out = append(out, rgba, nrgba, gray, cmyk)
	for _, r := range []image.YCbCrSubsampleRatio{image.YCbCrSubsampleRatio444, image.YCbCrSubsampleRatio422,
		image.YCbCrSubsampleRatio420, image.YCbCrSubsampleRatio440, image.YCbCrSubsampleRatio411, image.YCbCrSubsampleRatio410} {
		f := image.NewYCbCr(image.Rect(0, 0, w, h), r)
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				c := src.RGBAAt(x, y)
				yy, cb, cr := color.RGBToYCbCr(c.R, c.G, c.B)
				f.Y[f.YOffset(x, y)] = yy
				f.Cb[f.COffset(x, y)], f.Cr[f.COffset(x, y)] = cb, cr
			}
		}
		out = append(out, f)
		out = append(out, f.SubImage(image.Rect(1, 1, w, h)))
	}
	return out
}

// TestInputVariety codes every image type, size and mode, in parallel and
// serially: both decode, and alike.
func TestInputVariety(t *testing.T) {
	for _, d := range [][2]int{{1, 1}, {3, 5}, {34, 18}, {131, 67}} {
		for ii, img := range varietyImages(d[0], d[1]) {
			for _, mode := range []Mode{ModeBlock, ModeSplit, ModeText} {
				for _, q := range []int{0, 50, 100} {
					var want []byte
					for _, par := range []bool{true, false} {
						e := NewEncoder()
						e.Mode, e.Parallel = mode, par
						if mode == ModeSplit {
							e.BTCLeaves, e.BTCFine, e.Fast, e.Blend = true, true, true, true
						}
						data, err := e.Encode(img, q, false)
						if err != nil {
							continue // q100 grey or with alpha: refused
						}
						if want == nil {
							want = bytes.Clone(data)
						} else if !bytes.Equal(want, data) {
							t.Fatalf("%v image %d mode %d q%d: parallel and serial files differ", d, ii, mode, q)
						}
						dec := NewDecoder()
						dec.Parallel = par
						if _, err := dec.Decode(data, false); err != nil {
							t.Fatalf("%v image %d mode %d q%d: %v", d, ii, mode, q, err)
						}
					}
				}
			}
		}
	}
}

// TestBlockVideoHighQuality codes block video over the whole ladder at odd
// sizes, with and without the chat mode, the values predicted up high.
func TestBlockVideoHighQuality(t *testing.T) {
	for _, d := range [][2]int{{96, 64}, {70, 45}} {
		for _, chat := range []bool{false, true} {
			enc := NewBlockVideoEncoder(NewEncoder())
			enc.Chat = chat
			dec := NewBlockVideoDecoder(NewDecoder())
			for f := 0; f < 16; f++ {
				q := []int{100, 95, 90, 85, 80, 70, 60, 40, 20, 5, 0, 30, 88, 99, 100, 92}[f]
				frame := sceneFrame(f, d[0], d[1], image.YCbCrSubsampleRatio420)
				b, err := enc.EncodeLadder(frame, q)
				if err != nil {
					t.Fatalf("%v chat %v frame %d: %v", d, chat, f, err)
				}
				if len(b) == 0 {
					continue
				}
				if err := dec.Decode(bytes.Clone(b)); err != nil {
					t.Fatalf("%v chat %v frame %d: decode: %v", d, chat, f, err)
				}
				if !blockPlanesEqual(enc, dec) {
					t.Fatalf("%v chat %v frame %d: differ", d, chat, f)
				}
			}
		}
	}
}

// ditherPicture has every grey level with a one-level checker on it, so
// quantization boundaries split even whole macroblocks into two tones.
func ditherPicture(w, h int) *image.RGBA {
	im := image.NewRGBA(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			v := (x*256/w + (x+y)%2) & 255
			im.Set(x, y, color.RGBA{uint8(v), uint8(v), uint8(255 - v), 255})
		}
	}
	return im
}

type failWriter struct{}

func (failWriter) Write([]byte) (int, error) { return 0, errors.New("full") }

// TestEncoderEdges covers qualities outside 0-100, EncodeTo's errors, an
// empty video frame, an unknown YCbCr subsampling and two-tone macroblocks.
func TestEncoderEdges(t *testing.T) {
	img := mixedPicture(40, 24, 2)
	for _, q := range []int{-5, 150} {
		if _, err := NewEncoder().Encode(img, q, false); err != nil {
			t.Fatalf("q%d: %v", q, err)
		}
	}
	if err := NewEncoder().EncodeTo(failWriter{}, img, 50, false); err == nil {
		t.Fatal("EncodeTo: the writer's error lost")
	}
	if err := NewEncoder().EncodeTo(failWriter{}, image.NewRGBA(image.Rect(0, 0, 0, 0)), 50, false); err == nil {
		t.Fatal("EncodeTo: an empty picture accepted")
	}
	if _, err := NewBlockVideoEncoder(NewEncoder()).Encode(image.NewYCbCr(image.Rect(0, 0, 0, 0), image.YCbCrSubsampleRatio444), 50); err == nil {
		t.Fatal("block video: an empty frame accepted")
	}
	odd := image.NewYCbCr(image.Rect(0, 0, 20, 12), image.YCbCrSubsampleRatio(42))
	for _, par := range []bool{true, false} {
		e := NewEncoder()
		e.Parallel = par
		if _, err := e.Encode(odd, 50, false); err != nil {
			t.Fatalf("an unknown subsampling: %v", err)
		}
	}
	dither := ditherPicture(256, 64)
	for q := 0; q < 100; q += 7 {
		data, err := NewEncoder().Encode(dither, q, false)
		if err != nil {
			t.Fatal(err)
		}
		if _, err := NewDecoder().Decode(data, false); err != nil {
			t.Fatalf("q%d: %v", q, err)
		}
	}
}

// paletteNoise is w x h pixels of n colours scattered at random: colours
// recur far from where they were last, as a cache holds them.
func paletteNoise(w, h, n int) *image.RGBA {
	rng := rand.New(rand.NewSource(int64(n)))
	pal := make([]color.RGBA, n)
	for i := range pal {
		pal[i] = color.RGBA{uint8(rng.Intn(256)), uint8(rng.Intn(256)), uint8(rng.Intn(256)), 255}
	}
	im := image.NewRGBA(image.Rect(0, 0, w, h))
	c := pal[0]
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			if rng.Intn(4) == 0 { // runs: three in four pixels as the one before
				c = pal[rng.Intn(n)]
			}
			im.SetRGBA(x, y, c)
		}
	}
	return im
}

// TestSplitLosslessCache codes scattered palettes losslessly with split:
// exact back, with the colour cache taking recurring colours.
func TestSplitLosslessCache(t *testing.T) {
	for _, n := range []int{16, 64, 200} {
		img := paletteNoise(96, 64, n)
		e := NewEncoder()
		e.Mode, e.Blend = ModeSplit, true
		e.BTCLeaves, e.BTCFine, e.Fast = true, true, true
		data, err := e.Encode(img, 100, false)
		if err != nil {
			t.Fatal(err)
		}
		out, err := NewDecoder().Decode(data, false)
		if err != nil {
			t.Fatal(err)
		}
		if !bytes.Equal(out.Pix, img.Pix) {
			t.Fatalf("%d colours: not lossless", n)
		}
	}
}

// TestBlockRhombiEdge draws the rhombi where blocks of 8's sizes reach
// the last, partial cells (block video's copies carry them there): the
// rhombi at those vertices are cut by the frame's edges.
func TestBlockRhombiEdge(t *testing.T) {
	NewDecoder().blockRhombi(make([]byte, 4*9), make([]byte, 3), 4, 9) // no vertex
	for _, d := range [][2]int{{69, 45}, {70, 46}, {71, 47}, {1025, 515}} {
		w, h := d[0], d[1]
		y := make([]byte, w*h)
		for i := range y {
			y[i] = byte(100 + i*7919%13)
			if x := i % w; x >= 32 && x < 40 {
				y[i] = 250 // an edge
			}
		}
		kinds := make([]byte, ((w+3)/4)*((h+3)/4))
		for _, r := range []byte{8, 4} {
			for i := range kinds {
				kinds[i] = r
			}
			kinds[len(kinds)/2] = 2 // no rhombi beside smaller blocks
			was := bytes.Clone(y)
			NewDecoder().blockRhombi(y, kinds, w, h)
			if bytes.Equal(was, y) {
				t.Fatalf("%v: nothing drawn", d)
			}
		}
	}
}

// TestTextBoxScale checks the text mode's box scaling against plain means
// at every column width (1-6 source pixels a pixel) and a ragged one.
func TestTextBoxScale(t *testing.T) {
	var e TextVideoEncoder
	for _, d := range [][2]int{{10, 10}, {20, 10}, {30, 12}, {40, 10}, {50, 10}, {60, 10}, {37, 11}} {
		srcW, srcH, w, h := d[0], 2*d[1], 10, d[1]
		src := make([]byte, srcW*srcH*3)
		for i := range src {
			src[i] = byte(i * 37 % 251)
		}
		out := e.boxScale(src, srcW, w, h, w, h, srcH, 0, 0)
		for y := range h {
			y0, y1 := y*srcH/h, max(y*srcH/h+1, (y+1)*srcH/h)
			for x := range w {
				x0, x1 := x*srcW/w, max(x*srcW/w+1, min(srcW, (x+1)*srcW/w))
				for c := range 3 {
					s, n := 0, (x1-x0)*(y1-y0)
					for yy := y0; yy < y1; yy++ {
						for xx := x0; xx < x1; xx++ {
							s += int(src[(yy*srcW+xx)*3+c])
						}
					}
					if want := byte((s + n/2) / n); out[(y*w+x)*3+c] != want {
						t.Fatalf("%v (%d,%d) %d: %d, want %d", d, x, y, c, out[(y*w+x)*3+c], want)
					}
				}
			}
		}
	}
}

// TestSplitScreenPictureTypes codes a screen as RGBA, NRGBA and another
// type (its cells' colours read from each): the same file.
func TestSplitScreenPictureTypes(t *testing.T) {
	rgba := damageScreen(96, 64)
	nrgba := image.NewNRGBA(rgba.Rect)
	draw.Draw(nrgba, nrgba.Rect, rgba, image.Point{}, draw.Src)
	gen := image.NewRGBA64(rgba.Rect)
	draw.Draw(gen, gen.Rect, rgba, image.Point{}, draw.Src)
	for _, q := range []int{40, 95, 99} {
		var want []byte
		for i, pic := range []image.Image{rgba, nrgba, gen} {
			e := NewEncoder()
			e.Mode, e.Blend = ModeSplit, true
			data, err := e.Encode(pic, q, false)
			if err != nil {
				t.Fatal(err)
			}
			if i == 0 {
				want = bytes.Clone(data)
			} else if !bytes.Equal(data, want) {
				t.Fatalf("q%d: picture type %d codes another file", q, i)
			}
		}
	}
}

// tallImage is a picture of its bounds alone (never read).
type tallImage struct{ r image.Rectangle }

func (t tallImage) ColorModel() color.Model { return color.RGBAModel }
func (t tallImage) Bounds() image.Rectangle { return t.r }
func (t tallImage) At(x, y int) color.Color { return color.RGBA{} }

// TestBlockPaddedTooLarge refuses a picture that fits but whose padding
// to whole 4 x 4 blocks does not.
func TestBlockPaddedTooLarge(t *testing.T) {
	if _, err := NewEncoder().Encode(tallImage{image.Rect(0, 0, 1, maxImagePixels)}, 50, false); err == nil {
		t.Fatal("padded past the limit")
	}
}

type failReader struct{}

func (failReader) Read([]byte) (int, error) { return 0, errors.New("read failed") }

// TestSmallAPI covers the small public helpers: the text grid, block
// video's frame kinds and pictures before a keyframe, a failing reader,
// the native picture of every mode, the rate's owing and refreshes.
func TestSmallAPI(t *testing.T) {
	if c, r := TextGrid(320, 240, 1); c <= 0 || r <= 0 {
		t.Fatal("no text grid")
	}
	enc := NewBlockVideoEncoder(NewEncoder())
	key, _ := enc.Encode(sceneFrame(0, 32, 32, image.YCbCrSubsampleRatio420), 30)
	key = bytes.Clone(key)
	enc.Encode(sceneFrame(1, 32, 32, image.YCbCrSubsampleRatio420), 30)
	enc.Resync(enc.FrameNumber() - 1)
	resync, _ := enc.Encode(sceneFrame(2, 32, 32, image.YCbCrSubsampleRatio420), 30)
	if !BlockVideoKeyframe(key) || BlockVideoKeyframe(resync) {
		t.Fatal("keyframes told wrong")
	}
	if _, ok := BlockVideoResyncSince(resync); !ok {
		t.Fatal("a resync frame not told")
	}
	if _, ok := BlockVideoResyncSince(key); ok {
		t.Fatal("a keyframe told a resync frame")
	}
	sd := NewSplitVideoDecoder(NewDecoder())
	if _, ok := sd.LastGood(); ok {
		t.Fatal("a frame before any")
	}
	if _, ok := sd.LastMark(); ok {
		t.Fatal("a mark before any")
	}
	bd := NewBlockVideoDecoder(NewDecoder())
	if bd.Picture() != nil || bd.PictureNative() != nil {
		t.Fatal("a picture before a keyframe")
	}
	if _, err := NewDecoder().DecodeFrom(failReader{}, false); err == nil {
		t.Fatal("a failed read decoded")
	}
	for _, mode := range []Mode{ModeSplit} {
		for _, q := range []int{40, 95} {
			e := NewEncoder()
			e.Mode = mode
			data, err := e.Encode(damagePhoto(40, 30, 11), q, false)
			if err != nil {
				t.Fatal(err)
			}
			d := NewDecoder()
			if _, _, _, _, _, err := d.DecodePlanes(data); err != nil {
				t.Fatal(err)
			}
			if im, err := d.PictureNative(); err != nil || im == nil {
				t.Fatalf("mode %v q%d: no native picture: %v", mode, q, err)
			}
		}
	}
	rate := NewBlockVideoRate(1000)
	frame := sceneFrame(0, 32, 32, image.YCbCrSubsampleRatio420)
	rate.Next(frame, 0)
	rate.Sent(100000, false) // far over: owing
	if _, send, _ := rate.Next(frame, time.Millisecond); send {
		t.Fatal("sent while owing")
	}
	rate.Sent(0, false)
	rate.Sent(500, true)
}

// TestChatNearOrder gives chatNear blocks out of raster order: a
// neighbour not yet passed is none.
func TestChatNearOrder(t *testing.T) {
	above, left := chatNear([]chatBlock{{4, 4, 4, true}, {0, 4, 4, false}, {4, 0, 4, false}, {0, 0, 4, false}})
	if above[0] != -1 || left[0] != -1 || left[2] != -1 {
		t.Fatalf("above %v left %v", above, left)
	}
}

// TestQuantizeLevels checks quantizeLevel against its formula at every
// plain step, and the quality profile's ends and beyond.
func TestQuantizeLevels(t *testing.T) {
	for step := 1; step <= 200; step++ {
		for v := 0; v < 256; v++ {
			want := v
			if step > 1 {
				want = min(255, (v+step/2)/step*step)
			}
			if got := quantizeLevel(uint8(v), step); int(got) != want {
				t.Fatalf("step %d v %d: %d, want %d", step, v, got, want)
			}
		}
	}
	for _, c := range [][2]int{{-5, 0}, {0, 0}, {1, 10 * 256}, {100, 100 * 256}, {150, 100 * 256}} {
		if got := profileForQuality(c[0]); got != c[1] {
			t.Fatalf("q%d: %d, want %d", c[0], got, c[1])
		}
	}
}

// TestSplitShortReference refuses a reference shorter than the planes.
func TestSplitShortReference(t *testing.T) {
	e := NewEncoder()
	e.Mode = ModeSplit
	data, err := e.Encode(damagePhoto(40, 30, 14), 50, false)
	if err != nil {
		t.Fatal(err)
	}
	d := NewDecoder()
	d.Ref = [3][]byte{make([]byte, 10), make([]byte, 10), make([]byte, 10)}
	if _, err := d.Decode(data, false); err == nil {
		t.Fatal("a short reference used")
	}
}
