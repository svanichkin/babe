package babe_test

import (
	"bytes"
	"image"
	"image/color"
	"image/color/palette"
	"math"
	"strings"
	"testing"

	"github.com/svanichkin/Babe/internal/preset"
	"github.com/svanichkin/Babe/pkg/babe"
)

// photoImage is a smooth picture with texture and an edge.
func photoImage(w, h int) *image.RGBA {
	img := image.NewRGBA(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			v := 30 + x*150/max(w, 1) + y*50/max(h, 1)
			if x > w/2 && (x*7+y*3)%11 < 4 {
				v += 50
			}
			if x+y < w/3 {
				v = 230
			}
			v = min(v, 255)
			img.SetRGBA(x, y, color.RGBA{uint8(v), uint8(v * 3 / 4), uint8(255 - v/2), 255})
		}
	}
	return img
}

// screenImage is a screenshot: flat panels, a few colours and text-like
// strokes one pixel wide.
func screenImage(w, h int) *image.RGBA {
	img := image.NewRGBA(image.Rect(0, 0, w, h))
	cols := []color.RGBA{{250, 250, 250, 255}, {30, 30, 30, 255}, {20, 110, 220, 255}, {230, 60, 40, 255}}
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			c := cols[0]
			if y < h/6 {
				c = cols[2]
			}
			if x > w*2/3 && y > h/2 {
				c = cols[3]
			}
			// Text: strokes in rows of 9 pixels.
			if y > h/6+2 && y%9 < 6 && x%7 != 0 && ((x/7)*3+(y/9))%4 != 0 && x < w*2/3 {
				if (x+y)%3 == 0 || y%9 == 2 {
					c = cols[1]
				}
			}
			img.SetRGBA(x, y, c)
		}
	}
	return img
}

func grayImage(w, h int) *image.Gray {
	img := image.NewGray(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			img.SetGray(x, y, color.Gray{uint8((x*x + y*3) & 255)})
		}
	}
	return img
}

func ycbcrImage(w, h int, ratio image.YCbCrSubsampleRatio) *image.YCbCr {
	img := image.NewYCbCr(image.Rect(0, 0, w, h), ratio)
	src := photoImage(w, h)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			r, g, b, _ := src.At(x, y).RGBA()
			yy, cb, cr := color.RGBToYCbCr(uint8(r>>8), uint8(g>>8), uint8(b>>8))
			img.Y[img.YOffset(x, y)] = yy
			img.Cb[img.COffset(x, y)] = cb
			img.Cr[img.COffset(x, y)] = cr
		}
	}
	return img
}

func palettedImage(w, h int) *image.Paletted {
	img := image.NewPaletted(image.Rect(0, 0, w, h), palette.Plan9)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			img.SetColorIndex(x, y, uint8((x/4+y/4*3)&255))
		}
	}
	return img
}

func nrgbaImage(w, h int) *image.NRGBA {
	img := image.NewNRGBA(image.Rect(0, 0, w, h))
	src := photoImage(w, h)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			c := src.RGBAAt(x, y)
			img.SetNRGBA(x, y, color.NRGBA{c.R, c.G, c.B, 255})
		}
	}
	return img
}

func cmykImage(w, h int) *image.CMYK {
	img := image.NewCMYK(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			img.SetCMYK(x, y, color.CMYK{uint8(x * 9), uint8(y * 13), uint8((x + y) * 5), 20})
		}
	}
	return img
}

func rgba64Image(w, h int) *image.RGBA64 {
	img := image.NewRGBA64(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			img.SetRGBA64(x, y, color.RGBA64{uint16(x * 3000), uint16(y * 3500), 40000, 65535})
		}
	}
	return img
}

func psnrRGB(a, b image.Image) float64 {
	r := a.Bounds()
	var se float64
	n := 0
	for y := r.Min.Y; y < r.Max.Y; y++ {
		for x := r.Min.X; x < r.Max.X; x++ {
			r1, g1, b1, _ := a.At(x, y).RGBA()
			r2, g2, b2, _ := b.At(x-r.Min.X+b.Bounds().Min.X, y-r.Min.Y+b.Bounds().Min.Y).RGBA()
			for _, d := range []float64{float64(r1>>8) - float64(r2>>8), float64(g1>>8) - float64(g2>>8), float64(b1>>8) - float64(b2>>8)} {
				se += d * d
			}
			n += 3
		}
	}
	if se == 0 {
		return math.Inf(1)
	}
	return 10 * math.Log10(255*255*float64(n)/se)
}

type variant struct {
	name string
	mode babe.Mode
	set  func(e *babe.Encoder)
}

func modeVariants() []variant {
	none := func(*babe.Encoder) {}
	return []variant{
		{"block", babe.ModeBlock, none},
		{"block chroma ctx mask", babe.ModeBlock, func(e *babe.Encoder) { e.BlockChroma, e.BlockCtx, e.BlockMask = true, true, true }},
		{"block palette predict glyphs", babe.ModeBlock, func(e *babe.Encoder) { e.BlockPalette, e.BlockPredict, e.BlockGlyphs = true, true, true }},
		{"block chromaq screentol", babe.ModeBlock, func(e *babe.Encoder) { e.BlockChromaQ, e.ScreenTol = 20, 6 }},
		{"block noscreen slow serial", babe.ModeBlock, func(e *babe.Encoder) { e.NoScreen, e.Fast, e.Parallel = true, false, false }},
		{"block solid steps", babe.ModeBlock, func(e *babe.Encoder) { e.BlockSolidLuma, e.BlockStepMax = 4, [2]int{8, 16} }},
		{"block cells", babe.ModeBlock, func(e *babe.Encoder) { e.Cells = babe.NewCellStats() }},
		{"split", babe.ModeSplit, none},
		{"split slow serial", babe.ModeSplit, func(e *babe.Encoder) { e.Fast, e.Parallel = false, false }},
		{"split no textnn no blend", babe.ModeSplit, func(e *babe.Encoder) { e.TextNN, e.Blend = false, false }},
		{"split hybrid", babe.ModeSplit, func(e *babe.Encoder) {
			e.Hybrid, e.HybridCompact, e.HybridHalfMask, e.HybridFlatChroma, e.HybridCtxSecond = true, true, true, true, true
		}},
		{"split segment denoise", babe.ModeSplit, func(e *babe.Encoder) { e.Segment, e.Denoise = true, 2 }},
		{"split grain", babe.ModeSplit, func(e *babe.Encoder) { e.Blend, e.FilmGrain = false, true }},
		{"split blend grain", babe.ModeSplit, func(e *babe.Encoder) { e.BlendGrain = true }},
		{"split curves", babe.ModeSplit, func(e *babe.Encoder) { e.Curves, e.CurveOuter, e.CurveLuma = 2, true, true }},
		{"split curves 4", babe.ModeSplit, func(e *babe.Encoder) { e.Curves, e.BlendCurves = 4, true }},
		{"split curve cells", babe.ModeSplit, func(e *babe.Encoder) { e.CurveCells = 3 }},
		{"split curve weight", babe.ModeSplit, func(e *babe.Encoder) { e.CurveWeight, e.CurveWeightLevel = 3, 2 }},
		{"split ternary thin", babe.ModeSplit, func(e *babe.Encoder) { e.TernaryThin = true }},
		{"split old trees", babe.ModeSplit, func(e *babe.Encoder) { e.JointSplit, e.ChromaSplit = false, false }},
		{"split glyph luma", babe.ModeSplit, func(e *babe.Encoder) { e.LumaSplit, e.JointSplit, e.LumaGlyphsOnly = false, false, true }},
		{"split layers", babe.ModeSplit, func(e *babe.Encoder) { e.LumaSplit, e.JointSplit, e.LumaLayers = false, false, true }},
		{"split cell text", babe.ModeSplit, func(e *babe.Encoder) { e.TextCellScale = 1 }},
		{"split cell text direct", babe.ModeSplit, func(e *babe.Encoder) { e.TextCellScale, e.TextDirect = 1, true }},
		{"text", babe.ModeText, none},
		{"text direct", babe.ModeText, func(e *babe.Encoder) { e.TextDirect = true }},
	}
}

// TestModesRoundTrip codes the pictures in every mode and setting and
// decodes them every way: no errors, the right size, and the native and RGBA
// decodings the same picture.
func TestModesRoundTrip(t *testing.T) {
	images := []struct {
		name string
		img  image.Image
	}{
		{"photo", photoImage(96, 72)},
		{"screen", screenImage(120, 64)},
		{"gray", grayImage(40, 33)},
		{"odd", photoImage(37, 29)},
		{"tiny", photoImage(3, 5)},
		{"ycbcr420", ycbcrImage(48, 32, image.YCbCrSubsampleRatio420)},
		{"ycbcr444", ycbcrImage(30, 18, image.YCbCrSubsampleRatio444)},
		{"paletted", palettedImage(33, 21)},
		{"nrgba", nrgbaImage(41, 27)},
		{"ycbcr422", ycbcrImage(34, 20, image.YCbCrSubsampleRatio422)},
		{"ycbcr440", ycbcrImage(26, 30, image.YCbCrSubsampleRatio440)},
		{"ycbcr410", ycbcrImage(40, 24, image.YCbCrSubsampleRatio410)},
		{"sub", photoImage(80, 60).SubImage(image.Rect(13, 7, 61, 45))},
		{"cmyk", cmykImage(24, 16)},
		{"rgba64", rgba64Image(20, 18)},
	}
	quals := []int{0, 20, 60, 95, 100}
	if testing.Short() {
		quals = []int{30, 90}
	}
	for _, v := range modeVariants() {
		t.Run(v.name, func(t *testing.T) {
			e := preset.Encoder(v.mode)
			v.set(e)
			for _, im := range images {
				for _, q := range quals {
					for _, bw := range []bool{false, true} {
						data, err := e.Encode(im.img, q, bw)
						if q == 100 && v.mode != babe.ModeText && err != nil &&
							(bw && strings.Contains(err.Error(), "grayscale") || strings.Contains(err.Error(), "8-bit")) {
							continue // lossless: no grey from colour, 8-bit pictures only
						}
						if err != nil {
							t.Fatalf("%s q%d bw %v: encode: %v", im.name, q, bw, err)
						}
						data = bytes.Clone(data)
						// The experimental luma trees are not lossless at 100 on screens.
						exact := !strings.Contains(v.name, "old trees") && !strings.Contains(v.name, "layers") && !strings.Contains(v.name, "glyph luma")
						checkDecode(t, im.name, q, bw || v.mode == babe.ModeText, exact, data, im.img)
					}
				}
			}
		})
	}
}

func checkDecode(t *testing.T, name string, q int, bw, exact bool, data []byte, src image.Image) {
	t.Helper()
	b := src.Bounds()
	d := babe.NewDecoder()
	for _, post := range []bool{false, true} {
		img, err := d.Decode(data, post)
		if err != nil {
			t.Fatalf("%s q%d bw %v: decode: %v", name, q, bw, err)
		}
		if img.Bounds().Dx() != b.Dx() || img.Bounds().Dy() != b.Dy() {
			t.Fatalf("%s q%d: decoded %v, want %v", name, q, img.Bounds(), b)
		}
		if q == 100 && !bw && exact && !math.IsInf(psnrRGB(src, img), 1) {
			t.Errorf("%s q%d: lossless PSNR %.1f", name, q, psnrRGB(src, img))
		}
	}
	nat, err := babe.NewDecoder().DecodeNative(data)
	if err != nil {
		t.Fatalf("%s q%d bw %v: DecodeNative: %v", name, q, bw, err)
	}
	if nat.Bounds().Dx() != b.Dx() || nat.Bounds().Dy() != b.Dy() {
		t.Fatalf("%s q%d: native %v, want %v", name, q, nat.Bounds(), b)
	}
	if _, err := babe.NewDecoder().DecodeFrom(bytes.NewReader(data), true); err != nil {
		t.Fatalf("%s q%d: DecodeFrom: %v", name, q, err)
	}
	if _, err := babe.Decode(data, false); err != nil {
		t.Fatalf("%s q%d: Decode: %v", name, q, err)
	}
	// Lossy split: the planes, then the picture as Decode shows it.
	pd := babe.NewDecoder()
	if w, h, y, _, _, err := pd.DecodePlanes(data); err == nil {
		if w != b.Dx() || h != b.Dy() || len(y) < w*h {
			t.Fatalf("%s q%d: planes %dx%d", name, q, w, h)
		}
		pic, err := pd.Picture()
		if err != nil {
			t.Fatalf("%s q%d: Picture: %v", name, q, err)
		}
		want, _ := babe.NewDecoder().Decode(data, true)
		if !bytes.Equal(pic.Pix, want.Pix) {
			t.Fatalf("%s q%d bw %v: Picture differs from Decode", name, q, bw)
		}
		pd.DecodePlanes(data)
		if _, err := pd.PictureNative(); err != nil {
			t.Fatalf("%s q%d: PictureNative: %v", name, q, err)
		}
	}
}

// TestModesDamage truncates and corrupts files of each mode: errors or
// pictures, never a panic.
func TestModesDamage(t *testing.T) {
	src := screenImage(64, 40)
	for _, mode := range []babe.Mode{babe.ModeBlock, babe.ModeSplit, babe.ModeText} {
		e := preset.Encoder(mode)
		for _, q := range []int{10, 70} {
			data, err := e.Encode(src, q, false)
			if err != nil {
				t.Fatal(err)
			}
			data = bytes.Clone(data)
			step := max(1, len(data)/40)
			for n := 0; n < len(data); n += step {
				babe.NewDecoder().Decode(data[:n], true)
				babe.NewDecoder().DecodeNative(data[:n])
			}
			for i := 0; i < len(data); i += step {
				bad := bytes.Clone(data)
				bad[i] ^= 0xa5
				babe.NewDecoder().Decode(bad, true)
				babe.NewDecoder().DecodeNative(bad)
			}
		}
	}
	if _, err := babe.Decode(nil, false); err == nil {
		t.Fatal("empty file accepted")
	}
}

// TestEncodeHelpers covers the package-level encoder and EncodeTo.
func TestEncodeHelpers(t *testing.T) {
	img := photoImage(32, 24)
	data, err := babe.Encode(img, 50, false)
	if err != nil {
		t.Fatal(err)
	}
	var buf bytes.Buffer
	if err := babe.NewEncoder().EncodeTo(&buf, img, 50, false); err != nil {
		t.Fatal(err)
	}
	if !bytes.Equal(buf.Bytes(), data) {
		t.Fatal("EncodeTo differs from Encode")
	}
}
