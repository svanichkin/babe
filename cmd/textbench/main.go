// Command textbench measures Say's terminal codec (third_party/saycodec) on an
// image: the frame size, the encode and decode times, and the cells drawn
// back as pixels (each 4x8 cell its glyph in the foreground and background
// colours), enlarged bilinearly to the source when the cells are fewer.
//
//	textbench -in 4.jpg [-k 1] [-rc=true] [-out say.png]
//
// k divides the grid: the source's width/4 x height/8 cells at k=1 (Say
// allows at most 160 x 80).
package main

import (
	"flag"
	"fmt"
	"image"
	"image/color"
	"image/draw"
	_ "image/jpeg"
	"image/png"
	"math"
	"os"
	"time"

	codec "github.com/svanichkin/Babe/third_party/saycodec"
)

func main() {
	in := flag.String("in", "4.jpg", "source image")
	k := flag.Int("k", 1, "grid divisor: width/(4k) x height/(8k) cells")
	camera := flag.Bool("camera", false, "with -seq: the source still, with noise of ±3 levels and a moving block (a camera), instead of shifted and brightened")
	seq := flag.Int("seq", 0, "also code a sequence of this many frames (the source shifted and brightened) and check every decoded frame")
	out := flag.String("out", "", "decoded PNG (source size)")
	cellsOut := flag.String("cells", "", "the cells as drawn, enlarged by -zoom (nearest)")
	zoom := flag.Int("zoom", 1, "enlargement of -cells")
	runs := flag.Int("n", 20, "timed runs (the best is shown)")
	flag.Parse()

	f, err := os.Open(*in)
	check(err)
	src, _, err := image.Decode(f)
	check(err)
	f.Close()
	b := src.Bounds()
	W, H := b.Dx(), b.Dy()
	rgba := image.NewRGBA(image.Rect(0, 0, W, H))
	draw.Draw(rgba, rgba.Bounds(), src, b.Min, draw.Src)

	// A camera frame: Y Cb Cr per pixel, 4:4:4.
	data := make([]byte, 3*W*H)
	for i := 0; i < W*H; i++ {
		p := rgba.Pix[4*i:]
		data[3*i], data[3*i+1], data[3*i+2] = color.RGBToYCbCr(p[0], p[1], p[2])
	}
	frame := codec.Frame{Data: data, Width: W, Height: H}
	cols, rows := W/(4**k), H/(8**k)
	if cols > codec.MaxFrameCols || rows > codec.MaxFrameRows || cols < 1 || rows < 1 {
		fmt.Fprintf(os.Stderr, "%dx%d cells: Say allows 1..%d x 1..%d\n", cols, rows, codec.MaxFrameCols, codec.MaxFrameRows)
		os.Exit(2)
	}

	var enc []byte
	encBest, decBest := math.Inf(1), math.Inf(1)
	var tf *codec.TextFrame
	for r := 0; r < *runs; r++ {
		// A fresh encoder each run: every frame a keyframe, as for a still.
		e := codec.NewEncoder(false, 1, 0, false)
		t := time.Now()
		enc, err = e.Encode(frame, cols, rows)
		check(err)
		encBest = min(encBest, float64(time.Since(t).Microseconds())/1000)
		d := codec.NewDecoder()
		t = time.Now()
		tf, err = d.Decode(enc)
		if !same(e.Expected(cols, rows), tf) {
			fmt.Fprintln(os.Stderr, "the decoded frame differs from the encoder's")
			os.Exit(1)
		}
		decBest = min(decBest, float64(time.Since(t).Microseconds())/1000)
	}

	// The cells as pixels.
	cps := codec.GlyphCodepoints()
	cw, ch := tf.Cols*4, tf.Rows*8
	cells := image.NewRGBA(image.Rect(0, 0, cw, ch))
	for cy := 0; cy < tf.Rows; cy++ {
		for cx := 0; cx < tf.Cols; cx++ {
			i := cy*tf.Cols + cx
			pat, _ := codec.GlyphPattern(cps[tf.Glyphs[i]])
			fr, fg, fb := color.YCbCrToRGB(tf.FgYCbCr[3*i], tf.FgYCbCr[3*i+1], tf.FgYCbCr[3*i+2])
			br, bg, bb := color.YCbCrToRGB(tf.BgYCbCr[3*i], tf.BgYCbCr[3*i+1], tf.BgYCbCr[3*i+2])
			for y := 0; y < 8; y++ {
				for x := 0; x < 4; x++ {
					o := (cy*8+y)*cells.Stride + (cx*4+x)*4
					if pat&(1<<(31-(y*4+x))) != 0 {
						cells.Pix[o], cells.Pix[o+1], cells.Pix[o+2] = fr, fg, fb
					} else {
						cells.Pix[o], cells.Pix[o+1], cells.Pix[o+2] = br, bg, bb
					}
					cells.Pix[o+3] = 255
				}
			}
		}
	}
	if *cellsOut != "" {
		z := max(1, *zoom)
		big := image.NewRGBA(image.Rect(0, 0, cw*z, ch*z))
		for y := 0; y < ch*z; y++ {
			for x := 0; x < cw*z; x++ {
				copy(big.Pix[y*big.Stride+x*4:y*big.Stride+x*4+4], cells.Pix[(y/z)*cells.Stride+(x/z)*4:])
			}
		}
		g, err := os.Create(*cellsOut)
		check(err)
		check(png.Encode(g, big))
		g.Close()
	}
	dec := cells
	if cw != W || ch != H {
		dec = bilinear(cells, W, H)
	}
	if *out != "" {
		g, err := os.Create(*out)
		check(err)
		check(png.Encode(g, dec))
		g.Close()
	}
	mode := "range"
	parts := ""
	fmt.Printf("%dx%d cells (k=%d, %s): %d B%s, enc %.2f ms, dec %.2f ms, PSNR %.2f dB\n",
		cols, rows, *k, mode, len(enc), parts, encBest, decBest, psnr(rgba, dec))
	if *seq > 0 {
		sequence(rgba, cols, rows, *seq, *camera)
	}
}

// sequence codes n frames of src shifted right and down a pixel more each
// and brightened a level more each (palette misses, patches, change
// frames, periodic key frames every 8), checks that every decoded frame is
// the encoder's, and tells the frame types and bytes.
func sequence(src *image.RGBA, cols, rows, n int, camera bool) {
	W, H := src.Bounds().Dx(), src.Bounds().Dy()
	e := codec.NewEncoder(false, 8, 0, false)
	d := codec.NewDecoder()
	total := 0
	types := map[byte]int{}
	for f := 0; f < n; f++ {
		data := make([]byte, 3*W*H)
		for y := 0; y < H; y++ {
			for x := 0; x < W; x++ {
				if camera {
					p := src.Pix[y*src.Stride+x*4:]
					yy, cb, cr := color.RGBToYCbCr(p[0], p[1], p[2])
					v := int(yy) + int(uint32(x*7919+y*104729+f*15485863)>>7%7) - 3
					if bx := x - (W/4 + f*W/(2*n)); bx >= 0 && bx < W/8 && y >= H/3 && y < H/3+H/8 {
						v = 40
					}
					data[3*(y*W+x)], data[3*(y*W+x)+1], data[3*(y*W+x)+2] = byte(max(0, min(255, v))), cb, cr
					continue
				}
				p := src.Pix[min(H-1, y+f)*src.Stride+min(W-1, x+f)*4:]
				yy, cb, cr := color.RGBToYCbCr(p[0], p[1], p[2])
				data[3*(y*W+x)], data[3*(y*W+x)+1], data[3*(y*W+x)+2] = byte(min(255, int(yy)+2*f)), cb, cr
			}
		}
		enc, err := e.Encode(codec.Frame{Data: data, Width: W, Height: H}, cols, rows)
		check(err)
		if enc == nil {
			continue
		}
		tf, err := d.Decode(enc)
		check(err)
		if !same(e.Expected(cols, rows), tf) {
			fmt.Fprintf(os.Stderr, "frame %d: the decoded frame differs from the encoder's\n", f)
			os.Exit(1)
		}
		total += len(enc)
		t := byte(255)
		if len(enc) > 4 && string(enc[:4]) == codec.PayloadMagic {
			t = enc[4]
		}
		types[t]++
	}
	fmt.Printf("  sequence of %d frames: %d B, frame types %v all decoded as encoded\n", n, total, types)
}

func same(a, b *codec.TextFrame) bool {
	return string(a.Glyphs) == string(b.Glyphs) && string(a.FgYCbCr) == string(b.FgYCbCr) && string(a.BgYCbCr) == string(b.BgYCbCr)
}

// bilinear enlarges src to w x h (pixel centres aligned).
func bilinear(src *image.RGBA, w, h int) *image.RGBA {
	sw, sh := src.Bounds().Dx(), src.Bounds().Dy()
	dst := image.NewRGBA(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		fy := (float64(y)+0.5)*float64(sh)/float64(h) - 0.5
		y0 := int(math.Floor(fy))
		ty := fy - float64(y0)
		y0c, y1c := max(0, min(sh-1, y0)), max(0, min(sh-1, y0+1))
		for x := 0; x < w; x++ {
			fx := (float64(x)+0.5)*float64(sw)/float64(w) - 0.5
			x0 := int(math.Floor(fx))
			tx := fx - float64(x0)
			x0c, x1c := max(0, min(sw-1, x0)), max(0, min(sw-1, x0+1))
			for c := 0; c < 3; c++ {
				a := float64(src.Pix[y0c*src.Stride+x0c*4+c])*(1-tx) + float64(src.Pix[y0c*src.Stride+x1c*4+c])*tx
				b := float64(src.Pix[y1c*src.Stride+x0c*4+c])*(1-tx) + float64(src.Pix[y1c*src.Stride+x1c*4+c])*tx
				dst.Pix[y*dst.Stride+x*4+c] = byte(math.Round(a*(1-ty) + b*ty))
			}
			dst.Pix[y*dst.Stride+x*4+3] = 255
		}
	}
	return dst
}

// psnr is the PSNR of b against a over R, G and B.
func psnr(a, b *image.RGBA) float64 {
	var se float64
	n := 0
	for y := 0; y < a.Bounds().Dy(); y++ {
		for x := 0; x < a.Bounds().Dx(); x++ {
			for c := 0; c < 3; c++ {
				d := float64(a.Pix[y*a.Stride+x*4+c]) - float64(b.Pix[y*b.Stride+x*4+c])
				se += d * d
				n++
			}
		}
	}
	return 10 * math.Log10(255*255/(se/float64(n)))
}

func check(err error) {
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}
