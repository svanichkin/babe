package main

import (
	"bufio"
	"bytes"
	"fmt"
	"image"
	"image/color"
	"image/draw"
	"image/jpeg"
	"image/png"
	"io"
	"math"
	"os"
	"os/exec"
	"path/filepath"
	"time"

	"github.com/svanichkin/Babe/classic"
	say "github.com/svanichkin/Babe/third_party/saycodec"
	"github.com/xfmoulet/qoi"
)

// A codec compresses a camera frame at a quality (0-100) and draws it back:
// the decoded picture and the size of the compressed frame in bytes.
type codec interface {
	name() string
	run(frame *image.YCbCr, rgba *image.RGBA, quality int) (*image.RGBA, int, error)
}

// codecs is the list the window offers, in its order.
func codecs() []codec {
	return append([]codec{
		newBabe("Babe smooth", true, true),
		newBabe("Babe smooth, no text network", true, false),
		newBabe("Babe classic", false, false),
		&glyphClassic{label: "Babe classic + Say"},
		&jpegCodec{},
		&toolCodec{label: "WebP (cwebp -m 4)", ext: "webp", in: "ppm", out: "ppm",
			enc: func(q int, src, dst string) []string {
				return []string{"cwebp", "-quiet", "-m", "4", "-q", fmt.Sprint(q), src, "-o", dst}
			},
			dec: func(src, dst string) []string { return []string{"dwebp", "-quiet", src, "-ppm", "-o", dst} }},
		&toolCodec{label: "AVIF (avifenc -s 8, 4:4:4)", ext: "avif", in: "png", out: "png",
			enc: func(q int, src, dst string) []string {
				return []string{"avifenc", "-q", fmt.Sprint(q), "-s", "8", "-y", "444", src, dst}
			},
			dec: func(src, dst string) []string { return []string{"avifdec", src, dst} }},
		&toolCodec{label: "HEIC (heif-enc)", ext: "heic", in: "png", out: "png",
			enc: func(q int, src, dst string) []string {
				return []string{"heif-enc", "-q", fmt.Sprint(q), "-o", dst, src}
			},
			dec: func(src, dst string) []string { return []string{"heif-dec", src, dst} }},
		&toolCodec{label: "JPEG XL (cjxl -e 3)", ext: "jxl", in: "ppm", out: "ppm",
			enc: func(q int, src, dst string) []string {
				return []string{"cjxl", src, dst, "-q", fmt.Sprint(max(1, q)), "-e", "3", "--quiet"}
			},
			dec: func(src, dst string) []string { return []string{"djxl", src, dst, "--quiet"} }},
		&sayCodec{},
		&sayCodec{video: true},
		&qoiCodec{},
	}, videoCodecs()...)
}

// babeCodec is our coder: -smooth (with or without the text network) or the
// classic mode.
type babeCodec struct {
	label string
	enc   *classic.Encoder
	dec   *classic.Decoder
}

func newBabe(label string, smooth, textNN bool) *babeCodec {
	e := classic.NewEncoder()
	d := classic.NewDecoder()
	if smooth {
		// As the CLI's -smooth; q100 takes its lossless path.
		e.SparseCorners, e.LargeGradients, e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true, true, true
		e.CornerMinSize = 5
		e.GlyphDownscaleAuto, e.PatternLines = true, true
		e.BTCLeaves, e.BTCFine, e.Fast, e.Blend = true, true, true, true
		e.TextNN = textNN
		d.Smooth = true
	}
	return &babeCodec{label: label, enc: e, dec: d}
}

func (c *babeCodec) name() string { return c.label }

func (c *babeCodec) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	b, err := c.enc.Encode(frame, q, false)
	if err != nil {
		return nil, 0, err
	}
	im, err := c.dec.Decode(b, false)
	return im, len(b), err
}

// glyphClassic is Say's cells below and the classic mode above: Say's own
// cell coder (-csay) over q0-q11, from sayMinCells cells at q0 to the
// picture's own 4x8 blocks at q11 (160x60 on 640x480, within Say's 160x80),
// the number of cells growing by the same ratio each step (88x36 on
// 352x288: 16x32 pixel cells at q0); never finer than the picture's pixels:
// finer cells cost up to twice the time and, past 2.8x5.6 pixels, lost to
// classic at the same size. From q12 the classic mode from its q4 (its q3
// is below Say's 4x8 by PSNR), the chroma held back (chromaQuality). On
// camera frames Say goes from 330 B a frame to 2.8 KB, classic picks up at
// 4 KB. Glyph tiles and predicted values (-cglyph -cpred) were dropped from
// the classic part: from its q15 they saved 3-8% for twice the time. The
// scale is this window's; the codec has the keys.
const saySteps = 12

// sayMinCells is the cells at q0 on any picture: the smallest file about
// the same at any size (330 B on camera frames).
const sayMinCells = 200

// sayScale is the scale of Say's cells (Encoder.ClassicSay) at q of
// 0..saySteps-1 on a w x h picture.
func sayScale(q, w, h int) float64 {
	cols, rows := classic.SayGrid(w, h, 1)
	full := float64(cols * rows)
	lo := min(full, sayMinCells)
	cells := lo * math.Pow(full/lo, float64(q)/float64(saySteps-1))
	return max(1, math.Sqrt(float64(w*h)/(32*cells)))
}

// classicFrom is the classic quality the scale takes up after Say's cells.
const classicFrom = 4

// chromaFrom is the classic quality whose chroma chromaQuality holds.
const chromaFrom = 15

// chromaQuality is the chroma's quality under the classic quality q
// (Encoder.ClassicChromaQ): from chromaFrom to q40 the classic mode's
// bytes went to the chroma alone (to 52 dB on camera frames, the luma at
// 36-37), so the chroma stays at chromaFrom's (41 dB) while the luma
// climbs to 41 dB at q40, then catches up by q70 (the chroma's step is
// the finest from its q24 on: above, the classic mode as it is). At q30
// on camera frames 13.3 KB instead of 21.7, the luma the same.
func chromaQuality(q int) int {
	return min(q, chromaFrom+max(0, (q-40)*(24-chromaFrom)/30))
}

type glyphClassic struct {
	label string
	mode  string // the last frame's: the size and the codec's quality
	enc   *classic.Encoder
	dec   *classic.Decoder
}

func (c *glyphClassic) name() string { return c.label + c.mode }

func (c *glyphClassic) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	if c.enc == nil {
		c.enc, c.dec = classic.NewEncoder(), classic.NewDecoder()
	}
	e := c.enc
	inner := 0
	e.ClassicSay, e.ClassicChromaQ = 0, 0
	if q >= saySteps {
		n := saySteps
		inner = classicFrom + int(math.Round(float64(q-n)*float64(100-classicFrom)/float64(100-n)))
		e.ClassicChromaQ = chromaQuality(inner)
		c.mode = fmt.Sprintf(" (q%d, цвет q%d)", inner, e.ClassicChromaQ)
	} else {
		r := frame.Rect
		s := sayScale(max(0, q), r.Dx(), r.Dy())
		e.ClassicSay = s
		cols, rows := classic.SayGrid(r.Dx(), r.Dy(), s)
		c.mode = fmt.Sprintf(" (Say, %d×%d клеток)", cols, rows)
	}
	b, err := e.Encode(frame, inner, false)
	if err != nil {
		return nil, 0, err
	}
	im, err := c.dec.Decode(b, false)
	if err != nil {
		return nil, 0, err
	}
	return toRGBA(im), len(b), nil
}

type jpegCodec struct{ buf bytes.Buffer }

func (c *jpegCodec) name() string { return "JPEG (Go)" }

func (c *jpegCodec) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	c.buf.Reset()
	if err := jpeg.Encode(&c.buf, frame, &jpeg.Options{Quality: max(1, q)}); err != nil {
		return nil, 0, err
	}
	n := c.buf.Len()
	im, err := jpeg.Decode(&c.buf)
	if err != nil {
		return nil, 0, err
	}
	return toRGBA(im), n, nil
}

type qoiCodec struct{ buf bytes.Buffer }

func (c *qoiCodec) name() string { return "QOI (lossless; quality ignored)" }

func (c *qoiCodec) run(_ *image.YCbCr, rgba *image.RGBA, _ int) (*image.RGBA, int, error) {
	c.buf.Reset()
	if err := qoi.Encode(&c.buf, rgba); err != nil {
		return nil, 0, err
	}
	n := c.buf.Len()
	im, err := qoi.Decode(&c.buf)
	if err != nil {
		return nil, 0, err
	}
	return toRGBA(im), n, nil
}

// toolCodec runs an encoder and a decoder program on files in a scratch
// directory (formats by extension: ppm or png).
type toolCodec struct {
	label, ext, in, out string
	enc                 func(q int, src, dst string) []string
	dec                 func(src, dst string) []string
	dir                 string
}

func (c *toolCodec) name() string { return c.label }

func (c *toolCodec) run(_ *image.YCbCr, rgba *image.RGBA, q int) (*image.RGBA, int, error) {
	if c.dir == "" {
		// One folder per codec, the same in every run: nothing piles up.
		d := filepath.Join(os.TempDir(), "babecam", c.ext)
		if err := os.MkdirAll(d, 0o700); err != nil {
			return nil, 0, err
		}
		c.dir = d
	}
	src := filepath.Join(c.dir, "in."+c.in)
	cmp := filepath.Join(c.dir, "frame."+c.ext)
	dst := filepath.Join(c.dir, "out."+c.out)
	if err := writeImage(src, rgba); err != nil {
		return nil, 0, err
	}
	if err := runTool(c.enc(q, src, cmp)); err != nil {
		return nil, 0, err
	}
	st, err := os.Stat(cmp)
	if err != nil {
		return nil, 0, err
	}
	if err := runTool(c.dec(cmp, dst)); err != nil {
		return nil, 0, err
	}
	im, err := readImage(dst)
	if err != nil {
		return nil, 0, err
	}
	return toRGBA(im), int(st.Size()), nil
}

// toolDirs are searched after PATH: an app started from the Finder gets
// only /usr/bin:/bin:/usr/sbin:/sbin, without Homebrew's or MacPorts'.
var toolDirs = []string{"/opt/homebrew/bin", "/usr/local/bin", "/opt/local/bin"}

// lookTool finds a program in PATH or toolDirs.
func lookTool(name string) (string, error) {
	p, err := exec.LookPath(name)
	if err == nil {
		return p, nil
	}
	for _, d := range toolDirs {
		c := filepath.Join(d, name)
		if st, e := os.Stat(c); e == nil && !st.IsDir() && st.Mode()&0o111 != 0 {
			return c, nil
		}
	}
	return "", fmt.Errorf("%s not found (brew install webp libavif libheif jpeg-xl)", name)
}

func runTool(args []string) error {
	path, err := lookTool(args[0])
	if err != nil {
		return err
	}
	cmd := exec.Command(path, args[1:]...)
	var errb bytes.Buffer
	cmd.Stderr = &errb
	if err := cmd.Run(); err != nil {
		return fmt.Errorf("%s: %v %s", args[0], err, bytes.TrimSpace(errb.Bytes()))
	}
	return nil
}

// sayCodec is Say's terminal codec: cells of 4x8 pixels, a glyph and two
// colours each; the quality sets the cells' size (the most cells Say allows
// at q100, three times fewer across at q0). As pictures every frame is coded
// alone (a new encoder and decoder: a keyframe, nothing kept from the frames
// before). As video it is sent as Say sends it (network/udp in Say): no
// periodic keyframes (one at the start), the cell hold at 10 (a cell keeps
// its glyph and colours while it changes less: the camera's noise is no
// change), change frames carrying only the changed cells and palette
// entries, and a frame without a changed cell not sent at all, but one at
// least every sayHeartbeat.
type sayCodec struct {
	video      bool
	enc        *say.Encoder
	dec        *say.Decoder
	cols, rows int
	data       []byte
	last       *image.RGBA // video: the picture shown, kept while nothing is sent
	lastSent   time.Time
}

// Say's own settings (network/udp/video.go): the cell hold and the longest
// time between two video datagrams.
const (
	sayShapeHold = 10
	sayHeartbeat = 200 * time.Millisecond
)

func (c *sayCodec) name() string {
	if c.video {
		return "Say (terminal cells, video)"
	}
	return "Say (terminal cells, pictures)"
}

func (c *sayCodec) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	kmin := max(1.0, float64(w)/(4*say.MaxFrameCols), float64(h)/(8*say.MaxFrameRows))
	k := kmin * (1 + 2*float64(100-q)/100)
	cols, rows := max(1, min(say.MaxFrameCols, int(float64(w)/(4*k)))), max(1, min(say.MaxFrameRows, int(float64(h)/(8*k))))
	if !c.video || c.enc == nil || cols != c.cols || rows != c.rows {
		c.enc, c.dec, c.cols, c.rows = say.NewEncoder(false, 0, 0, false), say.NewDecoder(), cols, rows
		c.last = nil
		if c.video {
			c.enc.SetShapeHold(sayShapeHold)
		}
	}
	if c.video {
		c.enc.SetSkipEmpty(c.last != nil && time.Since(c.lastSent) < sayHeartbeat)
	}
	if cap(c.data) < 3*w*h {
		c.data = make([]byte, 3*w*h)
	}
	c.data = c.data[:3*w*h]
	for i := 0; i < w*h; i++ {
		c.data[3*i], c.data[3*i+1], c.data[3*i+2] = frame.Y[i], frame.Cb[i], frame.Cr[i]
	}
	b, err := c.enc.Encode(say.Frame{Data: c.data, Width: w, Height: h}, cols, rows)
	if err != nil {
		return nil, 0, err
	}
	if b == nil {
		return c.last, 0, nil // nothing changed: nothing sent
	}
	c.lastSent = time.Now()
	tf, err := c.dec.Decode(b)
	if err != nil {
		return nil, 0, err
	}
	// The cells as pixels, stretched to the frame (nearest).
	cps := say.GlyphCodepoints()
	out := image.NewRGBA(image.Rect(0, 0, w, h))
	cw, ch := tf.Cols*4, tf.Rows*8
	for y := 0; y < h; y++ {
		sy := y * ch / h
		for x := 0; x < w; x++ {
			sx := x * cw / w
			i := (sy/8)*tf.Cols + sx/4
			pat, _ := say.GlyphPattern(cps[tf.Glyphs[i]])
			px := tf.BgYCbCr[3*i:]
			if pat&(1<<(31-((sy%8)*4+sx%4))) != 0 {
				px = tf.FgYCbCr[3*i:]
			}
			r, g, bb := color.YCbCrToRGB(px[0], px[1], px[2])
			o := y*out.Stride + 4*x
			out.Pix[o], out.Pix[o+1], out.Pix[o+2], out.Pix[o+3] = r, g, bb, 255
		}
	}
	c.last = out
	return out, len(b), nil
}

// writeImage writes rgba as PPM or PNG by the file's extension.
func writeImage(path string, rgba *image.RGBA) error {
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	w := bufio.NewWriterSize(f, 1<<20)
	if filepath.Ext(path) == ".ppm" {
		b := rgba.Rect
		fmt.Fprintf(w, "P6\n%d %d\n255\n", b.Dx(), b.Dy())
		row := make([]byte, 3*b.Dx())
		for y := 0; y < b.Dy(); y++ {
			p := rgba.Pix[y*rgba.Stride:]
			for x := 0; x < b.Dx(); x++ {
				row[3*x], row[3*x+1], row[3*x+2] = p[4*x], p[4*x+1], p[4*x+2]
			}
			w.Write(row)
		}
	} else {
		e := png.Encoder{CompressionLevel: png.BestSpeed}
		if err := e.Encode(w, rgba); err != nil {
			f.Close()
			return err
		}
	}
	if err := w.Flush(); err != nil {
		f.Close()
		return err
	}
	return f.Close()
}

// readImage reads a PPM (P6, 8 bits) or PNG.
func readImage(path string) (image.Image, error) {
	f, err := os.Open(path)
	if err != nil {
		return nil, err
	}
	defer f.Close()
	r := bufio.NewReaderSize(f, 1<<20)
	if filepath.Ext(path) != ".ppm" {
		return png.Decode(r)
	}
	var w, h, mx int
	if _, err := fmt.Fscanf(r, "P6\n%d %d\n%d", &w, &h, &mx); err != nil {
		return nil, err
	}
	if _, err := r.ReadByte(); err != nil { // the single whitespace after the header
		return nil, err
	}
	if mx != 255 {
		return nil, fmt.Errorf("%s: %d-bit PPM", path, mx)
	}
	im := image.NewRGBA(image.Rect(0, 0, w, h))
	row := make([]byte, 3*w)
	for y := 0; y < h; y++ {
		if _, err := io.ReadFull(r, row); err != nil {
			return nil, err
		}
		p := im.Pix[y*im.Stride:]
		for x := 0; x < w; x++ {
			p[4*x], p[4*x+1], p[4*x+2], p[4*x+3] = row[3*x], row[3*x+1], row[3*x+2], 255
		}
	}
	return im, nil
}

func toRGBA(im image.Image) *image.RGBA {
	if r, ok := im.(*image.RGBA); ok && r.Rect.Min == (image.Point{}) {
		return r
	}
	b := im.Bounds()
	out := image.NewRGBA(image.Rect(0, 0, b.Dx(), b.Dy()))
	draw.Draw(out, out.Rect, im, b.Min, draw.Src)
	return out
}
