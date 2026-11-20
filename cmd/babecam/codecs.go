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
		&smoothVideo{},
		&glyphClassic{label: "Classic"}, // the classic mode as BabeCam's
		&glyphClassic{label: "Classic (видео)", video: true},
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
		&qoiCodec{},
	}, videoCodecs()...)
}

// babeCodec is our coder: -smooth (with or without the text network) or the
// classic mode.
type babeCodec struct {
	label  string
	smooth bool
	enc    *classic.Encoder
	dec    *classic.Decoder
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
	return &babeCodec{label: label, smooth: smooth, enc: e, dec: d}
}

func (c *babeCodec) name() string { return c.label }

func (c *babeCodec) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	if c.smooth {
		smoothSwitches.apply(c.enc, c.dec)
	}
	b, err := c.enc.Encode(frame, q, false)
	if err != nil {
		return nil, 0, err
	}
	im, err := c.dec.Decode(b, false)
	return im, len(b), err
}

// smoothVideo is -smooth as video (classic.VideoEncoder): the first frame
// alone, every other against the one before as the decoder shows it, its
// blocks copying it where the picture stands still. What is shown is the
// separate decoder's, from the stream alone.
//
// Through a simulated path (netChoice) it goes as smoothNet: frames lost,
// the quality and the frames' rate down to what the path takes.
type smoothVideo struct {
	opts  smoothOpts // the window's switches the coders were made with
	enc   *classic.VideoEncoder
	dec   *classic.VideoDecoder
	net   *smoothNet
	netSc int
	src   []byte // the luma of the camera frame shown
}

func (c *smoothVideo) name() string {
	return "Babe smooth (видео: блоки копируют прошлый кадр)"
}

func (c *smoothVideo) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	if c.opts != smoothSwitches {
		// Afresh, from a keyframe: frames on the way were coded the other
		// way.
		c.opts, c.enc, c.dec, c.net = smoothSwitches, nil, nil, nil
	}
	if netChoice > 0 {
		if c.net == nil || c.netSc != netChoice {
			c.net, c.netSc = newSmoothNet(&netScenarios[netChoice]), netChoice
		}
		im, n, src, err := c.net.frame(frame, q)
		if err != nil || im == nil {
			return nil, n, err
		}
		c.src = src
		return im, n, nil
	}
	c.net = nil
	c.src = frame.Y
	if c.enc == nil {
		e, _ := newSmoothCoders()
		_, d := newSmoothCoders()
		_, d2 := newSmoothCoders()
		c.enc, c.dec = classic.NewVideoEncoder(e, d), classic.NewVideoDecoder(d2)
	}
	b, _, _, _, err := c.enc.Encode(frame, q)
	if err != nil {
		return nil, 0, err
	}
	if _, _, _, _, _, err := c.dec.Decode(b); err != nil {
		return nil, 0, err
	}
	out, err := c.dec.Picture() // a new image: the window may still show the one before
	return out, len(b), err
}

// source is the luma of the camera frame the picture shown was made of.
func (c *smoothVideo) source() []byte { return c.src }

// netStatus is the simulated path and the call, "" without one.
func (c *smoothVideo) netStatus() string {
	if c.net == nil {
		return ""
	}
	return c.net.status()
}

// newSmoothCoders are -smooth's encoder and decoder (as the CLI's, without
// the text network: the video copies only outside its cells).
// smoothOpts are the window's switches for the -smooth coders: film grain
// (-grain: a model coded, laid by the decoder).
type smoothOpts struct{ grain bool }

// smoothSwitches is the window's, set by the camera's loop before each
// frame.
var smoothSwitches smoothOpts

// apply sets the switches on a -smooth encoder and decoder.
func (o smoothOpts) apply(e *classic.Encoder, d *classic.Decoder) {
	e.BlendGrain = o.grain
}

func newSmoothCoders() (*classic.Encoder, *classic.Decoder) {
	e := classic.NewEncoder()
	d := classic.NewDecoder()
	e.SparseCorners, e.LargeGradients, e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true, true, true
	e.CornerMinSize = 5
	e.GlyphDownscaleAuto, e.PatternLines = true, true
	e.BTCLeaves, e.BTCFine, e.Fast, e.Blend = true, true, true, true
	d.Smooth = true
	smoothSwitches.apply(e, d)
	return e, d
}

// glyphClassic is the classic mode on its ladder (classic.Ladder): Say's
// cells at q0-q42, the classic mode's q15-q99 above. Glyph tiles and predicted values (-cglyph -cpred) were dropped
// from the classic part: from its q15 they saved 3-8% for twice the time.
// As video, the cells go as Say's video (sayCodec: the cell hold, change
// frames, the simulated path), the classic part as the classic mode's
// video (classic.ClassicVideoEncoder: a keyframe, then the changed tiles;
// through the simulated path still a picture a frame).
type glyphClassic struct {
	label string
	video bool
	mode  string // the last frame's: the cells, or the classic quality and the chroma's
	enc   *classic.Encoder
	dec   *classic.Decoder
	cells *sayCodec // video: Say's cells while the ladder is on them (nil above)
	src   []byte    // the luma of the frame the picture shown was made of
	cv    *classic.ClassicVideoEncoder
	cvd   *classic.ClassicVideoDecoder
	shown *image.RGBA // the classic video's picture, copied
}

// classicFrom0 is the classic quality BabeCam's Classic takes at ladder
// step q (43-99): the classic mode from its q0 (the ladder's own from q15),
// to see its bottom.
func classicFrom0(q int) int {
	const from = 43 // the ladder's first classic step (classic.Ladder)
	return int(math.Round(float64(q-from) * 99 / float64(99-from)))
}

// runVideo codes the frame as the classic mode's video at its quality q.
func (c *glyphClassic) runVideo(frame *image.YCbCr, q int) (*image.RGBA, int, error) {
	c.cells, c.src = nil, frame.Y
	if c.cv == nil {
		c.cv = classic.NewClassicVideoEncoder(c.enc)
		c.cvd = classic.NewClassicVideoDecoder(classic.NewDecoder())
	}
	b, err := c.cv.Encode(frame, q)
	if err != nil {
		return nil, 0, err
	}
	if b != nil {
		if err := c.cvd.Decode(b); err != nil {
			return nil, 0, err
		}
	}
	p := c.cvd.Picture()
	if c.shown == nil || c.shown.Rect != p.Rect {
		c.shown = image.NewRGBA(p.Rect)
	}
	copy(c.shown.Pix, p.Pix)
	return c.shown, len(b), nil
}

// stream: the video's cells go through the simulated path as Say's stream.
func (c *glyphClassic) stream() bool { return c.cells != nil }

// source is the luma of the camera frame the picture shown was made of.
func (c *glyphClassic) source() []byte {
	if c.cells != nil {
		return c.cells.source()
	}
	return c.src
}

// netStatus is the simulated path and the call, "" without one.
func (c *glyphClassic) netStatus() string {
	if c.cells != nil {
		return c.cells.netStatus()
	}
	return ""
}

func (c *glyphClassic) name() string { return c.label + c.mode }

func (c *glyphClassic) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	if c.enc == nil {
		c.enc, c.dec = classic.NewEncoder(), classic.NewDecoder()
		c.enc.ClassicLadder = true
	}
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	if s, inner := classic.Ladder(q, w, h); s > 0 {
		cols, rows := classic.SayGrid(w, h, s)
		c.mode = fmt.Sprintf(" (Say, %d×%d клеток)", cols, rows)
		if c.video {
			if c.cells == nil {
				c.cells = &sayCodec{video: true} // a keyframe first
			}
			return c.cells.runGrid(frame, cols, rows)
		}
	} else {
		if q < 100 {
			inner = classicFrom0(q)
		}
		c.mode = fmt.Sprintf(" (q%d)", inner)
		if c.video {
			return c.runVideo(frame, inner)
		}
		// The classic part at its own quality (from q0, not the ladder's).
		c.cells, c.src = nil, frame.Y
		c.enc.ClassicLadder = false
		b, err := c.enc.Encode(frame, inner, false)
		c.enc.ClassicLadder = true
		if err != nil {
			return nil, 0, err
		}
		im, err := c.dec.Decode(b, false)
		if err != nil {
			return nil, 0, err
		}
		return toRGBA(im), len(b), nil
	}
	c.cells, c.src = nil, frame.Y
	b, err := c.enc.Encode(frame, q, false)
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
// periodic keyframes (one at the start), the cell hold at 13 (a cell keeps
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
	src        []byte // the luma of the camera frame shown
	// video through a simulated path (netChoice): the scenario, the call
	net      *sayNet
	netSc    int
	netBands int // bandChoice
}

// netChoice is the network menu's scenario (netScenarios; 0: none), set by
// the camera's loop before each frame.
var netChoice int

// Say's own settings (network/udp/video.go): the cell hold and the longest
// time between two video datagrams.
const (
	sayShapeHold = 13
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
	return c.runGrid(frame, cols, rows)
}

// runGrid codes the frame as cols x rows cells.
func (c *sayCodec) runGrid(frame *image.YCbCr, cols, rows int) (*image.RGBA, int, error) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	if c.video && netChoice > 0 {
		return c.runNet(frame, cols, rows)
	}
	c.net = nil
	c.src = frame.Y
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
	c.pack(frame)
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
	c.last = drawCells(tf, w, h)
	return c.last, len(b), nil
}

// pack puts the frame into c.data as Say's packed Y Cb Cr.
func (c *sayCodec) pack(frame *image.YCbCr) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	if cap(c.data) < 3*w*h {
		c.data = make([]byte, 3*w*h)
	}
	c.data = c.data[:3*w*h]
	for i := 0; i < w*h; i++ {
		c.data[3*i], c.data[3*i+1], c.data[3*i+2] = frame.Y[i], frame.Cb[i], frame.Cr[i]
	}
}

// runNet sends the frame through the simulated path and returns what the
// receiver shows; the bytes are the codec's sent.
func (c *sayCodec) runNet(frame *image.YCbCr, cols, rows int) (*image.RGBA, int, error) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	if c.net == nil || c.netSc != netChoice || c.netBands != bandChoice || cols != c.cols || rows != c.rows {
		c.net, c.netSc, c.netBands, c.cols, c.rows = newSayNet(&netScenarios[netChoice], cols, rows), netChoice, bandChoice, cols, rows
		c.enc, c.last = nil, nil
	}
	c.pack(frame)
	im, n, src, err := c.net.frame(say.Frame{Data: c.data, Width: w, Height: h}, frame.Y)
	if err != nil || im == nil {
		return nil, n, err
	}
	c.src = src
	return im, n, nil
}

// source is the luma of the camera frame the picture shown was made of.
func (c *sayCodec) source() []byte { return c.src }

// netStatus is the simulated path and the call, "" without one.
func (c *sayCodec) netStatus() string {
	if c.net == nil {
		return ""
	}
	return c.net.status()
}

// drawCells draws the cells as pixels, stretched to w x h (nearest).
func drawCells(tf *say.TextFrame, w, h int) *image.RGBA {
	out := image.NewRGBA(image.Rect(0, 0, w, h))
	drawCellsInto(out, tf, 0, h)
	return out
}

// drawCellsInto draws the cells stretched over rows y0 to y1 of out, its
// whole width (nearest).
func drawCellsInto(out *image.RGBA, tf *say.TextFrame, y0, y1 int) {
	cps := say.GlyphCodepoints()
	w, h := out.Rect.Dx(), y1-y0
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
			o := (y0+y)*out.Stride + 4*x
			out.Pix[o], out.Pix[o+1], out.Pix[o+2], out.Pix[o+3] = r, g, bb, 255
		}
	}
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
