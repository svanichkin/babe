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
	"os"
	"os/exec"
	"path/filepath"
	"time"

	"github.com/svanichkin/Babe/pkg/babe"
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
		&splitVideo{},
		newBabe("Split (фото)", true, true),
		&sayCodec{video: true},
		&sayCodec{},
		&blockVideo{},
		&pyrVideo{}, // lossless video with a recursive block dictionary
		&regionVideo{},
		&anchorHashVideo{}, // the anchors' scheme with hashes (internal/anchorhash), as sent
		&brushPhoto{},      // a frame painted with brushes, no grid (internal/brushpaint), seconds a frame
		newBabe("Block (фото)", false, false), // the block mode's own quality, no text cells below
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

// babeCodec is our coder: split (with or without the text network) or the
// block mode.
type babeCodec struct {
	label  string
	smooth bool
	enc    *babe.Encoder
	dec    *babe.Decoder
}

func newBabe(label string, smooth, textNN bool) *babeCodec {
	e := babe.NewEncoder()
	d := babe.NewDecoder()
	if smooth {
		// As the CLI's split; q100 takes its lossless path.
		e.Mode = babe.ModeSplit
		e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
		e.BTCLeaves, e.BTCFine, e.Fast, e.Blend = true, true, true, true
		e.TextNN = textNN
	} else {
		countCells(e) // the block mode's cells (cells.go)
	}
	return &babeCodec{label: label, smooth: smooth, enc: e, dec: d}
}

func (c *babeCodec) name() string { return c.label }

// runNative is run with the picture as the decoder holds it
// (Decoder.DecodeNative): Y, Cb and Cr planes the window's GPU converts as
// it draws, or the RGBA. Either is the decoder's own until its next frame.
func (c *babeCodec) runNative(frame *image.YCbCr, q int) (image.Image, int, error) {
	if c.smooth {
		splitSwitches.apply(c.enc, c.dec)
	}
	b, err := c.enc.Encode(frame, q, false)
	if err != nil {
		return nil, 0, err
	}
	im, err := c.dec.DecodeNative(b)
	return im, len(b), err
}

func (c *babeCodec) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	if c.smooth {
		splitSwitches.apply(c.enc, c.dec)
	}
	b, err := c.enc.Encode(frame, q, false)
	if err != nil {
		return nil, 0, err
	}
	im, err := c.dec.Decode(b, false)
	return im, len(b), err
}

// splitVideo is split as video (babe.SplitVideoEncoder): the first frame
// alone, every other against the one before as the decoder shows it, its
// blocks copying it where the picture stands still. What is shown is the
// separate decoder's, from the stream alone.
//
// Through a simulated path (netChoice) it goes as splitNet: frames lost,
// the quality and the frames' rate down to what the path takes.
type splitVideo struct {
	opts  splitOpts // the window's switches the coders were made with
	enc   *babe.SplitVideoEncoder
	dec   *babe.SplitVideoDecoder
	net   *splitNet
	netSc int
	src   []byte      // the luma of the camera frame shown
	shown *image.RGBA // last picture, reused when no frame is sent
	// native: the last picture as the decoder holds it (runNative).
	native image.Image
	// noRefresh: no refresh after a motion (the comparison's other side).
	noRefresh bool
}

func (c *splitVideo) name() string {
	return "Split (видео)"
}

func (c *splitVideo) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	if c.opts != splitSwitches {
		// Afresh, from a keyframe: frames on the way were coded the other
		// way.
		c.opts, c.enc, c.dec, c.net, c.shown = splitSwitches, nil, nil, nil, nil
	}
	if netChoice > 0 {
		if c.net == nil || c.netSc != netChoice {
			c.net, c.netSc = newSplitNet(&netScenarios[netChoice]), netChoice
		}
		im, n, src, err := c.net.frame(frame, q)
		if err != nil || im == nil {
			return nil, n, err
		}
		c.src = src
		return im, n, nil
	}
	b, err := c.code(frame, q)
	if err != nil || len(b) == 0 {
		return c.shown, 0, err
	}
	c.shown, err = c.dec.Picture() // a new image: the window may still show the one before
	c.native = nil
	return c.shown, len(b), err
}

// code codes frame (without a simulated path) and decodes it (nothing:
// the frame skipped, the picture shown stays).
func (c *splitVideo) code(frame *image.YCbCr, q int) ([]byte, error) {
	c.net = nil
	c.src = frame.Y
	if c.enc == nil {
		e, _ := newSplitCoders()
		_, d := newSplitCoders()
		_, d2 := newSplitCoders()
		c.enc, c.dec = babe.NewSplitVideoEncoder(e, d), babe.NewSplitVideoDecoder(d2)
		c.enc.SkipUnchanged = true
		c.enc.NoRefresh = c.noRefresh
	}
	b, _, _, _, err := c.enc.Encode(frame, q)
	if err != nil || len(b) == 0 {
		return nil, err
	}
	if _, _, _, _, _, err := c.dec.Decode(b); err != nil {
		return nil, err
	}
	return b, nil
}

// runNative is run handing the picture over as the decoder holds it
// (SplitVideoDecoder.PictureNative): its planes the window's GPU converts,
// or the RGBA. No simulated path (processNative).
func (c *splitVideo) runNative(frame *image.YCbCr, q int) (image.Image, int, error) {
	if c.opts != splitSwitches {
		c.opts, c.enc, c.dec, c.net, c.shown, c.native = splitSwitches, nil, nil, nil, nil, nil
	}
	b, err := c.code(frame, q)
	if err != nil {
		return nil, 0, err
	}
	if len(b) == 0 {
		if c.native == nil && c.shown != nil {
			return c.shown, 0, nil
		}
		return c.native, 0, nil // the decoder's planes: no Decode since
	}
	c.native, err = c.dec.PictureNative()
	c.shown = nil
	return c.native, len(b), err
}

// source is the luma of the camera frame the picture shown was made of.
func (c *splitVideo) source() []byte { return c.src }

// netStatus is the simulated path and the call, "" without one.
func (c *splitVideo) netStatus() string {
	if c.net == nil {
		return ""
	}
	return c.net.status()
}

// newSplitCoders are split's encoder and decoder (as the CLI's, without
// the text network: the video copies only outside its cells).
// splitOpts are the window's switches for the split coders: film grain
// (-grain: a model coded, laid by the decoder).
type splitOpts struct{ grain bool }

// splitSwitches is the window's, set by the camera's loop before each
// frame.
var splitSwitches splitOpts

// apply sets the switches on a split encoder and decoder.
func (o splitOpts) apply(e *babe.Encoder, d *babe.Decoder) {
	e.BlendGrain = o.grain
}

func newSplitCoders() (*babe.Encoder, *babe.Decoder) {
	e := babe.NewEncoder()
	d := babe.NewDecoder()
	e.Mode = babe.ModeSplit
	e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
	e.BTCLeaves, e.BTCFine, e.Fast, e.Blend = true, true, true, true
	// A camera's video: no screen layer of text cells (it switched itself on
	// for long stretches of a call, no copies under it: call1 at q15 761 ->
	// 88 KiB, q40 1101 -> 317 KiB, PSNR -0.1 to -0.3 dB).
	e.NoScreen = true
	splitSwitches.apply(e, d)
	return e, d
}

// blockVideo is the block mode as video (babe.BlockVideoEncoder:
// a keyframe, then the changed tiles coded or copied), its quality the
// video's ladder (babe.BlockVideoLadder: the block quality, the
// hold and the change tiles' drop together). Through a simulated path it
// goes as blockNet: a frame a datagram, a keyframe asked for after a
// loss.
type blockVideo struct {
	net   *blockNet // through a simulated path (netChoice)
	netSc int
	enc   *babe.BlockVideoEncoder
	dec   *babe.BlockVideoDecoder
	q     int
	src   []byte      // the luma of the frame the picture shown was made of
	shown *image.RGBA // the decoder's picture, copied
	// noRefresh: no refresh after a motion (the comparison's other side).
	noRefresh bool
}

// name: the menu's before the first frame, then with the quality.
func (c *blockVideo) name() string {
	if c.enc == nil {
		return "Block (видео)"
	}
	cq, _, drop := babe.BlockVideoLadder(c.q)
	return fmt.Sprintf("Block (видео, q%d: block q%d, порог %.0f, −%d)", c.q, cq, babe.BlockVideoChangeThreshold(c.q), drop)
}

// source is the luma of the camera frame the picture shown was made of.
func (c *blockVideo) source() []byte { return c.src }

// netStatus is the simulated path and the call, "" without one.
func (c *blockVideo) netStatus() string {
	if c.net == nil {
		return ""
	}
	return c.net.status()
}

// start makes the coders (once).
func (c *blockVideo) start() {
	if c.enc == nil {
		c.enc = babe.NewBlockVideoEncoder(countCells(babe.NewEncoder()))
		c.dec = babe.NewBlockVideoDecoder(babe.NewDecoder())
		c.enc.UseAcknowledgedPalette()
		c.dec.UseAcknowledgedPalette()
		c.enc.Chat = true // the chat mode below q60 (pkg/babe/block_chat.go)
		c.enc.NoRefresh = c.noRefresh
	}
}

func (c *blockVideo) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	c.start()
	c.q, c.src = q, frame.Y
	if netChoice > 0 {
		if c.net == nil || c.netSc != netChoice {
			c.net, c.netSc = newBlockNet(&netScenarios[netChoice]), netChoice
		}
		im, n, src, err := c.net.frame(frame, q)
		if err != nil || im == nil {
			return nil, n, err
		}
		c.src = src
		return im, n, nil
	}
	b, err := c.code(frame, q)
	if err != nil {
		return nil, 0, err
	}
	p := c.dec.Picture()
	if c.shown == nil || c.shown.Rect != p.Rect {
		c.shown = image.NewRGBA(p.Rect)
	}
	copy(c.shown.Pix, p.Pix)
	return c.shown, len(b), nil
}

// code codes frame (without a simulated path) and decodes it.
func (c *blockVideo) code(frame *image.YCbCr, q int) ([]byte, error) {
	c.net = nil
	b, err := c.enc.EncodeLadder(frame, q)
	if err != nil {
		return nil, err
	}
	if b != nil {
		if err := c.dec.Decode(b); err != nil {
			return nil, err
		}
		if err := c.enc.AcknowledgePaletteFrame(b); err != nil {
			return nil, err
		}
	}
	return b, nil
}

// runNative is run handing the frame over as the decoder holds it
// (BlockVideoDecoder.PictureNative): its planes, the window's GPU
// converting them. No simulated path (processNative).
func (c *blockVideo) runNative(frame *image.YCbCr, q int) (image.Image, int, error) {
	c.start()
	c.q, c.src = q, frame.Y
	b, err := c.code(frame, q)
	if err != nil {
		return nil, 0, err
	}
	return c.dec.PictureNative(), len(b), nil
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
	last       *image.RGBA  // video: the picture shown, kept while nothing is sent
	native     *image.YCbCr // runNative's picture: the cells' planes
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
		return "Text (видео)"
	}
	return "Text (фото)"
}

func (c *sayCodec) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	cols, rows := sayGrid(frame, q)
	return c.runGrid(frame, cols, rows)
}

// grid is the cells' grid run codes the frame as at quality q.
func sayGrid(frame *image.YCbCr, q int) (cols, rows int) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	kmin := max(1.0, float64(w)/(4*say.MaxFrameCols), float64(h)/(8*say.MaxFrameRows))
	k := kmin * (1 + 2*float64(100-q)/100)
	return max(1, min(say.MaxFrameCols, int(float64(w)/(4*k)))), max(1, min(say.MaxFrameRows, int(float64(h)/(8*k))))
}

// runNative is run handing the cells over as planes (Y, Cb, Cr as Say
// carries them) that the window's GPU converts. No simulated path
// (processNative).
func (c *sayCodec) runNative(frame *image.YCbCr, q int) (image.Image, int, error) {
	cols, rows := sayGrid(frame, q)
	if c.native == nil {
		c.last = nil // the RGBA path's picture: none to keep showing
	}
	tf, n, err := c.code(frame, cols, rows)
	if err != nil || tf == nil {
		if c.native == nil {
			return nil, n, err // nothing drawn yet
		}
		return c.native, n, err
	}
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	if c.native == nil || c.native.Rect.Dx() != w || c.native.Rect.Dy() != h {
		c.native = image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
	}
	drawCellsYCC(c.native, tf)
	return c.native, n, nil
}

// runGrid codes the frame as cols x rows cells.
func (c *sayCodec) runGrid(frame *image.YCbCr, cols, rows int) (*image.RGBA, int, error) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	if c.video && netChoice > 0 {
		return c.runNet(frame, cols, rows)
	}
	c.native = nil
	tf, n, err := c.code(frame, cols, rows)
	if err != nil || tf == nil {
		return c.last, n, err
	}
	c.last = drawCells(tf, w, h)
	return c.last, n, nil
}

// code codes the frame as cols x rows cells (without a simulated path) and
// decodes it; a nil frame: nothing sent (the video unchanged).
func (c *sayCodec) code(frame *image.YCbCr, cols, rows int) (*say.TextFrame, int, error) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	c.net = nil
	c.src = frame.Y
	if !c.video || c.enc == nil || cols != c.cols || rows != c.rows {
		c.enc, c.dec, c.cols, c.rows = say.NewEncoder(false, 0, 0, false), say.NewDecoder(), cols, rows
		c.last, c.native = nil, nil
		if c.video {
			c.enc.SetShapeHold(sayShapeHold)
		}
	}
	if c.video {
		shown := c.last != nil || c.native != nil
		c.enc.SetSkipEmpty(shown && time.Since(c.lastSent) < sayHeartbeat)
	}
	c.pack(frame)
	b, err := c.enc.Encode(say.Frame{Data: c.data, Width: w, Height: h}, cols, rows)
	if err != nil || b == nil {
		return nil, 0, err // nil: nothing changed, nothing sent
	}
	c.lastSent = time.Now()
	tf, err := c.dec.Decode(b)
	if err != nil {
		return nil, 0, err
	}
	return tf, len(b), nil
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

// drawCells draws the cells as pixels over w x h (drawCellsInto).
func drawCells(tf *say.TextFrame, w, h int) *image.RGBA {
	out := image.NewRGBA(image.Rect(0, 0, w, h))
	drawCellsInto(out, tf, 0, h)
	return out
}

// drawCellsInto draws the cells over rows y0 to y1 of out, its whole width,
// where Say's encoder took them from: it covers the cells' shape with the
// frame and crops the rest (as its buildCellData), so each pixel is the
// cell's pixel its place maps to (nearest); the cropped edges repeat the
// edge cells. (Stretched over the whole frame, the picture was a little
// out of place against the camera's.)
func drawCellsInto(out *image.RGBA, tf *say.TextFrame, y0, y1 int) {
	cps := say.GlyphCodepoints()
	w, h := out.Rect.Dx(), y1-y0
	cw, ch := tf.Cols*4, tf.Rows*8
	scale := max(float64(cw)/float64(w), float64(ch)/float64(h))
	sw, sh := max(1, int(float64(w)*scale)), max(1, int(float64(h)*scale))
	xo, yo := max(0, (sw-cw)/2), max(0, (sh-ch)/2)
	for y := 0; y < h; y++ {
		sy := max(0, min(ch-1, y*sh/h-yo))
		for x := 0; x < w; x++ {
			sx := max(0, min(cw-1, x*sw/w-xo))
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

// drawCellsYCC is drawCellsInto into planes (4:4:4): each pixel the Y, Cb,
// Cr of the cell's pixel its place maps to, unconverted.
func drawCellsYCC(out *image.YCbCr, tf *say.TextFrame) {
	cps := say.GlyphCodepoints()
	w, h := out.Rect.Dx(), out.Rect.Dy()
	cw, ch := tf.Cols*4, tf.Rows*8
	scale := max(float64(cw)/float64(w), float64(ch)/float64(h))
	sw, sh := max(1, int(float64(w)*scale)), max(1, int(float64(h)*scale))
	xo, yo := max(0, (sw-cw)/2), max(0, (sh-ch)/2)
	for y := 0; y < h; y++ {
		sy := max(0, min(ch-1, y*sh/h-yo))
		for x := 0; x < w; x++ {
			sx := max(0, min(cw-1, x*sw/w-xo))
			i := (sy/8)*tf.Cols + sx/4
			pat, _ := say.GlyphPattern(cps[tf.Glyphs[i]])
			px := tf.BgYCbCr[3*i:]
			if pat&(1<<(31-((sy%8)*4+sx%4))) != 0 {
				px = tf.FgYCbCr[3*i:]
			}
			o := y*out.YStride + x
			out.Y[o], out.Cb[o], out.Cr[o] = px[0], px[1], px[2]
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
