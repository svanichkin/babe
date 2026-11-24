package main

import (
	"fmt"
	"image"
	"image/color"
	"time"
)

// cameraImage splits the packed YCbCr444 frame directly into image planes.
// The source buffer is owned by gocam; its contents are not retained.
func cameraImage(packed []byte, w, h int, dst *image.YCbCr) (*image.YCbCr, error) {
	if w <= 0 || h <= 0 || w > 16384 || h > 16384 || w > len(packed)/3/h {
		return nil, fmt.Errorf("invalid camera frame %dx%d (%d bytes)", w, h, len(packed))
	}
	if dst == nil || dst.Rect.Dx() != w || dst.Rect.Dy() != h {
		dst = image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
	}
	for i := 0; i < w*h; i++ {
		dst.Y[i], dst.Cb[i], dst.Cr[i] = packed[3*i], packed[3*i+1], packed[3*i+2]
	}
	return dst, nil
}

type processor struct {
	codecs []codec
	cur    int
	frame  *image.YCbCr
	rgba   *image.RGBA
	luma   []byte       // the picture drawn's luma (measure)
	glyph  sayCodec     // glyphs: Say as pictures
	gframe *image.YCbCr // glyphs: the decoded picture as Say's input
	pics   *picNet      // pictures through the simulated path (netChoice)
	netSrc []byte       // the luma of the camera frame the picture shown came from (pics)
}

// childPIDs are the running helper processes of the current codec (a
// video codec's ffmpegs), for the CPU load.
func (p *processor) childPIDs() []int {
	v, ok := p.codecs[p.cur].(*videoCodec)
	if !ok || v.s == nil {
		return nil
	}
	return []int{v.s.enc.Process.Pid, v.s.dec.Process.Pid}
}

// glyphs draws the decoded picture im again as text cells (each frame a
// picture of its own) at quality q (the cells' size, as Say's codec).
func (p *processor) glyphs(im *image.RGBA, q int) (*image.RGBA, error) {
	if p.gframe == nil || p.gframe.Rect != im.Rect {
		p.gframe = image.NewYCbCr(im.Rect, image.YCbCrSubsampleRatio444)
	}
	w, h := im.Rect.Dx(), im.Rect.Dy()
	for y := 0; y < h; y++ {
		row := im.Pix[y*im.Stride:]
		for x := 0; x < w; x++ {
			i := y*w + x
			p.gframe.Y[i], p.gframe.Cb[i], p.gframe.Cr[i] = color.RGBToYCbCr(row[4*x], row[4*x+1], row[4*x+2])
		}
	}
	out, _, err := p.glyph.run(p.gframe, nil, q)
	return out, err
}

// measure compares the codec's picture im with its source: the frame just
// given, or for a video codec (its frames come out a few later) the one it
// says.
// nativeCodec codes a frame and hands the picture over as its decoder holds
// it (planes or RGBA).
type nativeCodec interface {
	runNative(frame *image.YCbCr, quality int) (image.Image, int, error)
}

// processNative is process for a codec that hands over planes, when no
// path is simulated: the planes (shown by the GPU) or the RGBA.
func (p *processor) processNative(src []byte, w, h, quality int) (im image.Image, n int, ok bool, err error) {
	c, isNative := p.codecs[p.cur].(nativeCodec)
	if !isNative || netChoice != 0 {
		return nil, 0, false, nil
	}
	defer func() {
		if r := recover(); r != nil {
			im, n, err = nil, 0, fmt.Errorf("panic: %v", r)
		}
	}()
	if p.frame, err = cameraImage(src, w, h, p.frame); err != nil {
		return nil, 0, true, err
	}
	p.pics = nil
	im, n, err = c.runNative(p.frame, quality)
	return im, n, true, err
}

// measureY is measure for a picture's luma plane (stride a row).
func (p *processor) measureY(y []byte, stride, w, h int) (ssim, mse float64, ok bool) {
	if len(p.frame.Y) < w*h || p.frame.Rect.Dx() != w || p.frame.Rect.Dy() != h {
		return 0, 0, false
	}
	if stride != w {
		if cap(p.luma) < w*h {
			p.luma = make([]byte, w*h)
		}
		p.luma = p.luma[:w*h]
		for r := range h {
			copy(p.luma[r*w:(r+1)*w], y[r*stride:])
		}
		y = p.luma
	}
	ssim, mse = ssimMSE(p.frame.Y, y, w, h)
	return ssim, mse, true
}

func (p *processor) measure(im *image.RGBA) (ssim, mse float64, ok bool) {
	w, h := im.Rect.Dx(), im.Rect.Dy()
	src := p.frame.Y
	if p.pics != nil {
		src = p.netSrc
	} else if v, isV := p.codecs[p.cur].(interface{ source() []byte }); isV {
		src = v.source()
	}
	if len(src) < w*h || p.frame.Rect.Dx() != w || p.frame.Rect.Dy() != h {
		return 0, 0, false
	}
	p.luma = lumaOf(im, p.luma)
	ssim, mse = ssimMSE(src, p.luma, w, h)
	return ssim, mse, true
}

func newProcessor() *processor {
	return &processor{codecs: codecs()}
}

// setCodec picks the codec at index i of the list (out of range: kept).
func (p *processor) setCodec(i int) {
	if i >= 0 && i < len(p.codecs) {
		if s, ok := p.codecs[p.cur].(interface{ stop() }); ok && i != p.cur {
			s.stop() // a video stream: its ffmpegs end
		}
		p.cur = i
		p.pics = nil
	}
}

func (p *processor) codecName() string { return p.codecs[p.cur].name() }

// netStatus is the simulated path's line for the window ("" without one).
func (p *processor) netStatus() string {
	if netChoice == 0 {
		return ""
	}
	if p.pics != nil {
		return p.pics.status()
	}
	if c, ok := p.codecs[p.cur].(interface{ netStatus() string }); ok {
		if s := c.netStatus(); s != "" {
			return s
		}
	}
	return ""
}

// stream says whether a codec is a stream that goes through the simulated
// path on its own (Say's video, the ffmpeg videos), not picture by picture.
func stream(c codec) bool {
	switch c := c.(type) {
	case *videoCodec:
		return true
	case *sayCodec:
		return c.video
	case *splitVideo:
		return true
	case *regionVideo, *blockVideo:
		return true
	}
	return false
}

func (p *processor) process(src []byte, w, h, quality int) (im *image.RGBA, n int, err error) {
	defer func() {
		// A codec's panic is shown as its error; the other codecs go on.
		if r := recover(); r != nil {
			im, n, err = nil, 0, fmt.Errorf("panic: %v", r)
		}
	}()
	p.frame, err = cameraImage(src, w, h, p.frame)
	if err != nil {
		return nil, 0, err
	}
	c := p.codecs[p.cur]
	var rgba *image.RGBA
	switch c.(type) {
	case *toolCodec, *qoiCodec, *videoCodec:
		// The programs and QOI take RGB.
		if p.rgba == nil || p.rgba.Rect != p.frame.Rect {
			p.rgba = image.NewRGBA(p.frame.Rect)
		}
		for i := 0; i < w*h; i++ {
			r, g, b := color.YCbCrToRGB(p.frame.Y[i], p.frame.Cb[i], p.frame.Cr[i])
			o := 4 * i
			p.rgba.Pix[o], p.rgba.Pix[o+1], p.rgba.Pix[o+2], p.rgba.Pix[o+3] = r, g, b, 255
		}
		rgba = p.rgba
	}
	im, n, err = c.run(p.frame, rgba, quality)
	if err != nil || netChoice == 0 || stream(c) {
		p.pics = nil
		return im, n, err
	}
	// Pictures: each a datagram through the simulated path.
	if p.pics == nil || p.pics.sc != netChoice {
		p.pics = newPicNet(netChoice)
	}
	im, p.netSrc = p.pics.frame(im, n, p.frame.Y)
	return im, n, nil
}

// meter reports, over each second: the frames shown per second, the
// average size of a coded frame, the bytes actually sent per second (a
// video codec's change frames are small, so it sends less), and the
// quality: the mean SSIM of the frames measured and the PSNR of their mean
// squared error (luma). No source pixels or display conversion bytes are
// included.
type meter struct {
	start              time.Time
	frames, bytes      int
	measured           int
	ssimSum, mseSum    float64
	fps, frameB, rateB float64
	ssim, psnr         float64
	tick               bool // a second closed: fps, frameB, rateB new (the graph's)
}

// add counts a frame of n bytes; q: whether ssim and mse were measured.
func (m *meter) add(now time.Time, n int, ssim, mse float64, q bool) {
	if m.start.IsZero() {
		m.start = now
	}
	m.frames++
	m.bytes += n
	if q {
		m.measured++
		m.ssimSum += ssim
		m.mseSum += mse
	}
	if elapsed := now.Sub(m.start).Seconds(); elapsed >= 1 {
		m.fps = float64(m.frames) / elapsed
		m.frameB = float64(m.bytes) / float64(m.frames)
		m.rateB = float64(m.bytes) / elapsed
		if m.measured > 0 {
			m.ssim = m.ssimSum / float64(m.measured)
			m.psnr = psnrOf(m.mseSum / float64(m.measured))
		}
		m.frames, m.bytes, m.measured, m.ssimSum, m.mseSum = 0, 0, 0, 0, 0
		m.start = now
		m.tick = true
	}
}

// shrinkPacked averages a packed Y Cb Cr frame down to pct percent across
// and down (even sizes, 16 at least) into buf: each pixel the mean of the
// frame's it covers.
func shrinkPacked(src []byte, w, h, pct int, buf *[]byte) ([]byte, int, int) {
	sw, sh := max(16, w*pct/100)&^1, max(16, h*pct/100)&^1
	if sw >= w || sh >= h {
		return src, w, h
	}
	if cap(*buf) < sw*sh*3 {
		*buf = make([]byte, sw*sh*3)
	}
	dst := (*buf)[:sw*sh*3]
	for y := 0; y < sh; y++ {
		y0, y1 := y*h/sh, max(y*h/sh+1, (y+1)*h/sh)
		for x := 0; x < sw; x++ {
			x0, x1 := x*w/sw, max(x*w/sw+1, (x+1)*w/sw)
			var a [3]int
			for yy := y0; yy < y1; yy++ {
				row := src[(yy*w+x0)*3 : (yy*w+x1)*3]
				for i := 0; i < len(row); i += 3 {
					a[0], a[1], a[2] = a[0]+int(row[i]), a[1]+int(row[i+1]), a[2]+int(row[i+2])
				}
			}
			n := (y1 - y0) * (x1 - x0)
			o := dst[(y*sw+x)*3:]
			o[0], o[1], o[2] = byte((a[0]+n/2)/n), byte((a[1]+n/2)/n), byte((a[2]+n/2)/n)
		}
	}
	return dst, sw, sh
}
