// babepipe codes video as ffmpeg does from the command line, so that Babe is
// timed the same way as ffmpeg's codecs (tests/cputime.py: a process's CPU
// time less that of copying the raw frames): raw 4:2:0 frames in, a stream
// file out, and back. One thread; Babe split and block video as BabeCam runs
// them (split: no screen layer, the still picture spared; block: the chat
// mode, the acknowledged palette, every frame acknowledged at once).
//
//	babepipe enc split|block Q WxH in.yuv out.stream
//	babepipe dec split|block out.stream out.yuv
//	babepipe copy WxH in.yuv out.yuv    (the raw frames read and written: the baseline)
//
// The stream: each frame a uint32 length (big endian, 0: not sent) and its
// packet.
package main

import (
	"bufio"
	"encoding/binary"
	"fmt"
	"image"
	"io"
	"os"
	"runtime"
	"runtime/pprof"
	"strconv"
	"strings"

	"github.com/svanichkin/Babe/pkg/babe"
)

func main() {
	runtime.GOMAXPROCS(1)
	a := os.Args[1:]
	var err error
	if mb, e := strconv.Atoi(os.Getenv("BABEPIPE_BALLAST")); e == nil && mb > 0 {
		// A heap held but never touched (no memory used): the heap's goal
		// above the frames' churn, the scavenger leaves its pages (an
		// experiment).
		ballast = make([]byte, mb<<20)
		defer runtime.KeepAlive(ballast)
	}
	if p := os.Getenv("BABEPIPE_PROF"); p != "" { // a CPU profile of the run
		f, err := os.Create(p)
		if err != nil {
			fmt.Fprintln(os.Stderr, err)
			os.Exit(1)
		}
		pprof.StartCPUProfile(f)
		defer pprof.StopCPUProfile()
	}
	if p := os.Getenv("BABEPIPE_MEMPROF"); p != "" { // what the run allocates
		runtime.MemProfileRate = 64 << 10
		defer func() {
			if f, err := os.Create(p); err == nil {
				pprof.Lookup("allocs").WriteTo(f, 0)
				f.Close()
			}
		}()
	}
	switch {
	case len(a) == 6 && a[0] == "enc":
		err = enc(a[1], a[2], a[3], a[4], a[5])
	case len(a) == 4 && a[0] == "dec":
		err = dec(a[1], a[2], a[3])
	case len(a) == 4 && a[0] == "copy":
		err = cp(a[1], a[2], a[3])
	default:
		err = fmt.Errorf("usage: babepipe enc split|block Q WxH in.yuv out.stream | dec split|block in.stream out.yuv | copy WxH in.yuv out.yuv")
	}
	if err != nil {
		pprof.StopCPUProfile()
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}

var ballast []byte

func size(s string) (int, int, error) {
	p := strings.Split(s, "x")
	if len(p) != 2 {
		return 0, 0, fmt.Errorf("size %q", s)
	}
	w, err1 := strconv.Atoi(p[0])
	h, err2 := strconv.Atoi(p[1])
	if err1 != nil || err2 != nil || w <= 0 || h <= 0 {
		return 0, 0, fmt.Errorf("size %q", s)
	}
	return w, h, nil
}

// frames calls f on each raw 4:2:0 frame of the file (the same image,
// refilled).
func frames(path string, w, h int, f func(*image.YCbCr) error) error {
	in, err := os.Open(path)
	if err != nil {
		return err
	}
	defer in.Close()
	r := bufio.NewReaderSize(in, 1<<20)
	cw, ch := (w+1)/2, (h+1)/2
	im := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio420) // reused, as ffmpeg's
	for {
		if _, err := io.ReadFull(r, im.Y[:w*h]); err == io.EOF {
			return nil
		} else if err != nil {
			return err
		}
		for _, p := range [][]byte{im.Cb, im.Cr} {
			if _, err := io.ReadFull(r, p[:cw*ch]); err != nil {
				return err
			}
		}
		if os.Getenv("BABEPIPE_444") == "1" { // the codec given 4:4:4 (as a camera may)
			if err := f(to444(im)); err != nil {
				return err
			}
			continue
		}
		if err := f(im); err != nil {
			return err
		}
	}
}

var full *image.YCbCr

// to444 is im with its chroma repeated to every pixel (reused).
func to444(im *image.YCbCr) *image.YCbCr {
	w, h := im.Rect.Dx(), im.Rect.Dy()
	if full == nil || full.Rect != im.Rect {
		full = image.NewYCbCr(im.Rect, image.YCbCrSubsampleRatio444)
	}
	copy(full.Y, im.Y)
	for y := range h {
		for x := range w {
			ci := im.COffset(x, y)
			full.Cb[y*w+x], full.Cr[y*w+x] = im.Cb[ci], im.Cr[ci]
		}
	}
	return full
}

func splitCoders() (*babe.Encoder, *babe.Decoder) {
	e := babe.NewEncoder()
	e.Mode = babe.ModeSplit
	e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
	e.BTCLeaves, e.BTCFine, e.Fast, e.Blend = true, true, true, true
	e.NoScreen = true
	return e, babe.NewDecoder()
}

func enc(kind, qs, wh, inPath, outPath string) error {
	q, err := strconv.Atoi(qs)
	if err != nil {
		return err
	}
	w, h, err := size(wh)
	if err != nil {
		return err
	}
	out, err := os.Create(outPath)
	if err != nil {
		return err
	}
	bw := bufio.NewWriterSize(out, 1<<20)
	var code func(*image.YCbCr) ([]byte, error)
	switch kind {
	case "split":
		e, d := splitCoders()
		v := babe.NewSplitVideoEncoder(e, d)
		v.SkipUnchanged = true
		code = func(f *image.YCbCr) ([]byte, error) {
			b, _, _, _, err := v.Encode(f, q)
			return b, err
		}
	case "block":
		e := babe.NewEncoder()
		e.BlockPalette = true
		v := babe.NewBlockVideoEncoder(e)
		v.UseAcknowledgedPalette()
		v.Chat = true
		code = func(f *image.YCbCr) ([]byte, error) {
			b, err := v.EncodeLadder(f, q)
			if err == nil && b != nil {
				err = v.AcknowledgePaletteFrame(b) // the receiver's word, at once
			}
			return b, err
		}
	default:
		return fmt.Errorf("codec %q", kind)
	}
	var head [4]byte
	err = frames(inPath, w, h, func(f *image.YCbCr) error {
		b, err := code(f)
		if err != nil {
			return err
		}
		binary.BigEndian.PutUint32(head[:], uint32(len(b)))
		bw.Write(head[:])
		_, err = bw.Write(b)
		return err
	})
	if err != nil {
		return err
	}
	if err := bw.Flush(); err != nil {
		return err
	}
	return out.Close()
}

// put420 writes 4:4:4 planes as 4:2:0 (the chroma a 2x2 mean).
func put420(w io.Writer, y, cb, cr []byte, width, height int, buf *[]byte) {
	w.Write(y[:width*height])
	for _, p := range [][]byte{cb, cr} {
		b := (*buf)[:0]
		for yy := 0; yy < height; yy += 2 {
			for x := 0; x < width; x += 2 {
				s, k := 0, 0
				for dy := range 2 {
					for dx := range 2 {
						if yy+dy < height && x+dx < width {
							s += int(p[(yy+dy)*width+x+dx])
							k++
						}
					}
				}
				b = append(b, byte((s+k/2)/k))
			}
		}
		w.Write(b)
		*buf = b
	}
}

func dec(kind, inPath, outPath string) error {
	data, err := os.ReadFile(inPath)
	if err != nil {
		return err
	}
	out, err := os.Create(outPath)
	if err != nil {
		return err
	}
	bw := bufio.NewWriterSize(out, 1<<20)
	var buf []byte
	var sd *babe.SplitVideoDecoder
	var bd *babe.BlockVideoDecoder
	switch kind {
	case "split":
		_, d := splitCoders()
		sd = babe.NewSplitVideoDecoder(d)
	case "block":
		bd = babe.NewBlockVideoDecoder(babe.NewDecoder())
		bd.UseAcknowledgedPalette()
	default:
		return fmt.Errorf("codec %q", kind)
	}
	var y, cb, cr []byte
	var w, h int
	for len(data) >= 4 {
		n := int(binary.BigEndian.Uint32(data))
		data = data[4:]
		if n > len(data) {
			return fmt.Errorf("a short stream")
		}
		if n > 0 {
			pk := data[:n]
			if sd != nil {
				if w, h, y, cb, cr, err = sd.Decode(pk); err != nil {
					return err
				}
			} else {
				if err := bd.Decode(pk); err != nil {
					return err
				}
				p := bd.PictureNative().(*image.YCbCr)
				w, h, y, cb, cr = p.Rect.Dx(), p.Rect.Dy(), p.Y, p.Cb, p.Cr
			}
		}
		data = data[n:]
		if y != nil { // a frame not sent: the picture before again
			put420(bw, y, cb, cr, w, h, &buf)
		}
	}
	if err := bw.Flush(); err != nil {
		return err
	}
	return out.Close()
}

func cp(wh, inPath, outPath string) error {
	w, h, err := size(wh)
	if err != nil {
		return err
	}
	out, err := os.Create(outPath)
	if err != nil {
		return err
	}
	bw := bufio.NewWriterSize(out, 1<<20)
	cw, ch := (w+1)/2, (h+1)/2
	err = frames(inPath, w, h, func(f *image.YCbCr) error {
		bw.Write(f.Y[:w*h])
		bw.Write(f.Cb[:cw*ch])
		_, err := bw.Write(f.Cr[:cw*ch])
		return err
	})
	if err != nil {
		return err
	}
	if err := bw.Flush(); err != nil {
		return err
	}
	return out.Close()
}
