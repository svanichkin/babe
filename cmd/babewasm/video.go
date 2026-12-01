//go:build js && wasm

package main

import (
	"image"
	"image/color"
	"math"
	"syscall/js"
	"time"

	"github.com/svanichkin/Babe/pkg/babe"
)

// stream is one video coded and decoded as BabeCam does it (site/video.js):
// split with its still picture spared and no screen layer, block with the
// chat mode and the acknowledged palette; at a quality, or into a channel
// of bytes a second (babe.VideoRate).
type stream struct {
	split  bool
	se     *babe.SplitVideoEncoder
	sd     *babe.SplitVideoDecoder
	be     *babe.BlockVideoEncoder
	bd     *babe.BlockVideoDecoder
	rate   *babe.VideoRate
	start  time.Time
	frame  *image.YCbCr
	shown  []byte // the RGBA shown, the last frame sent's
	w, h   int
	q      int // the last frame's quality
	reload bool
	// sc: the simulated path (netScenarios; 0 none), its call.
	sc int
	sn *splitNet
	bn *blockNet
}

var streams = map[int]*stream{}
var lastStream int

func splitCoders() (*babe.Encoder, *babe.Decoder) {
	e := babe.NewEncoder()
	e.Mode = babe.ModeSplit
	e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
	e.BTCLeaves, e.BTCFine, e.Fast, e.Blend = true, true, true, true
	e.NoScreen = true // a camera's video: no layer of text cells
	return e, babe.NewDecoder()
}

// cellsEncoder is block video's encoder: its palette from the cells it
// counts (BabeCam's from what it saved; here from this page's frames).
func cellsEncoder() *babe.Encoder {
	e := babe.NewEncoder()
	e.Cells, e.BlockPalette = babe.NewCellStats(), true
	return e
}

func newStream(split bool) *stream {
	s := &stream{split: split}
	if split {
		e, d := splitCoders()
		_, d2 := splitCoders()
		s.se, s.sd = babe.NewSplitVideoEncoder(e, d), babe.NewSplitVideoDecoder(d2)
		s.se.SkipUnchanged = true
	} else {
		s.be, s.bd = babe.NewBlockVideoEncoder(cellsEncoder()), babe.NewBlockVideoDecoder(babe.NewDecoder())
		s.be.UseAcknowledgedPalette()
		s.bd.UseAcknowledgedPalette()
		s.be.Chat = true
	}
	return s
}

// ycbcr is the RGBA frame as full-resolution Y'CbCr (reused).
func (s *stream) ycbcr(rgba []byte, w, h int) *image.YCbCr {
	if s.frame == nil || s.w != w || s.h != h {
		s.frame = image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
		s.w, s.h = w, h
	}
	f := s.frame
	for i := 0; i < w*h; i++ {
		f.Y[i], f.Cb[i], f.Cr[i] = color.RGBToYCbCr(rgba[4*i], rgba[4*i+1], rgba[4*i+2])
	}
	return f
}

// code codes and decodes one frame: q a quality (0-99), or with rate > 0 the
// channel's bytes a second (the quality VideoRate's). Nothing sent: data nil,
// the picture shown stays.
func (s *stream) code(rgba []byte, w, h, q int, rate float64) (data, shown []byte, quality int, encMs, decMs float64, err error) {
	frame := s.ycbcr(rgba, w, h)
	if s.sc > 0 {
		return s.call(frame, q)
	}
	if rate > 0 {
		if s.rate == nil {
			s.start = time.Now()
			if s.split {
				s.rate = babe.NewSplitVideoRate(rate)
			} else {
				s.rate = babe.NewBlockVideoRate(rate)
			}
		}
		s.rate.Rate = rate
		var send, refresh bool
		q, send, refresh = s.rate.Next(frame, time.Since(s.start))
		if s.split {
			s.se.NoRefresh = !refresh
		} else {
			s.be.NoRefresh = !refresh
		}
		if !send {
			return nil, s.shown, s.q, 0, 0, nil
		}
	} else {
		s.rate = nil
		if s.split {
			s.se.NoRefresh = false
		} else {
			s.be.NoRefresh = false
		}
	}
	s.q = q
	t := time.Now()
	if s.split {
		data, _, _, _, err = s.se.Encode(frame, q)
	} else {
		data, err = s.be.EncodeLadder(frame, q)
	}
	encMs = float64(time.Since(t).Microseconds()) / 1000
	if err != nil {
		return nil, nil, q, 0, 0, err
	}
	if s.rate != nil {
		s.rate.Sent(len(data), len(data) > 0 && s.split && s.se.LastRefresh())
	}
	if len(data) == 0 {
		return nil, s.shown, q, encMs, 0, nil
	}
	t = time.Now()
	var pic *image.RGBA
	if s.split {
		if _, _, _, _, _, err = s.sd.Decode(data); err == nil {
			pic, err = s.sd.Picture()
		}
	} else {
		if err = s.bd.Decode(data); err == nil {
			pic = s.bd.Picture()
			err = s.be.AcknowledgePaletteFrame(data)
		}
	}
	decMs = float64(time.Since(t).Microseconds()) / 1000
	if err != nil {
		return nil, nil, q, encMs, decMs, err
	}
	if pic.Rect.Dx() != w || pic.Rect.Dy() != h || pic.Stride != 4*w {
		return nil, nil, q, encMs, decMs, errSize
	}
	s.shown = append(s.shown[:0], pic.Pix[:4*w*h]...)
	return data, s.shown, q, encMs, decMs, nil
}

// call sends the frame through the simulated path as BabeCam does (splitNet,
// blockNet: the quality up to q, the rate the path's, losses recovered); the
// picture is what the receiver shows (nil: nothing yet).
func (s *stream) call(frame *image.YCbCr, q int) (data, shown []byte, quality int, encMs, decMs float64, err error) {
	var im *image.RGBA
	n := 0
	t := time.Now()
	if s.split {
		if s.sn == nil {
			s.sn = newSplitNet(&netScenarios[s.sc])
		}
		im, n, _, err = s.sn.frame(frame, q)
		quality = int(math.Round(s.sn.q))
	} else {
		if s.bn == nil {
			s.bn = newBlockNet(&netScenarios[s.sc])
		}
		im, n, _, err = s.bn.frame(frame, q)
		quality = int(math.Round(s.bn.q))
	}
	encMs = float64(time.Since(t).Microseconds()) / 1000 // the coding and decoding both
	if err != nil {
		return nil, nil, quality, encMs, 0, err
	}
	if im == nil {
		return make([]byte, n), nil, quality, encMs, 0, nil
	}
	s.shown = append(s.shown[:0], im.Pix[:4*im.Rect.Dx()*im.Rect.Dy()]...)
	return make([]byte, n), s.shown, quality, encMs, 0, nil
}

// frozen says whether the receiver's picture stands for a loss (a path).
func (s *stream) frozen() bool {
	switch {
	case s.sn != nil:
		return s.sn.broken
	case s.bn != nil:
		return s.bn.broken
	}
	return false
}

// status is the path and the call ("" without a path).
func (s *stream) status() string {
	switch {
	case s.sn != nil:
		return s.sn.status()
	case s.bn != nil:
		return s.bn.status()
	}
	return ""
}

type sizeErr struct{}

func (sizeErr) Error() string { return "the decoder's picture is of another size" }

var errSize = sizeErr{}

// videoFuncs sets babeVideoOpen(split) -> id, babeVideoFrame(id, rgba, w, h,
// q, rate) -> {data, rgba, q, enc, dec} and babeVideoClose(id).
func videoFuncs() {
	js.Global().Set("babeVideoOpen", js.FuncOf(func(_ js.Value, a []js.Value) any {
		lastStream++
		s := newStream(a[0].Bool())
		if len(a) > 1 {
			s.sc = max(0, min(len(netScenarios)-1, a[1].Int()))
		}
		streams[lastStream] = s
		return lastStream
	}))
	js.Global().Set("babeNetScenarios", js.FuncOf(func(_ js.Value, _ []js.Value) any {
		names := make([]any, len(netScenarios))
		for i, sc := range netScenarios {
			names[i] = sc.label
		}
		return names
	}))
	js.Global().Set("babeVideoClose", js.FuncOf(func(_ js.Value, a []js.Value) any {
		delete(streams, a[0].Int())
		return nil
	}))
	js.Global().Set("babeVideoFrame", js.FuncOf(func(_ js.Value, a []js.Value) any {
		return call(func() (any, error) {
			s := streams[a[0].Int()]
			if s == nil {
				return nil, sizeErr{}
			}
			w, h := a[2].Int(), a[3].Int()
			data, shown, q, enc, dec, err := s.code(bytesOf(a[1]), w, h, a[4].Int(), a[5].Float())
			if err != nil {
				return nil, err
			}
			out := map[string]any{"q": q, "enc": enc, "dec": dec, "bytes": len(data), "status": s.status(), "frozen": s.frozen()}
			if s.sc > 0 {
				out["dec"] = js.Undefined() // in enc with the coding
			}
			if shown != nil && (data != nil || s.sc > 0) {
				out["rgba"] = toJS(shown)
			}
			return out, nil
		})
	}))
}
