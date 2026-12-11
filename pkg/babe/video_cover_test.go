package babe

import (
	"bytes"
	"image"
	"testing"
	"time"
)

// sceneFrame is frame t of a scene: a textured background panning, a box
// moving across it, a text-like panel and, from frame 12, a brightness change.
func sceneFrame(t, w, h int, ratio image.YCbCrSubsampleRatio) *image.YCbCr {
	f := image.NewYCbCr(image.Rect(0, 0, w, h), ratio)
	pan := t * 2
	bx, by := (t*5)%w, (t*3)%h
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			sx := x + pan
			v := 60 + (sx*3+y*2)%90 + ((sx/9)%2)*40
			if x >= bx && x < bx+w/4 && y >= by && y < by+h/4 {
				v = 220
			}
			if x < w/3 && y > h*2/3 && (x%5 == 0 || y%7 == 1) {
				v = 15
			}
			if t >= 12 {
				v = min(255, v+25)
			}
			f.Y[f.YOffset(x, y)] = byte(v)
			ci := f.COffset(x, y)
			f.Cb[ci] = byte(110 + (sx/16)%3*15)
			f.Cr[ci] = byte(140 - (y/16)%3*12)
			if x >= bx && x < bx+w/4 && y >= by && y < by+h/4 {
				f.Cb[ci], f.Cr[ci] = 80, 200
			}
		}
	}
	return f
}

// TestBlockVideoSequences codes scenes under each setting; the decoder must
// show what the encoder believes it shows after every frame.
func TestBlockVideoSequences(t *testing.T) {
	type setup struct {
		name                string
		chat, noSub, ladder bool
		hold, drop, q       int
		ratio               image.YCbCrSubsampleRatio
		forceAt, resyncAt   int
		resizeAt            int
		rate                bool
	}
	for _, s := range []setup{
		{name: "q40", q: 40},
		{name: "q5 chat", q: 5, chat: true},
		{name: "ladder low", ladder: true, q: 0},
		{name: "ladder mid", ladder: true, q: 40},
		{name: "ladder chat", ladder: true, q: 2, chat: true},
		{name: "no subtiles hold drop", q: 30, noSub: true, hold: 40, drop: 2},
		{name: "420 keys resync", q: 50, ratio: image.YCbCrSubsampleRatio420, forceAt: 5, resyncAt: 9},
		{name: "resize", q: 35, resizeAt: 8},
		{name: "rate", rate: true},
	} {
		t.Run(s.name, func(t *testing.T) {
			enc := NewBlockVideoEncoder(NewEncoder())
			dec := NewBlockVideoDecoder(NewDecoder())
			enc.Chat, enc.noSubtiles, enc.holdSet, enc.dropQ = s.chat, s.noSub, s.hold, s.drop
			var rate *VideoRate
			if s.rate {
				rate = NewBlockVideoRate(4000)
			}
			w, h := 96, 64
			for f := 0; f < 18; f++ {
				if s.resizeAt > 0 && f == s.resizeAt {
					w, h = 80, 48
				}
				frame := sceneFrame(f, w, h, s.ratio)
				q := s.q
				if rate != nil {
					var send bool
					q, send, _ = rate.Next(frame, time.Duration(f)*time.Second/15)
					if !send {
						continue
					}
				}
				if f == s.forceAt && f > 0 {
					enc.ForceKeyframe()
				}
				if f == s.resyncAt && f > 0 {
					enc.Resync(0)
				}
				var b []byte
				var err error
				if s.ladder {
					b, err = enc.EncodeLadder(frame, q)
				} else {
					b, err = enc.Encode(frame, q)
				}
				if err != nil {
					t.Fatalf("frame %d: %v", f, err)
				}
				if rate != nil {
					rate.Sent(len(b), false)
				}
				if len(b) == 0 {
					continue
				}
				b = bytes.Clone(b)
				if f == 0 && b[0] != blockVideoKey && b[0] != blockVideoChatKey {
					t.Fatal("first frame not a keyframe")
				}
				BlockVideoResyncSince(b)
				if err := dec.Decode(b); err != nil {
					t.Fatalf("frame %d: decode: %v", f, err)
				}
				if !blockPlanesEqual(enc, dec) {
					t.Fatalf("frame %d: encoder and decoder differ", f)
				}
				if dec.Picture() == nil || dec.PictureNative() == nil || enc.Shown() == nil {
					t.Fatalf("frame %d: no picture", f)
				}
				dec.LastCopies()
			}
			if enc.FrameNumber() == 0 && !s.rate {
				t.Fatal("no frames numbered")
			}
		})
	}
}

// TestBlockVideoDamage feeds truncated and corrupted change frames.
func TestBlockVideoDamage(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	var frames [][]byte
	for f := 0; f < 5; f++ {
		if f == 4 {
			enc.Resync(enc.FrameNumber() - 2)
		}
		b, err := enc.Encode(sceneFrame(f*3, 64, 48, image.YCbCrSubsampleRatio444), 30)
		if err != nil {
			t.Fatal(err)
		}
		frames = append(frames, bytes.Clone(b))
	}
	// A resync frame's bad number, with a keyframe before and without.
	bad := []byte{frames[4][0], 0xff}
	dec := NewBlockVideoDecoder(NewDecoder())
	if dec.Decode(bad) == nil {
		t.Fatal("decoded without a keyframe")
	}
	dec.Decode(frames[0])
	if dec.Decode(bad) == nil {
		t.Fatal("a bad resync frame decoded")
	}
	blockVideoDamageFrames(t, frames)
	// The ladder's low qualities (subtiles, the tile store): a scene going
	// back and forth.
	enc = NewBlockVideoEncoder(NewEncoder())
	frames = frames[:0]
	for f := 0; f < 10; f++ {
		b, err := enc.EncodeLadder(sceneFrame([]int{0, 4, 8, 4, 0, 4, 8, 12, 8, 4}[f], 70, 45, image.YCbCrSubsampleRatio420), 10)
		if err != nil {
			t.Fatal(err)
		}
		if len(b) > 0 {
			frames = append(frames, bytes.Clone(b))
		}
	}
	blockVideoDamageFrames(t, frames)
	// The chat mode.
	enc = NewBlockVideoEncoder(NewEncoder())
	enc.Chat = true
	frames = frames[:0]
	for f := 0; f < 5; f++ {
		b, err := enc.Encode(sceneFrame(f*2, 64, 48, image.YCbCrSubsampleRatio420), 20)
		if err != nil {
			t.Fatal(err)
		}
		if len(b) > 0 {
			frames = append(frames, bytes.Clone(b))
		}
	}
	blockVideoDamageFrames(t, frames)
}

// blockVideoDamageFrames decodes frames (a keyframe first) each without a
// keyframe, cut, and changed after the ones before.
func blockVideoDamageFrames(t *testing.T, frames [][]byte) {
	for _, b := range frames[1:] {
		if NewBlockVideoDecoder(NewDecoder()).Decode(b) == nil {
			t.Fatal("decoded without a keyframe")
		}
	}
	for fi, b := range frames {
		step := max(1, len(b)/60)
		for n := 0; n < len(b); n += step {
			dec := NewBlockVideoDecoder(NewDecoder())
			dec.Decode(frames[0])
			dec.Decode(b[:n])
		}
		for i := 0; i < len(b); i += step {
			for _, x := range []byte{0x3c, 0x01, 0x80} {
				dec := NewBlockVideoDecoder(NewDecoder())
				for _, p := range frames[:fi] {
					dec.Decode(p)
				}
				bad := bytes.Clone(b)
				bad[i] ^= x
				dec.Decode(bad)
			}
		}
	}
}

// TestSplitVideoSequences codes scenes in split video: keyframes, refreshes,
// references, recovery after a loss and a size change.
func TestSplitVideoSequences(t *testing.T) {
	for _, ratio := range []image.YCbCrSubsampleRatio{image.YCbCrSubsampleRatio444, image.YCbCrSubsampleRatio420} {
		enc, dec := splitSourceTestEncoder()
		rate := NewSplitVideoRate(6000)
		w, h := 80, 64
		for f := 0; f < 16; f++ {
			if f == 10 {
				w, h = 64, 48
			}
			frame := sceneFrame(f, w, h, ratio)
			q, send, _ := rate.Next(frame, time.Duration(f)*time.Second/15)
			if !send {
				q = 20
			}
			switch f {
			case 4:
				enc.ForceKeyframe()
			case 7:
				id, ok := dec.LastGood()
				if !ok {
					t.Fatal("no last good frame")
				}
				enc.RecoverFrom(id)
			case 8:
				if id, ok := dec.LastMark(); ok {
					enc.CodeAgainst(id)
				}
			}
			b, y, cb, cr, err := enc.Encode(frame, q)
			if err != nil {
				t.Fatalf("frame %d: %v", f, err)
			}
			rate.Sent(len(b), enc.LastRefresh())
			enc.LastID()
			enc.LastKey()
			if f == 6 {
				continue // lost: frame 7 recovers from the last good one
			}
			_, _, dy, dcb, dcr, err := dec.Decode(bytes.Clone(b))
			if err != nil {
				t.Fatalf("frame %d: decode: %v", f, err)
			}
			if !bytes.Equal(y, dy) || !bytes.Equal(cb, dcb) || !bytes.Equal(cr, dcr) {
				t.Fatalf("frame %d: reference mismatch", f)
			}
			if _, err := dec.PictureNative(); err != nil {
				t.Fatalf("frame %d: picture: %v", f, err)
			}
		}
		if rate.Quality() < 0 {
			t.Fatal("negative quality")
		}
	}
}

// TestSplitVideoDamage feeds truncated and corrupted split frames.
func TestSplitVideoDamage(t *testing.T) {
	enc, _ := splitSourceTestEncoder()
	var frames [][]byte
	for f := 0; f < 3; f++ {
		b, _, _, _, err := enc.Encode(sceneFrame(f*4, 64, 48, image.YCbCrSubsampleRatio444), 30)
		if err != nil {
			t.Fatal(err)
		}
		frames = append(frames, bytes.Clone(b))
	}
	for _, b := range frames {
		step := max(1, len(b)/30)
		for n := 0; n < len(b); n += step {
			_, dec := splitSourceTestEncoder()
			dec.Decode(frames[0])
			dec.Decode(b[:n])
		}
		for i := 0; i < len(b); i += step {
			_, dec := splitSourceTestEncoder()
			dec.Decode(frames[0])
			bad := bytes.Clone(b)
			bad[i] ^= 0x3c
			dec.Decode(bad)
		}
	}
}
