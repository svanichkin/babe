package babe

import (
	"bytes"
	"fmt"
	"image"
	"testing"
)

// videoStream is a coded sequence and a fresh decoder for it.
type videoStream struct {
	name   string
	frames [][]byte
	decode func() func([]byte) error // a new decoder's Decode
}

func noPanic(f func() error) (err error) {
	defer func() {
		if r := recover(); r != nil {
			err = fmt.Errorf("panic: %v", r)
		}
	}()
	f()
	return nil
}

// videoStreams codes split, block and text video over a scene, with a
// keyframe forced and a resync from a frame after it.
func videoStreams(t *testing.T) []videoStream {
	t.Helper()
	var out []videoStream
	{
		enc, _ := splitSourceTestEncoder()
		var fr [][]byte
		for f := 0; f < 10; f++ {
			if f == 6 {
				enc.ForceKeyframe()
			}
			b, _, _, _, err := enc.Encode(sceneFrame(f, 72, 48, image.YCbCrSubsampleRatio444), []int{30, 60, 10}[f%3])
			if err != nil {
				t.Fatal(err)
			}
			if len(b) > 0 {
				fr = append(fr, bytes.Clone(b))
			}
		}
		out = append(out, videoStream{"split", fr, func() func([]byte) error {
			d := NewSplitVideoDecoder(NewDecoder())
			return func(b []byte) error { _, _, _, _, _, err := d.Decode(b); return err }
		}})
	}
	for _, chat := range []bool{false, true} {
		enc := NewBlockVideoEncoder(NewEncoder())
		enc.Chat = chat
		var fr [][]byte
		for f := 0; f < 12; f++ {
			if f == 5 {
				enc.Resync(enc.FrameNumber()) // a resync from the frame just made
			}
			if f == 9 {
				enc.Resync(enc.FrameNumber() - 1)
			}
			b, err := enc.EncodeLadder(sceneFrame(f, 80, 48, image.YCbCrSubsampleRatio444), []int{20, 50, 5, 80}[f%4])
			if err != nil {
				t.Fatal(err)
			}
			if len(b) > 0 {
				fr = append(fr, bytes.Clone(b))
			}
		}
		out = append(out, videoStream{fmt.Sprintf("block chat %v", chat), fr, func() func([]byte) error {
			d := NewBlockVideoDecoder(NewDecoder())
			return d.Decode
		}})
	}
	{
		e := NewTextVideoEncoder(false, 5, 0, false)
		var fr [][]byte
		for f := 0; f < 10; f++ {
			b, err := e.Encode(textTestFrame(64, 48, f), 16, 6)
			if err != nil {
				t.Fatal(err)
			}
			if len(b) > 0 {
				fr = append(fr, bytes.Clone(b))
			}
		}
		out = append(out, videoStream{"text", fr, func() func([]byte) error {
			d := NewTextVideoDecoder()
			return func(b []byte) error { _, err := d.Decode(b); return err }
		}})
	}
	return out
}

// TestVideoStreamsDecode decodes each stream whole, then each frame cut and
// corrupted after the frames before it: never a panic.
func TestVideoStreamsDecode(t *testing.T) {
	for _, s := range videoStreams(t) {
		dec := s.decode()
		for i, b := range s.frames {
			if err := dec(b); err != nil {
				t.Fatalf("%s frame %d: %v", s.name, i, err)
			}
		}
		for i, b := range s.frames {
			step := max(1, len(b)/25)
			try := func(bad []byte, what string) {
				dec := s.decode()
				for _, p := range s.frames[:i] {
					dec(p)
				}
				if err := noPanic(func() error { return dec(bad) }); err != nil {
					t.Fatalf("%s frame %d %s: %v", s.name, i, what, err)
				}
			}
			for n := 0; n < len(b); n += step {
				try(b[:n], fmt.Sprintf("cut at %d", n))
			}
			for j := 0; j < len(b); j += step {
				for _, x := range []byte{0x01, 0x80, 0xff} {
					bad := bytes.Clone(b)
					bad[j] ^= x
					try(bad, fmt.Sprintf("byte %d ^%#x", j, x))
				}
			}
		}
	}
}

// TestTextVideoEdges covers the text coder's settings and refusals: bad
// sizes and data, negative settings, a self view, odd frame sizes whose
// scaling rounds down, the keyframe test.
func TestTextVideoEdges(t *testing.T) {
	e := NewTextVideoEncoder(false, -1, -1, false)
	e.SetKeyframeInterval(-3)
	e.SetKeyframeInterval(2)
	good := textTestFrame(16, 8, 0)
	for _, c := range []struct {
		f          TextVideoFrame
		cols, rows int
	}{
		{TextVideoFrame{}, 4, 1},
		{TextVideoFrame{Data: good.Data[:10], Width: 16, Height: 8}, 4, 1},
		{good, 0, 1},
		{good, TextMaxCols + 1, 1},
		{good, 4, TextMaxRows + 1},
	} {
		if _, err := e.Encode(c.f, c.cols, c.rows); err == nil {
			t.Fatalf("accepted %dx%d cells of %dx%d", c.cols, c.rows, c.f.Width, c.f.Height)
		}
		if _, _, err := e.EncodeWithSelfView(c.f, c.cols, c.rows, NewTextVideoEncoder(false, 0, 0, true)); err == nil {
			t.Fatal("self view accepted a bad frame")
		}
		if _, err := e.SelfView(c.f, c.cols, c.rows); err == nil {
			t.Fatal("SelfView accepted a bad frame")
		}
	}
	d := NewTextVideoDecoder()
	for f, sz := range [][4]int{{11, 9, 15, 3}, {7, 5, 61, 2}, {49, 33, 15, 9}, {3, 2, 40, 20}} {
		fr := textTestFrame(sz[0], sz[1], f)
		b, err := e.Encode(fr, sz[2], sz[3])
		if err != nil {
			t.Fatalf("%v: %v", sz, err)
		}
		if f == 0 && !IsTextKeyframe(b) {
			t.Fatal("first frame not a keyframe")
		}
		if _, err := d.Decode(b); err != nil {
			t.Fatalf("%v: decode: %v", sz, err)
		}
	}
	if IsTextKeyframe(nil) || IsTextKeyframe([]byte("TEXT")) {
		t.Fatal("not frames taken for keyframes")
	}
	if _, err := d.Decode([]byte("TEXT\x00\x01\x00\x01\x00")); err == nil {
		t.Fatal("the retired TEXT header accepted")
	}
	if _, ok := TextGlyphPattern(-5); ok {
		t.Fatal("a glyph for a bad code point")
	}
}

// colourFrame is a w x h YCbCr 4:4:4 frame of many colours that drift with t.
func colourFrame(w, h, t int) TextVideoFrame {
	d := make([]byte, w*h*3)
	for i := 0; i < w*h; i++ {
		x, y := i%w, i/w
		d[3*i] = byte(x*7 + y*13 + t*29)
		d[3*i+1] = byte(x*31 + t*17)
		d[3*i+2] = byte(y*23 + t*11)
	}
	return TextVideoFrame{Data: d, Width: w, Height: h}
}

// TestTextVideoPalette fills the palette past its size, wraps the colour
// index's generations and feeds the decoder frames it has no base for.
func TestTextVideoPalette(t *testing.T) {
	e := NewTextVideoEncoder(false, 0, 0, false)
	e.SetRefs(true)
	d := NewTextVideoDecoder()
	var frames [][]byte
	for f := 0; f < 12; f++ {
		if f == 7 {
			e.codeGen = 1<<24 - 1 // the generations wrap
		}
		b, err := e.Encode(colourFrame(160, 80, f), 40, 20)
		if err != nil {
			t.Fatal(err)
		}
		frames = append(frames, bytes.Clone(b))
		if _, err := d.Decode(b); err != nil {
			t.Fatalf("frame %d: %v", f, err)
		}
	}
	// A change frame without its base: refused.
	// Change frames, with and without numbers, given a decoder without
	// their base: refused.
	for _, refs := range []bool{false, true} {
		e := NewTextVideoEncoder(false, 0, 0, false)
		e.SetRefs(refs)
		d := NewTextVideoDecoder()
		var change [][]byte
		for f := 0; f < 6; f++ {
			b, err := e.Encode(textTestFrame(64, 48, f), 16, 6)
			if err != nil {
				t.Fatal(err)
			}
			if _, err := d.Decode(b); err != nil {
				t.Fatal(err)
			}
			if !IsTextKeyframe(b) && len(b) > 0 {
				change = append(change, bytes.Clone(b))
			}
		}
		if len(change) == 0 {
			t.Fatal("no change frames")
		}
		if _, err := NewTextVideoDecoder().Decode(change[len(change)-1]); err == nil {
			t.Fatalf("refs %v: a change frame decoded without its base", refs)
		}
		d.ResetBase()
		if _, err := d.Decode(change[len(change)-1]); err == nil && !refs {
			t.Fatal("a change frame decoded after ResetBase")
		}
		if refs {
			bad := bytes.Clone(change[0])
			bad[3] = 0 // the reference's distance
			if _, err := NewTextVideoDecoder().Decode(bad); err == nil {
				t.Fatal("a reference of itself accepted")
			}
		}
	}
	// Mismatches counted against a threshold.
	if n := e.codeIndices(make([]paletteColor, 4), make([]byte, 4), 0); n < 0 {
		t.Fatal("negative mismatches")
	}
}

// TestTextVideoRecover codes against an older frame, recovers from one no
// longer kept, rounds a tall frame's scaling down, and cycles the palette
// matcher's generations.
func TestTextVideoRecover(t *testing.T) {
	e := NewTextVideoEncoder(false, 0, 0, false)
	e.SetRefs(true)
	d := NewTextVideoDecoder()
	enc := func(f int) {
		b, err := e.Encode(textTestFrame(64, 48, f), 16, 6)
		if err != nil {
			t.Fatal(err)
		}
		if _, err := d.Decode(b); err != nil {
			t.Fatalf("frame %d: %v", f, err)
		}
	}
	for f := 0; f < 5; f++ {
		enc(f)
	}
	e.CodeAgainst(2) // the decoder's last is 4: the size from frame 2
	enc(5)
	e.RecoverFrom(60000) // not kept: a keyframe
	enc(6)
	if _, err := e.Encode(textTestFrame(1, 11, 0), 1, 15); err != nil {
		t.Fatal(err)
	}
	// A full frame against a frame the decoder does not hold.
	full := []byte{compactHeaderTag | frameTypeFull + frameTypeRefs, 16, 6, 5, 0, 1, 0, 0}
	if _, err := NewTextVideoDecoder().Decode(full); err != ErrTextNoBase {
		t.Fatalf("a full frame without its reference: %v", err)
	}
	m := &e.match // the encoder's, sized by its frames
	for i := 0; i < 300; i++ {
		m.refresh(paletteColor{byte(i), byte(i * 3), byte(i * 7)})
		m.forget()
	}
}

// TestSplitVideoScenario runs split video as a call does, at every
// subsampling and up to high qualities: keyframes every few frames, frames
// skipped when unchanged, frames lost on the way, recovery from and coding
// against the frames the receiver holds (known and unknown numbers).
func TestSplitVideoScenario(t *testing.T) {
	for _, ratio := range []image.YCbCrSubsampleRatio{image.YCbCrSubsampleRatio444, image.YCbCrSubsampleRatio420,
		image.YCbCrSubsampleRatio422, image.YCbCrSubsampleRatio440, image.YCbCrSubsampleRatio411} {
		enc, _ := splitSourceTestEncoder()
		enc.KeyEvery, enc.SkipUnchanged = 9, true
		dec := NewSplitVideoDecoder(NewDecoder())
		for f := 0; f < 30; f++ {
			q := []int{20, 60, 90, 95, 40, 99, 10, 75}[f%8]
			frame := sceneFrame(f/3, 72, 48, ratio) // three frames alike in a row
			switch f {
			case 11:
				enc.RecoverFrom(enc.LastID() - 2)
			case 14:
				enc.CodeAgainst(enc.LastID()-1, 60000)
			case 19:
				enc.RecoverFrom(60000) // unknown: a keyframe
			case 23:
				enc.ForceKeyframe()
			}
			b, _, _, _, err := enc.Encode(frame, q)
			if err != nil {
				t.Fatalf("%v frame %d: %v", ratio, f, err)
			}
			if len(b) == 0 || f == 10 || f == 13 {
				continue // unchanged, or lost on the way
			}
			if _, _, _, _, _, err := dec.Decode(b); err != nil && f != 11 && f != 14 {
				t.Fatalf("%v frame %d: decode: %v", ratio, f, err)
			}
			dec.LastGood()
			dec.LastMark()
			enc.LastKey()
			enc.LastRefresh()
		}
		if _, err := dec.Picture(); err != nil {
			t.Log(err)
		}
	}
}

// TestSplitVideoRefresh moves a scene, then holds it, at the qualities a
// refresh after a motion works at, in every subsampling.
func TestSplitVideoRefresh(t *testing.T) {
	for _, ratio := range []image.YCbCrSubsampleRatio{image.YCbCrSubsampleRatio444, image.YCbCrSubsampleRatio420,
		image.YCbCrSubsampleRatio422, image.YCbCrSubsampleRatio440} {
		for _, q := range []int{30, 38, 45, 49} {
			enc, _ := splitSourceTestEncoder()
			enc.SkipUnchanged = true
			dec := NewSplitVideoDecoder(NewDecoder())
			for f := 0; f < 24; f++ {
				b, _, _, _, err := enc.Encode(sceneFrame(min(f, 8), 140, 80, ratio), q)
				if err != nil {
					t.Fatal(err)
				}
				if len(b) > 0 {
					if _, _, _, _, _, err := dec.Decode(b); err != nil {
						t.Fatalf("%v q%d frame %d: %v", ratio, q, f, err)
					}
				}
			}
		}
	}
}

// TestSplitVideoRing codes more frames than the ring keeps (the last
// frames and the marks fill and turn over), then numbers past 65535 back
// onto frames still kept (a long call): the old frames' planes go spare,
// a frame kept twice once.
func TestSplitVideoRing(t *testing.T) {
	enc, _ := splitSourceTestEncoder()
	enc.SkipUnchanged = true
	dec := NewSplitVideoDecoder(NewDecoder())
	code := func(f int) {
		b, _, _, _, err := enc.Encode(sceneFrame(f, 24, 16, image.YCbCrSubsampleRatio420), 40)
		if err != nil {
			t.Fatalf("frame %d: %v", f, err)
		}
		if len(b) > 0 {
			if _, _, _, _, _, err := dec.Decode(b); err != nil {
				t.Fatalf("frame %d: decode: %v", f, err)
			}
		}
	}
	n := videoMarkEvery*videoMarks + 2*videoKeep
	for f := 0; f < n; f++ {
		code(f)
	}
	enc.id -= videoKeep / 2 // wrapped: on frames the ring still holds
	enc.id -= enc.id % videoMarkEvery
	for f := n; f < n+videoKeep; f++ {
		code(f)
	}
}

// TestBlockVideoStillAfterMotion moves a scene, holds it long (the rough
// tiles refreshed, the tiles aged), moves it again and resyncs, at low
// qualities through the ladder and plainly (and lossless: the atlas from
// its RGBA), in both modes.
func TestBlockVideoStillAfterMotion(t *testing.T) {
	for _, chat := range []bool{false, true} {
		for _, q := range []int{0, 10, 25, 40, 100} {
			if chat && q == 100 {
				continue // the chat mode's luma is grey: lossless refuses a colour frame
			}
			enc := NewBlockVideoEncoder(NewEncoder())
			enc.Chat = chat
			dec := NewBlockVideoDecoder(NewDecoder())
			pos := 0
			for f := 0; f < 48; f++ {
				if f < 6 || f >= 36 && f < 40 {
					pos++
				}
				if f == 42 {
					enc.Resync(enc.FrameNumber() - 4)
				}
				frame := sceneFrame(pos, 96, 64, image.YCbCrSubsampleRatio420)
				var b []byte
				var err error
				if q%20 == 0 && q < 100 {
					b, err = enc.EncodeLadder(frame, q)
				} else {
					b, err = enc.Encode(frame, q)
				}
				if err != nil {
					t.Fatalf("chat %v q%d frame %d: %v", chat, q, f, err)
				}
				if len(b) == 0 {
					continue
				}
				if err := dec.Decode(bytes.Clone(b)); err != nil {
					t.Fatalf("chat %v q%d frame %d: decode: %v", chat, q, f, err)
				}
			}
		}
	}
}

// TestBlockVideoEmptyFrame refuses an empty frame in both modes.
func TestBlockVideoEmptyFrame(t *testing.T) {
	for _, chat := range []bool{false, true} {
		enc := NewBlockVideoEncoder(NewEncoder())
		enc.Chat = chat
		if _, err := enc.Encode(image.NewYCbCr(image.Rect(0, 0, 0, 0), image.YCbCrSubsampleRatio420), 30); err == nil {
			t.Fatalf("chat %v: an empty frame coded", chat)
		}
	}
}

// TestBlockVideoOtherSubsampling codes block video from 4:4:0 and 4:1:1
// frames (read pixel by pixel, not by rows), moving and still, through
// the ladder (subtiles at its low qualities) in both modes.
func TestBlockVideoOtherSubsampling(t *testing.T) {
	for _, ratio := range []image.YCbCrSubsampleRatio{image.YCbCrSubsampleRatio440, image.YCbCrSubsampleRatio411} {
		for _, chat := range []bool{false, true} {
			for _, q := range []int{10, 50} {
				enc := NewBlockVideoEncoder(NewEncoder())
				enc.Chat = chat
				dec := NewBlockVideoDecoder(NewDecoder())
				pos := 0
				for f := 0; f < 20; f++ {
					if f < 8 || f >= 16 {
						pos++
					}
					b, err := enc.EncodeLadder(sceneFrame(pos, 70, 45, ratio), q) // partial tiles and macroblocks
					if err != nil {
						t.Fatalf("%v chat %v q%d frame %d: %v", ratio, chat, q, f, err)
					}
					if len(b) == 0 {
						continue
					}
					if err := dec.Decode(bytes.Clone(b)); err != nil {
						t.Fatalf("%v chat %v q%d frame %d: decode: %v", ratio, chat, q, f, err)
					}
				}
			}
		}
	}
}

// TestSplitVideoEmpty refuses an empty frame.
func TestSplitVideoEmpty(t *testing.T) {
	enc, _ := splitSourceTestEncoder()
	if _, _, _, _, err := enc.Encode(image.NewYCbCr(image.Rect(0, 0, 0, 0), image.YCbCrSubsampleRatio420), 40); err == nil {
		t.Fatal("an empty frame coded")
	}
}

// TestSplitVideoStillAgainstOlder skips unchanged frames at one quality
// while coding against an older frame the receiver holds.
func TestSplitVideoStillAgainstOlder(t *testing.T) {
	enc, _ := splitSourceTestEncoder()
	enc.SkipUnchanged = true
	dec := NewSplitVideoDecoder(NewDecoder())
	for f := 0; f < 16; f++ {
		if f >= 6 && f%3 == 0 {
			enc.CodeAgainst(enc.LastID() - 1)
		}
		b, _, _, _, err := enc.Encode(sceneFrame(min(f, 4), 72, 48, image.YCbCrSubsampleRatio420), 30)
		if err != nil {
			t.Fatal(err)
		}
		if len(b) > 0 {
			if _, _, _, _, _, err := dec.Decode(b); err != nil {
				t.Fatalf("frame %d: %v", f, err)
			}
		}
	}
}

// TestBlockVideoChatWhite codes a white frame in the chat mode at a low
// quality: its luma a multiple of a coarse step, under 256.
func TestBlockVideoChatWhite(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	enc.Chat = true
	white := sceneFrame(0, 64, 48, image.YCbCrSubsampleRatio420)
	for i := range white.Y {
		white.Y[i] = 255
	}
	if _, err := enc.Encode(white, 0); err != nil {
		t.Fatal(err)
	}
}

// TestTextVideoSkipAfterRecover skips an empty change frame only when the
// last frame sent shows the same: coded against an older frame, it may not.
func TestTextVideoSkipAfterRecover(t *testing.T) {
	e := NewTextVideoEncoder(false, 0, 0, false)
	e.SetRefs(true)
	e.SetSkipEmpty(true)
	d := NewTextVideoDecoder()
	var ids []uint16
	for _, f := range []int{0, 1, 2, 1} {
		if len(ids) == 3 {
			e.RecoverFrom(ids[1]) // frame 1 again against frame 1: unchanged, but 2 was sent last
		}
		b, err := e.Encode(textTestFrame(64, 48, f), 16, 6)
		if err != nil {
			t.Fatal(err)
		}
		if b == nil {
			t.Fatalf("frame %d skipped", len(ids))
		}
		if _, err := d.Decode(b); err != nil {
			t.Fatal(err)
		}
		id, _ := d.LastGood()
		ids = append(ids, id)
	}
}

// TestBlockVideoOneTile codes frames of a single tile and of a single
// subtile: no shift keeps a copy inside the frame, so none is found.
func TestBlockVideoOneTile(t *testing.T) {
	for _, side := range []int{16, 8} {
		enc := NewBlockVideoEncoder(NewEncoder())
		dec := NewBlockVideoDecoder(NewDecoder())
		for f := 0; f < 8; f++ {
			b, err := enc.EncodeLadder(sceneFrame(f*3, side, side, image.YCbCrSubsampleRatio420), 10)
			if err != nil {
				t.Fatal(err)
			}
			if len(b) > 0 {
				if err := dec.Decode(bytes.Clone(b)); err != nil {
					t.Fatalf("%d: frame %d: %v", side, f, err)
				}
			}
		}
	}
}
