package babe

import (
	"bytes"
	"errors"
	"testing"
)

// textTestFrame is a YCbCr 4:4:4 frame of w x h: a gradient, a coloured box
// moving with t and text-like stripes, so cells change between frames.
func textTestFrame(w, h, t int) TextVideoFrame {
	d := make([]byte, w*h*3)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			i := (y*w + x) * 3
			v := 40 + (x*120)/w + (y*60)/h
			cb, cr := 128, 128
			bx, by := (t*5)%w, (t*3)%h
			if x >= bx && x < bx+w/4 && y >= by && y < by+h/3 {
				v, cb, cr = 200, 60+t*7%100, 200-t*5%90
			}
			if y%8 < 2 && x%6 < 3 && x > w/2 {
				v = 20
			}
			d[i], d[i+1], d[i+2] = byte(v), byte(cb), byte(cr)
		}
	}
	return TextVideoFrame{Data: d, Width: w, Height: h}
}

func sameTextFrame(a, b *TextFrame) bool {
	return a.Cols == b.Cols && a.Rows == b.Rows && bytes.Equal(a.Glyphs, b.Glyphs) &&
		bytes.Equal(a.FgYCbCr, b.FgYCbCr) && bytes.Equal(a.BgYCbCr, b.BgYCbCr)
}

// TestTextVideoSettings codes frame sequences under each setting and checks
// that the decoder shows what the encoder expects.
func TestTextVideoSettings(t *testing.T) {
	const cols, rows = 24, 12
	type setup struct {
		name                     string
		bw, mirror, refs, skip   bool
		hold, keyEvery, toggleBW int
		forceKeyAt, restartAt    int
		resize                   bool
	}
	for _, s := range []setup{
		{name: "plain"},
		{name: "bw", bw: true},
		{name: "mirror", mirror: true},
		{name: "refs", refs: true},
		{name: "hold", hold: 30, skip: true},
		{name: "keys", keyEvery: 3},
		{name: "switches", toggleBW: 4, forceKeyAt: 6, restartAt: 9},
		{name: "refs hold", refs: true, hold: 20, keyEvery: 5},
		{name: "resize", resize: true, refs: true},
	} {
		t.Run(s.name, func(t *testing.T) {
			e := NewTextVideoEncoder(s.bw, s.keyEvery, 0, s.mirror)
			e.SetRefs(s.refs)
			e.SetShapeHold(s.hold)
			e.SetSkipEmpty(s.skip)
			e.SetHoldDebug(false)
			d := NewTextVideoDecoder()
			for f := 0; f < 14; f++ {
				c, r := cols, rows
				if s.resize && f >= 7 {
					c, r = cols+4, rows+2
				}
				if s.toggleBW > 0 && f%s.toggleBW == 0 {
					e.SetBW(f/s.toggleBW%2 == 1)
				}
				if f == s.forceKeyAt && f > 0 {
					e.ForceKeyframe()
				}
				if f == s.restartAt && f > 0 {
					e.Restart()
				}
				frame := textTestFrame(96, 72, f/2) // every other frame the same
				data, err := e.Encode(frame, c, r)
				if err != nil {
					t.Fatalf("frame %d: %v", f, err)
				}
				if data == nil {
					if !s.skip {
						t.Fatalf("frame %d: nil without SetSkipEmpty", f)
					}
					continue
				}
				got, err := d.Decode(data)
				if err != nil {
					t.Fatalf("frame %d: decode: %v", f, err)
				}
				if want := e.Expected(c, r); !sameTextFrame(got, want) {
					t.Fatalf("frame %d: decoded frame differs from the encoder's", f)
				}
				if f == 0 && !IsTextKeyframe(data) {
					t.Fatalf("first frame is not a keyframe")
				}
			}
		})
	}
}

// TestTextVideoLosses drops frames: without references the decoder refuses
// change frames until a keyframe; with them it recovers from the last good
// frame.
func TestTextVideoLosses(t *testing.T) {
	const cols, rows = 20, 10
	for _, refs := range []bool{false, true} {
		e := NewTextVideoEncoder(false, 0, 0, false)
		e.SetRefs(refs)
		d := NewTextVideoDecoder()
		lost := false
		for f := 0; f < 16; f++ {
			data, err := e.Encode(textTestFrame(80, 80, f), cols, rows)
			if err != nil {
				t.Fatal(err)
			}
			if f == 4 || f == 10 {
				lost = true
				if refs {
					id, ok := d.LastGood()
					if !ok {
						t.Fatal("no last good frame")
					}
					e.RecoverFrom(id)
				} else {
					d.ResetBase()
					e.ForceKeyframe()
				}
				continue // the frame is lost
			}
			got, err := d.Decode(data)
			if err != nil {
				t.Fatalf("refs %v frame %d: %v", refs, f, err)
			}
			if lost && !sameTextFrame(got, e.Expected(cols, rows)) {
				t.Fatalf("refs %v frame %d: not recovered", refs, f)
			}
			if refs && f == 12 {
				id, _ := d.LastGood()
				e.CodeAgainst(id)
			}
		}
	}
	// A change frame after ResetBase is refused with ErrTextNoBase.
	e := NewTextVideoEncoder(false, 0, 0, false)
	d := NewTextVideoDecoder()
	k, _ := e.Encode(textTestFrame(64, 64, 0), 16, 8)
	if _, err := d.Decode(k); err != nil {
		t.Fatal(err)
	}
	c, _ := e.Encode(textTestFrame(64, 64, 3), 16, 8)
	d.ResetBase()
	if _, err := d.Decode(c); !errors.Is(err, ErrTextNoBase) {
		t.Fatalf("change frame without base: %v", err)
	}
}

// TestTextVideoViews checks the self views and the package-level helpers.
func TestTextVideoViews(t *testing.T) {
	const cols, rows = 16, 8
	frame := textTestFrame(64, 64, 2)
	e := NewTextVideoEncoder(false, 0, 30, false)
	self := NewTextVideoEncoder(false, 0, 30, true)
	net, view, err := e.EncodeWithSelfView(frame, cols, rows, self)
	if err != nil || len(net) == 0 || view.Cols != cols || view.Rows != rows {
		t.Fatalf("EncodeWithSelfView: %v", err)
	}
	sv, err := e.SelfView(frame, cols, rows)
	if err != nil || sv.Width != cols*4 || sv.Height != rows*8 {
		t.Fatalf("SelfView: %v", err)
	}
	// A camera frame much larger than the cells: box scaled.
	for _, mirror := range []bool{false, true} {
		big := NewTextVideoEncoder(false, 0, 0, mirror)
		bd := NewTextVideoDecoder()
		for f := 0; f < 3; f++ {
			b, err := big.Encode(textTestFrame(640, 360, f), 40, 15)
			if err != nil {
				t.Fatal(err)
			}
			if _, err := bd.Decode(b); err != nil {
				t.Fatal(err)
			}
		}
	}
	data, err := TextEncode(frame, cols, rows)
	if err != nil {
		t.Fatal(err)
	}
	if _, err := TextDecode(data); err != nil {
		t.Fatal(err)
	}
	for _, bad := range []TextVideoFrame{{}, {Data: make([]byte, 5), Width: 2, Height: 2}} {
		if _, err := e.Encode(bad, cols, rows); err == nil {
			t.Fatal("bad frame accepted")
		}
	}
	if _, err := e.Encode(frame, 0, rows); err == nil {
		t.Fatal("zero columns accepted")
	}
	for _, cp := range TextGlyphCodepoints()[:8] {
		if _, ok := TextGlyphPattern(cp); !ok {
			t.Fatalf("glyph %d has no pattern", cp)
		}
	}
	px := func(x, y int) uint32 { return uint32((x*40+y*20)&255) * 0x010101 }
	_ = TextFindCharData(px, 0, 0, 0)
	_ = TextCreateCharData(px, 0, 0, TextGlyphCodepoints()[1], 0x0f0f0f0f)
}

// TestTextVideoDamage feeds truncated and corrupted frames: errors, no panics.
func TestTextVideoDamage(t *testing.T) {
	e := NewTextVideoEncoder(false, 0, 0, false)
	e.SetRefs(true)
	var frames [][]byte
	for f := 0; f < 4; f++ {
		data, err := e.Encode(textTestFrame(64, 48, f*3), 16, 6)
		if err != nil {
			t.Fatal(err)
		}
		frames = append(frames, append([]byte(nil), data...))
	}
	for _, data := range frames {
		for n := 0; n < len(data); n += max(1, len(data)/24) {
			d := NewTextVideoDecoder()
			d.Decode(frames[0])
			d.Decode(data[:n])
		}
		for i := range data {
			d := NewTextVideoDecoder()
			d.Decode(frames[0])
			bad := append([]byte(nil), data...)
			bad[i] ^= 0x5a
			d.Decode(bad)
		}
	}
	d := NewTextVideoDecoder()
	if _, err := d.Decode([]byte("x")); err == nil {
		t.Fatal("garbage accepted")
	}
}
