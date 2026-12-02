package babe

import (
	"bytes"
	"image"
	"testing"
)

func splitSourceTestEncoder() (*SplitVideoEncoder, *SplitVideoDecoder) {
	e := NewEncoder()
	e.Mode = ModeSplit
	e.LumaSplit = true
	e.ChromaSplit = true
	e.JointSplit = true
	e.BTCLeaves = true
	e.BTCFine = true
	e.Fast = true
	e.Blend = true
	return NewSplitVideoEncoder(e, NewDecoder()), NewSplitVideoDecoder(NewDecoder())
}

func TestSplitVideoCameraReference(t *testing.T) {
	enc, dec := splitSourceTestEncoder()
	enc.NoRefresh = true // the refresh after a motion (or a keyframe) recodes what stands: not these tests'
	f := paletteFrame(0, 64, 48)
	for i := 0; i < 12; i++ {
		if i == 8 {
			enc.CodeAgainst(3)
		}
		b, y, cb, cr, err := enc.Encode(f, 10)
		if err != nil {
			t.Fatalf("frame %d encode: %v", i, err)
		}
		_, _, dy, dcb, dcr, err := dec.Decode(b)
		if err != nil {
			t.Fatalf("frame %d decode: %v", i, err)
		}
		if !bytes.Equal(y, dy) || !bytes.Equal(cb, dcb) || !bytes.Equal(cr, dcr) {
			t.Fatalf("frame %d reference mismatch", i)
		}
		if i > 0 && len(b) > 256 {
			t.Fatalf("unchanged frame %d: %d bytes", i, len(b))
		}
	}
}

func TestSplitVideoCameraReferenceSubsampled(t *testing.T) {
	enc, _ := splitSourceTestEncoder()
	f := image.NewYCbCr(image.Rect(0, 0, 65, 49), image.YCbCrSubsampleRatio420)
	for i := range f.Y {
		f.Y[i] = byte(i * 11)
	}
	for i := range f.Cb {
		f.Cb[i], f.Cr[i] = byte(i*7), byte(i*13)
	}
	for i := 0; i < 4; i++ {
		if _, _, _, _, err := enc.Encode(f, 10); err != nil {
			t.Fatal(err)
		}
	}
}

func TestSplitVideoGradualChange(t *testing.T) {
	enc, _ := splitSourceTestEncoder()
	f := image.NewYCbCr(image.Rect(0, 0, 64, 64), image.YCbCrSubsampleRatio444)
	for i := range f.Y {
		f.Cb[i], f.Cr[i] = 128, 128
	}
	var first, last byte
	for step := 0; step <= 30; step++ {
		for i := range f.Y {
			f.Y[i] = byte(48 + step*2)
		}
		_, y, _, _, err := enc.Encode(f, 20)
		if err != nil {
			t.Fatal(err)
		}
		if step == 0 {
			first = y[0]
		}
		last = y[0]
	}
	if int(last)-int(first) < 20 {
		t.Fatalf("gradual change did not reach output: %d -> %d", first, last)
	}
}

func TestSplitVideoEmptyFrame(t *testing.T) {
	enc, dec := splitSourceTestEncoder()
	enc.SkipUnchanged = true
	enc.NoRefresh = true // the refresh after a motion (or a keyframe) recodes what stands: not these tests'
	frame := paletteFrame(0, 64, 48)
	b, _, _, _, err := enc.Encode(frame, 20)
	if err != nil || len(b) == 0 {
		t.Fatalf("keyframe: %d bytes, %v", len(b), err)
	}
	if _, _, _, _, _, err = dec.Decode(b); err != nil {
		t.Fatal(err)
	}
	id := enc.LastID()
	for i := 0; i < 12; i++ {
		b, _, _, _, err = enc.Encode(frame, 20)
		if err != nil || len(b) != 0 {
			t.Fatalf("unchanged %d: %d bytes, %v", i, len(b), err)
		}
		if enc.LastID() != id {
			t.Fatal("empty frame advanced reference")
		}
	}
	for i := range frame.Y {
		frame.Y[i] ^= 255
	}
	b, _, _, _, err = enc.Encode(frame, 20)
	if err != nil || len(b) == 0 {
		t.Fatalf("changed frame: %d bytes, %v", len(b), err)
	}
	if _, _, _, _, _, err = dec.Decode(b); err != nil {
		t.Fatal(err)
	}
	enc.ForceKeyframe()
	b, _, _, _, err = enc.Encode(frame, 20)
	if err != nil || len(b) == 0 || !enc.LastKey() {
		t.Fatalf("forced keyframe: %d bytes, %v", len(b), err)
	}
	if _, _, _, _, _, err = dec.Decode(b); err != nil {
		t.Fatal(err)
	}
	b, _, _, _, err = enc.Encode(frame, 30)
	if err != nil || len(b) == 0 {
		t.Fatalf("quality change: %d bytes, %v", len(b), err)
	}
}

func TestSplitVideoEmptyFrameWithCameraNoise(t *testing.T) {
	enc, _ := splitSourceTestEncoder()
	enc.SkipUnchanged = true
	enc.NoRefresh = true // the refresh after a motion (or a keyframe) recodes what stands: not these tests'
	frame := image.NewYCbCr(image.Rect(0, 0, 64, 64), image.YCbCrSubsampleRatio444)
	for i := range frame.Y {
		frame.Y[i], frame.Cb[i], frame.Cr[i] = 32, 128, 128
	}
	if b, _, _, _, err := enc.Encode(frame, 20); err != nil || len(b) == 0 {
		t.Fatalf("key %d %v", len(b), err)
	}
	for i := 0; i < 12; i++ {
		frame.Y[i] = 33
		b, _, _, _, err := enc.Encode(frame, 20)
		// With nothing moving one frame of three is decided
		// (SplitVideoQuiet): a frame of copies may go, nothing coded.
		if err != nil || len(b) > 64 {
			t.Fatalf("noise frame %d: %d bytes, %v", i, len(b), err)
		}
	}
}

func TestSplitVideoNoiseThresholdAccumulates(t *testing.T) {
	enc, _ := splitSourceTestEncoder()
	enc.SkipUnchanged = true
	frame := image.NewYCbCr(image.Rect(0, 0, 64, 64), image.YCbCrSubsampleRatio444)
	for i := range frame.Y {
		frame.Y[i], frame.Cb[i], frame.Cr[i] = 32, 128, 128
	}
	if _, _, _, _, err := enc.Encode(frame, 20); err != nil {
		t.Fatal(err)
	}
	sent := false
	for step := 1; step <= 12 && !sent; step++ {
		for i := range frame.Y {
			frame.Y[i] = byte(32 + step)
		}
		b, _, _, _, err := enc.Encode(frame, 20)
		if err != nil {
			t.Fatal(err)
		}
		// Up to 2 levels stand (the still floor); a flat 64 x 64 of a new
		// level is a few bytes.
		if step <= 2 && len(b) != 0 {
			t.Fatalf("noise step %d: %d bytes", step, len(b))
		}
		sent = len(b) > 0
	}
	if !sent {
		t.Fatal("accumulated change skipped")
	}
}
