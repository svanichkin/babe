package babe

import (
	"bytes"
	"image"
	"testing"
)

func TestBlockVideoLowQualityDetectsChange(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	dec := NewBlockVideoDecoder(NewDecoder())
	enc.UseAdaptivePalette()
	dec.UseAdaptivePalette()
	frame := image.NewYCbCr(image.Rect(0, 0, 64, 48), image.YCbCrSubsampleRatio444)
	for i := range frame.Y {
		frame.Y[i] = 32
		frame.Cb[i] = 128
		frame.Cr[i] = 128
	}
	b, err := enc.EncodeLadder(frame, 0)
	if err != nil {
		t.Fatal(err)
	}
	if err = dec.Decode(b); err != nil {
		t.Fatal(err)
	}
	for i := range frame.Y {
		frame.Y[i] = 64
	}
	b, err = enc.EncodeLadder(frame, 0)
	if err != nil {
		t.Fatal(err)
	}
	if len(b) == 0 {
		t.Fatal("visible change held at q0")
	}
	if err = dec.Decode(b); err != nil {
		t.Fatal(err)
	}
	if !bytes.Equal(enc.Shown().Pix, dec.Picture().Pix) {
		t.Fatal("encoder and decoder differ")
	}
}

func TestBlockVideoStaticCameraDoesNotRetransmit(t *testing.T) {
	for _, ratio := range []image.YCbCrSubsampleRatio{image.YCbCrSubsampleRatio444, image.YCbCrSubsampleRatio420} {
		enc := NewBlockVideoEncoder(NewEncoder())
		enc.UseAdaptivePalette()
		frame := image.NewYCbCr(image.Rect(0, 0, 65, 49), ratio)
		for i := range frame.Y {
			frame.Y[i] = byte(i*37 + i/65*19)
		}
		for i := range frame.Cb {
			frame.Cb[i], frame.Cr[i] = byte(i*13), byte(i*29)
		}
		if b, err := enc.EncodeLadder(frame, 0); err != nil || len(b) == 0 {
			t.Fatalf("%v: keyframe: %v", ratio, err)
		}
		for i := 0; i < 20; i++ {
			b, err := enc.EncodeLadder(frame, 0)
			if err != nil || len(b) != 0 {
				t.Fatalf("%v: static frame %d: %d bytes, %v", ratio, i, len(b), err)
			}
		}
	}
}

func TestBlockVideoAccumulatesCameraChanges(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	frame := image.NewYCbCr(image.Rect(0, 0, 32, 32), image.YCbCrSubsampleRatio444)
	for i := range frame.Y {
		frame.Y[i], frame.Cb[i], frame.Cr[i] = 32, 128, 128
	}
	if _, err := enc.EncodeLadder(frame, 0); err != nil {
		t.Fatal(err)
	}
	for step := 1; step <= 6; step++ {
		for i := range frame.Y {
			frame.Y[i] = byte(32 + step*4)
		}
		b, err := enc.EncodeLadder(frame, 0)
		if err != nil {
			t.Fatal(err)
		}
		if step < 6 && len(b) != 0 {
			t.Fatalf("step %d updated too early", step)
		}
		if step == 6 && len(b) == 0 {
			t.Fatal("accumulated change was not sent")
		}
	}
}

func TestBlockVideoMatchesCameraReference(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	dec := NewBlockVideoDecoder(NewDecoder())
	enc.UseAdaptivePalette()
	dec.UseAdaptivePalette()
	first := paletteFrame(0, 64, 64)
	for y := 0; y < 64; y++ {
		for x := 0; x < 64; x++ {
			i := y*64 + x
			first.Y[i], first.Cb[i], first.Cr[i] = byte((x*3+y*2+(x/8%2)*60+(y/11)*9)%256), 128, 128
		}
	}
	b, err := enc.EncodeLadder(first, 0)
	if err != nil {
		t.Fatal(err)
	}
	if err = dec.Decode(b); err != nil {
		t.Fatal(err)
	}
	next := image.NewYCbCr(first.Rect, image.YCbCrSubsampleRatio444)
	for y := 0; y < 64; y++ {
		for x := 0; x < 64; x++ {
			i := y*64 + x
			j := y*64 + max(0, x-1)
			next.Y[i], next.Cb[i], next.Cr[i] = first.Y[j], first.Cb[j], first.Cr[j]
		}
	}
	limit := 20 * 16 * 16
	tx, ty := -1, -1
	for yy := 0; yy < 4 && tx < 0; yy++ {
		for xx := 0; xx < 4; xx++ {
			if _, _, ok := enc.dec.bestCopy(&enc.dec.refs[0], next, xx, yy, limit, true); ok {
				continue
			}
			sx, sy, ok := enc.dec.bestCopy(&enc.sourceRefs[0], next, xx, yy, limit, true)
			if ok && enc.dec.tileMeanOff(&enc.dec.refs[0], next, xx, yy, sx, sy, 0)*10 <= enc.dec.tileMean(next, xx, yy, 0, 0)*9 {
				tx, ty = xx, yy
				break
			}
		}
	}
	if tx < 0 {
		t.Fatal("test requires a useful camera-reference copy")
	}
	b, err = enc.EncodeLadder(next, 0)
	if err != nil {
		t.Fatal(err)
	}
	if len(b) == 0 || enc.tiles.mode[ty*4+tx] != tileCopy {
		t.Fatal("matching camera tile was not copied")
	}
	if err = dec.Decode(b); err != nil {
		t.Fatal(err)
	}
	if !bytes.Equal(enc.Shown().Pix, dec.Picture().Pix) {
		t.Fatal("encoder and decoder differ")
	}
}
