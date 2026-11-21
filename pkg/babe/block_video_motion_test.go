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
