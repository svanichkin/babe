package main

import (
	"image"
	"testing"
	"time"
)

func TestSplitNetEmptyFrameAndLoss(t *testing.T) {
	n := newSplitNet(&netScenarios[1])
	frame := image.NewYCbCr(image.Rect(0, 0, 32, 32), image.YCbCrSubsampleRatio444)
	for i := range frame.Y {
		frame.Y[i], frame.Cb[i], frame.Cr[i] = 64, 128, 128
	}
	b, _, _, _, err := n.enc.Encode(frame, 20)
	if err != nil || len(b) == 0 {
		t.Fatalf("key: %v", err)
	}
	n.take(splitDgram{g: 0, data: b, src: frame.Y}, time.Second)
	if n.broken || n.img == nil {
		t.Fatal("key not decoded")
	}
	n.take(splitDgram{g: 1, src: frame.Y}, 2*time.Second)
	if n.broken {
		t.Fatal("empty frame broke stream")
	}
	n.take(splitDgram{g: 3, src: frame.Y}, 3*time.Second)
	if !n.broken || n.brokenFrames == 0 {
		t.Fatal("loss before empty frame not detected")
	}
}

func TestSplitVideoShowsLastPictureForEmptyFrame(t *testing.T) {
	oldNet := netChoice
	netChoice = 0
	defer func() { netChoice = oldNet }()
	c := &splitVideo{}
	frame := image.NewYCbCr(image.Rect(0, 0, 32, 32), image.YCbCrSubsampleRatio444)
	for i := range frame.Y {
		frame.Y[i], frame.Cb[i], frame.Cr[i] = 64, 128, 128
	}
	first, n, err := c.run(frame, nil, 20)
	if err != nil || first == nil || n == 0 {
		t.Fatalf("first: %d bytes, %v", n, err)
	}
	second, n, err := c.run(frame, nil, 20)
	if err != nil || second == nil || n != 0 {
		t.Fatalf("empty: %d bytes, %v", n, err)
	}
	if first != second {
		t.Fatal("empty frame did not retain last picture")
	}
	for i := range frame.Y {
		frame.Y[i] = 128
	}
	changed, n, err := c.run(frame, nil, 20)
	if err != nil || changed == nil || n == 0 {
		t.Fatalf("changed: %d bytes, %v", n, err)
	}
}
