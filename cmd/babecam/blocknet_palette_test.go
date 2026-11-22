package main

import (
	"bytes"
	"image"
	"testing"
	"time"
)

func TestBlockNetAcknowledgedPaletteRecovery(t *testing.T) {
	sc := netScenario{at: func(time.Duration) pathState { return pathState{ping: 20 * time.Millisecond} }}
	n := newBlockNet(&sc)
	var now time.Duration
	n.path.clock = func() time.Duration { return now }
	for i := 0; i < 30; i++ {
		now = time.Duration(i) * 100 * time.Millisecond
		f := image.NewYCbCr(image.Rect(0, 0, 64, 48), image.YCbCrSubsampleRatio444)
		for y := 0; y < 48; y++ {
			for x := 0; x < 64; x++ {
				j := y*64 + x
				f.Y[j] = byte((x*13 + y*7 + i*11) % 256)
				f.Cb[j] = byte(80 + (x+i)%80)
				f.Cr[j] = byte(80 + (y+i)%80)
			}
		}
		if _, _, _, err := n.frame(f, 50); err != nil {
			t.Fatalf("frame %d: %v", i, err)
		}
		if i == 10 {
			n.pkts = nil
		} // lose the frame and wait for a keyframe request
	}
	now += time.Second
	n.receive(now)
	if n.img == nil || n.broken || n.keys < 2 {
		t.Fatalf("stream did not recover: image=%v broken=%v keys=%d", n.img != nil, n.broken, n.keys)
	}
	if !bytes.Equal(n.img.Pix, n.enc.Shown().Pix) {
		t.Fatal("receiver differs from sender after recovery")
	}
}
