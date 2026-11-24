package main

import (
	"bytes"
	"image"
	"testing"
	"time"
)

func TestRegionVideoRecoversLostLastPacket(t *testing.T) {
	old := netChoice
	netChoice = 1
	defer func() { netChoice = old }()
	now := time.Duration(0)
	down := false
	path := newNetPath(&netScenario{at: func(time.Duration) pathState { return pathState{down: down} }})
	path.clock = func() time.Duration { return now }
	c := regionVideo{sc: 1, path: path}
	im := image.NewYCbCr(image.Rect(0, 0, 97, 43), image.YCbCrSubsampleRatio444)
	frame := func() int {
		now += time.Second / 30
		_, n, err := c.run(im, nil, 100)
		if err != nil {
			t.Fatal(err)
		}
		return n
	}
	for i := 0; i < 30; i++ {
		frame()
	}
	if frame() != 0 || c.shown == nil {
		t.Fatal("steady direct cost or missing first picture")
	}
	down = true
	for i := range im.Y {
		im.Y[i] = 92
	}
	frame()
	for i := 0; i < 30; i++ {
		frame()
	}
	if bytes.Equal(c.dec.Picture().Y, im.Y) {
		t.Fatal("lost frame reached receiver")
	}
	down = false
	for i := 0; i < 120; i++ {
		frame()
	}
	if !bytes.Equal(c.dec.Picture().Y, im.Y) || frame() != 0 {
		t.Fatal("did not recover and go silent")
	}
	// Switching back to the normal BabeCam path starts fresh peers.
	netChoice = 0
	if frame() == 0 || c.dec.Sequence() != 1 {
		t.Fatal("path switch kept old sequence")
	}
}
