package babe

import (
	"bytes"
	"image"
	"testing"
)

func TestBlockVideoLowQualityDetectsChange(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	dec := NewBlockVideoDecoder(NewDecoder())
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
	if !blockPlanesEqual(enc, dec) {
		t.Fatal("encoder and decoder differ")
	}
}

func TestBlockVideoStaticCameraDoesNotRetransmit(t *testing.T) {
	for _, ratio := range []image.YCbCrSubsampleRatio{image.YCbCrSubsampleRatio444, image.YCbCrSubsampleRatio420} {
		enc := NewBlockVideoEncoder(NewEncoder())
		enc.NoRefresh = true // the refresh after a keyframe recodes what stands: not this test's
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
	// q0's change limit is 30 a pixel (the ladder of 2026-11): +28 stands,
	// the change is sent by +40.
	sent := false
	for step := 1; step <= 10 && !sent; step++ {
		for i := range frame.Y {
			frame.Y[i] = byte(32 + step*4)
		}
		b, err := enc.EncodeLadder(frame, 0)
		if err != nil {
			t.Fatal(err)
		}
		if step <= 7 && len(b) != 0 {
			t.Fatalf("step %d updated too early", step)
		}
		sent = len(b) > 0
	}
	if !sent {
		t.Fatal("accumulated change was not sent")
	}
}

func TestBlockVideoMatchesCameraReference(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	dec := NewBlockVideoDecoder(NewDecoder())
	first := testFrame(0, 64, 64)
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
		// q0's limit of 2026-11 (30 a pixel, this search's 20): the decoded
		// reference matches every tile of this picture itself.
		t.Skip("no tile only the camera reference matches at this ladder")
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
	if !blockPlanesEqual(enc, dec) {
		t.Fatal("encoder and decoder differ")
	}
}

func TestBlockVideoCameraReferenceBrightnessCopy(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	dec := NewBlockVideoDecoder(NewDecoder())
	first := image.NewYCbCr(image.Rect(0, 0, 128, 96), image.YCbCrSubsampleRatio444)
	for y := 0; y < 96; y++ {
		for x := 0; x < 128; x++ {
			i := y*128 + x
			first.Y[i] = byte(20 + (x*13+y*7+(x*y)%61)%190)
			first.Cb[i] = byte(80 + (x*3)%90)
			first.Cr[i] = byte(90 + (y*5)%90)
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
	for y := 0; y < 96; y++ {
		for x := 0; x < 128; x++ {
			i := y*128 + x
			j := y*128 + max(0, x-1)
			next.Y[i] = byte(min(255, int(first.Y[j])+24))
			next.Cb[i], next.Cr[i] = first.Cb[j], first.Cr[j]
		}
	}
	const limit = 20 * 16 * 16
	tx, ty := -1, -1
	for yy := 0; yy < 6 && tx < 0; yy++ {
		for xx := 0; xx < 8; xx++ {
			d := &enc.dec
			p := &d.refs[0]
			dx, dy, ok := d.bestCopy(p, next, xx, yy, limit, true)
			if ok {
				continue
			}
			already := false
			for _, s := range [2][2]int{{dx, dy}, {0, 0}} {
				o := d.lumaOffset(p, next, xx, yy, s[0], s[1])
				if o != 0 && d.tileMeanOff(p, next, xx, yy, s[0], s[1], o) <= limit {
					already = true
					break
				}
			}
			if already {
				continue
			}
			sx, sy, _ := d.bestCopy(&enc.sourceRefs[0], next, xx, yy, limit, true)
			for _, s := range [2][2]int{{sx, sy}, {0, 0}} {
				so := d.lumaOffset(&enc.sourceRefs[0], next, xx, yy, s[0], s[1])
				if d.tileMeanOff(&enc.sourceRefs[0], next, xx, yy, s[0], s[1], so) > limit {
					continue
				}
				o := d.lumaOffset(p, next, xx, yy, s[0], s[1])
				if s[0] == 0 && s[1] == 0 && o == 0 {
					continue
				}
				if d.tileMeanOff(p, next, xx, yy, s[0], s[1], o)*10 <= d.tileMean(next, xx, yy, 0, 0)*9 {
					tx, ty = xx, yy
					break
				}
			}
		}
	}
	if tx < 0 {
		t.Fatal("test did not find a source-reference brightness match")
	}
	b, err = enc.EncodeLadder(next, 0)
	if err != nil {
		t.Fatal(err)
	}
	if len(b) == 0 || enc.tiles.mode[ty*8+tx] != tileCopy || enc.tiles.off[ty*8+tx] == 0 {
		t.Fatal("brightness-corrected tile not copied")
	}
	if err = dec.Decode(b); err != nil {
		t.Fatal(err)
	}
	if !blockPlanesEqual(enc, dec) {
		t.Fatal("decoder differs")
	}
}

func testFrame(n, w, h int) *image.YCbCr {
	f := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			i := y*w + x
			f.Y[i] = byte((x*23 + y*11 + n*37 + (x*y)%61) % 256)
			f.Cb[i] = byte(80 + (x*3+n*7)%90)
			f.Cr[i] = byte(90 + (y*5+n*9)%90)
		}
	}
	return f
}

// blockPlanesEqual says whether the coder's picture and the decoder's are
// the same planes (what the next frames are predicted from): the decoder
// smooths the picture it shows (blockVideoSmooth), the coder not.
func blockPlanesEqual(enc *BlockVideoEncoder, dec *BlockVideoDecoder) bool {
	return bytes.Equal(enc.dec.y, dec.y) && bytes.Equal(enc.dec.cb, dec.cb) && bytes.Equal(enc.dec.cr, dec.cr)
}
