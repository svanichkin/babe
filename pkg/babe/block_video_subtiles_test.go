package babe

import (
	"bytes"
	"encoding/binary"
	"image"
	"testing"
)

func TestBlockVideoSubtileRoundTrip(t *testing.T) {
	defer func(v int) { BlockVideoSubtilesBelow = v }(BlockVideoSubtilesBelow)
	BlockVideoSubtilesBelow = 101 // subtiles at every quality here
	for _, dims := range [][2]int{{64, 64}, {65, 49}, {32, 32}} {
		enc := NewBlockVideoEncoder(NewEncoder())
		dec := NewBlockVideoDecoder(NewDecoder())
		enc.UseAcknowledgedPalette()
		dec.UseAcknowledgedPalette()
		f := image.NewYCbCr(image.Rect(0, 0, dims[0], dims[1]), image.YCbCrSubsampleRatio444)
		for i := range f.Y {
			f.Y[i], f.Cb[i], f.Cr[i] = 64, 128, 128
		}
		b, err := enc.EncodeLadder(f, 20)
		if err != nil {
			t.Fatal(err)
		}
		if err = dec.Decode(b); err != nil {
			t.Fatal(err)
		}
		if err = enc.AcknowledgePaletteFrame(b); err != nil {
			t.Fatal(err)
		}
		before := append([]byte(nil), dec.Picture().Pix...)
		for y := 16; y < 24; y++ {
			for x := 16; x < 24; x++ {
				f.Y[y*dims[0]+x] = 220
			}
		}
		b, err = enc.EncodeLadder(f, 20)
		if err != nil {
			t.Fatal(err)
		}
		if len(b) == 0 || b[0] != 'S' {
			t.Fatalf("%v: expected subtile frame, got %q", dims, b)
		}
		if err = dec.Decode(b); err != nil {
			t.Fatalf("%v: %v", dims, err)
		}
		if !bytes.Equal(enc.Shown().Pix, dec.Picture().Pix) {
			t.Fatalf("%v: sender/receiver differ", dims)
		}
		for y := 16; y < 32 && y < dims[1]; y++ {
			for x := 16; x < 32 && x < dims[0]; x++ {
				if x < 24 && y < 24 {
					continue
				}
				i := y*dec.Picture().Stride + x*4
				if !bytes.Equal(before[i:i+4], dec.Picture().Pix[i:i+4]) {
					t.Fatalf("%v: unchanged quadrant moved at %d,%d", dims, x, y)
				}
			}
		}
		if err = enc.AcknowledgePaletteFrame(b); err != nil {
			t.Fatal(err)
		}
		for i := 0; i < 3; i++ {
			b, err = enc.EncodeLadder(f, 20)
			if err != nil || len(b) != 0 {
				t.Fatalf("%v: static frame %d: %d %v", dims, i, len(b), err)
			}
		}
	}
}

func TestBlockVideoSubtileMapRejectsInvalid(t *testing.T) {
	defer func(v int) { BlockVideoSubtilesBelow = v }(BlockVideoSubtilesBelow)
	BlockVideoSubtilesBelow = 101 // subtiles at every quality here
	for _, b := range [][]byte{nil, {1}, {1, 0}, {1, 1, 0, 0, 0, 0, 0}} {
		if _, err := decodeSubtiles(b, []byte{tileCode}, 16, 16, 1); err == nil {
			t.Fatalf("accepted %v", b)
		}
	}
}

func TestBlockVideoSubtileBrightnessCopy(t *testing.T) {
	defer func(v int) { BlockVideoSubtilesBelow = v }(BlockVideoSubtilesBelow)
	BlockVideoSubtilesBelow = 101 // subtiles at every quality here
	enc := NewBlockVideoEncoder(NewEncoder())
	dec := NewBlockVideoDecoder(NewDecoder())
	enc.UseAcknowledgedPalette()
	dec.UseAcknowledgedPalette()
	f := image.NewYCbCr(image.Rect(0, 0, 32, 32), image.YCbCrSubsampleRatio444)
	for i := range f.Y {
		f.Y[i], f.Cb[i], f.Cr[i] = 64, 128, 128
	}
	b, err := enc.EncodeLadder(f, 100)
	if err != nil {
		t.Fatal(err)
	}
	if err = dec.Decode(b); err != nil {
		t.Fatal(err)
	}
	if err = enc.AcknowledgePaletteFrame(b); err != nil {
		t.Fatal(err)
	}
	for y := 8; y < 16; y++ {
		for x := 8; x < 16; x++ {
			f.Y[y*32+x] = 88
		}
	}
	b, err = enc.EncodeLadder(f, 100)
	if err != nil {
		t.Fatal(err)
	}
	if err = dec.Decode(b); err != nil {
		t.Fatal(err)
	}
	_, _, _, _, _, inner, err := syncHeader(b, 0)
	if err != nil {
		t.Fatal(err)
	}
	if inner[0] != blockVideoSubtiles {
		t.Fatalf("expected subtile frame: %q", inner)
	}
	mapLen, k := binary.Uvarint(inner[1:])
	if k <= 0 {
		t.Fatal("invalid map")
	}
	rest := inner[1+k+int(mapLen):]
	subLen, n := binary.Uvarint(rest)
	if n <= 0 {
		t.Fatal("invalid submap")
	}
	subs, err := decodeSubtiles(rest[n:n+int(subLen)], dec.tiles.mode, 32, 32, 2)
	if err != nil {
		t.Fatal(err)
	}
	found := false
	for _, s := range subs {
		for _, v := range s {
			if v.mode == tileCopy && v.off != 0 {
				found = true
			}
		}
	}
	if !found {
		t.Fatal("brightness-adjusted copy not used")
	}
	if !bytes.Equal(enc.Shown().Pix, dec.Picture().Pix) {
		t.Fatal("encoder and decoder differ")
	}
}
