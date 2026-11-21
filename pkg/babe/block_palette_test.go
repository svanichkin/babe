package babe

import (
	"bytes"
	"image"
	"testing"
)

func paletteFrame(n, w, h int) *image.YCbCr {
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

func TestBlockAdaptivePaletteRecovery(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	enc.UseAdaptivePalette()
	dec := NewBlockVideoDecoder(NewDecoder())
	dec.UseAdaptivePalette()
	for i := 0; i < 24; i++ {
		if i == 15 {
			enc.ForceKeyframe()
		}
		b, err := enc.Encode(paletteFrame(i, 64, 48), 50)
		if err != nil {
			t.Fatalf("encode %d: %v", i, err)
		}
		if b == nil || (i >= 10 && i < 15) {
			continue
		}
		if err = dec.Decode(b); err != nil {
			t.Fatalf("decode %d: %v", i, err)
		}
		if !bytes.Equal(enc.Shown().Pix, dec.Picture().Pix) {
			t.Fatalf("different frame %d", i)
		}
	}
}

func TestBlockPaletteRoundTrip(t *testing.T) {
	for _, size := range [][2]int{{4, 4}, {32, 24}, {33, 25}} {
		for _, q := range []int{0, 35, 70, 99} {
			f := paletteFrame(1, size[0], size[1])
			plain := NewEncoder()
			pal := NewEncoder()
			pal.BlockPalette = true
			b, err := plain.Encode(f, q, false)
			if err != nil {
				t.Fatal(err)
			}
			want, err := NewDecoder().Decode(b, false)
			if err != nil {
				t.Fatal(err)
			}
			b, err = pal.Encode(f, q, false)
			if err != nil {
				t.Fatalf("%v q%d encode: %v", size, q, err)
			}
			got, err := NewDecoder().Decode(b, false)
			if err != nil {
				t.Fatalf("%v q%d decode: %v", size, q, err)
			}
			if !bytes.Equal(want.Pix, got.Pix) {
				t.Fatalf("%v q%d pixels differ", size, q)
			}
		}
	}
}
