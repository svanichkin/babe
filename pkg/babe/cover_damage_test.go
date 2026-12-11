package babe

import (
	"bytes"
	"encoding/binary"
	"fmt"
	"image"
	"image/color"
	"math/rand"
	"testing"
)

// damagePhoto is a smooth picture with texture and an edge.
func damagePhoto(w, h int, seed int64) *image.RGBA {
	rng := rand.New(rand.NewSource(seed))
	im := image.NewRGBA(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			v := 60 + x*120/max(1, w) + y*50/max(1, h) + rng.Intn(24)
			if (x-w/2)*(x-w/2)+(y-h/2)*(y-h/2) < w*h/9 {
				v += 50
			}
			im.Set(x, y, color.RGBA{uint8(min(255, v)), uint8(min(255, v*3/4+30)), uint8(min(255, 200-v/3)), 255})
		}
	}
	return im
}

// damageScreen is a screenshot-like picture: flat panels, strokes, text.
func damageScreen(w, h int) *image.RGBA {
	im := image.NewRGBA(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			c := color.RGBA{240, 240, 236, 255}
			switch {
			case y < h/6:
				c = color.RGBA{40, 80, 160, 255}
			case x < w/5:
				c = color.RGBA{220, 224, 230, 255}
			}
			if (x/3+y/5)%7 == 0 && y > h/4 && x > w/4 && (x%11 < 6) {
				c = color.RGBA{20, 20, 24, 255}
			}
			im.Set(x, y, c)
		}
	}
	return im
}

// damageCorpus encodes pictures in every mode and at several qualities.
func damageCorpus(t *testing.T) [][]byte {
	t.Helper()
	var out [][]byte
	pics := []image.Image{damagePhoto(70, 45, 1), damageScreen(64, 48), damagePhoto(9, 7, 2)}
	for _, mode := range []Mode{ModeBlock, ModeSplit, ModeText} {
		for pi, pic := range pics {
			for _, q := range []int{0, 12, 40, 75, 95, 100} {
				for _, bw := range []bool{false, true} {
					e := NewEncoder()
					e.Mode = mode
					if mode == ModeSplit {
						e.BTCLeaves, e.BTCFine, e.Fast, e.Blend = true, true, true, true
					}
					data, err := e.Encode(pic, q, bw)
					if err != nil {
						continue // refused (as lossless grey)
					}
					if pi > 0 && (q == 12 || q == 75) {
						continue
					}
					out = append(out, bytes.Clone(data))
				}
			}
		}
	}
	// Predicted values (block video's high qualities), odd sizes too.
	for _, pic := range []image.Image{damagePhoto(70, 45, 3), damageScreen(64, 48), damagePhoto(31, 17, 4)} {
		for _, q := range []int{80, 90, 99} {
			e := NewEncoder()
			e.blockPredict = true
			data, err := e.Encode(pic, q, false)
			if err != nil {
				t.Fatal(err)
			}
			out = append(out, bytes.Clone(data))
		}
	}
	return out
}

// decodeAll decodes data every way and reports a panic as an error.
func decodeAll(data []byte) (err error) {
	defer func() {
		if r := recover(); r != nil {
			err = fmt.Errorf("panic: %v", r)
		}
	}()
	NewDecoder().Decode(data, true)
	NewDecoder().DecodeNative(data)
	d := NewDecoder()
	if _, _, _, _, _, e := d.DecodePlanes(data); e == nil {
		d.Picture()
		d.PictureNative()
	}
	return nil
}

// TestDamageEveryMode truncates and corrupts files of every mode: the
// decoders must refuse or decode them, never panic.
func TestDamageEveryMode(t *testing.T) {
	for ci, data := range damageCorpus(t) {
		damageFile(t, ci, data)
	}
}

// damageFile decodes data whole, cut and corrupted.
func damageFile(t *testing.T, ci int, data []byte) {
	{
		if err := decodeAll(data); err != nil {
			t.Fatalf("file %d intact: %v", ci, err)
		}
		step := max(1, len(data)/100)
		for n := 0; n < len(data); n += step {
			if err := decodeAll(data[:n]); err != nil {
				t.Fatalf("file %d cut at %d: %v", ci, n, err)
			}
		}
		for i := 0; i < len(data); i += step {
			for _, x := range []byte{0x01, 0x80, 0xff} {
				bad := bytes.Clone(data)
				bad[i] ^= x
				if err := decodeAll(bad); err != nil {
					t.Fatalf("file %d byte %d ^%#x: %v", ci, i, x, err)
				}
				// BSP1 with its checksum made right: the damage reaches
				// the streams.
				if string(bad[:4]) == splitMagic && len(bad) >= bspHeaderSize && (i < 20 || i >= 24) {
					binary.BigEndian.PutUint32(bad[20:], bspChecksum(bad))
					if err := decodeAll(bad); err != nil {
						t.Fatalf("file %d byte %d ^%#x (checksum right): %v", ci, i, x, err)
					}
				}
			}
		}
	}
}
