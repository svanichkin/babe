package babe

import (
	"bytes"
	"encoding/binary"
	"fmt"
	"image"
	"image/color"
	_ "image/png"
	"math/rand"
	"testing"
)

func TestRangeRoundTrip(t *testing.T) {
	rng := rand.New(rand.NewSource(42))
	for _, n := range []int{0, 1, 2, 31, 256, 4096, 65536} {
		for kind := 0; kind < 4; kind++ {
			src := make([]byte, n)
			for i := range src {
				switch kind {
				case 0:
					src[i] = 0
				case 1:
					src[i] = 255
				case 2:
					src[i] = byte(i)
				case 3:
					src[i] = byte(rng.Intn(256))
				}
			}
			for _, order := range []int{0, 4, 8} {
				packed := encodeRange(src, order)
				got, err := decodeRange(packed, n, order)
				if err != nil || !bytes.Equal(src, got) {
					t.Fatalf("n=%d kind=%d order=%d: %v", n, kind, order, err)
				}
				if _, err := decodeRange(packed[:len(packed)-1], n, order); err == nil {
					t.Fatal("accepted truncated range stream")
				}
			}
		}
	}
	if _, err := decodeRange(nil, 1, 255); err == nil {
		t.Fatal("accepted invalid model")
	}
}

func compressionTestImage() *image.RGBA {
	// Odd dimensions and a nonzero origin exercise both edge stripes and subimages.
	img := image.NewRGBA(image.Rect(7, 5, 72, 54))
	for y := img.Rect.Min.Y; y < img.Rect.Max.Y; y++ {
		for x := img.Rect.Min.X; x < img.Rect.Max.X; x++ {
			img.SetRGBA(x, y, color.RGBA{byte(x*7 + y*3), byte(x*3 + y*5), byte(x ^ y), 255})
		}
	}
	return img
}

func TestCompressionRoundTrip(t *testing.T) {
	img := compressionTestImage()
	e, d := NewEncoder(), NewDecoder()
	sawRange := false
	for _, q := range []int{0, 10, 19, 20, 39, 40, 59, 60, 70, 79, 80, 89, 90, 100} {
		for _, bw := range []bool{false, true} {
			if q == 100 && bw {
				continue // Converting this color image to grayscale would be lossy.
			}
			t.Run(fmt.Sprintf("q%d_bw%v", q, bw), func(t *testing.T) {
				e.Parallel = true
				encoded, err := e.Encode(img, q, bw)
				if err != nil {
					t.Fatal(err)
				}
				encoded = bytes.Clone(encoded)
				inner := encoded
				if string(encoded[:4]) == padMagic {
					// Sides not multiples of 4: the padded picture's stream
					// (block_pad.go).
					inner = append([]byte(blockMagic), encoded[len(padMagic)+1:]...)
				}
				if string(inner[:4]) == blockMagic {
					sawRange = true
				}
				payload := bytes.Clone(e.raw.Bytes())
				unpacked, err := decompressPayload(inner, nil, true)
				if err != nil || !bytes.Equal(unpacked, payload) {
					t.Fatalf("payload round trip: %v", err)
				}
				got, err := d.Decode(encoded, false)
				if err != nil {
					t.Fatal(err)
				}
				if got.Bounds().Dx() != img.Bounds().Dx() || got.Bounds().Dy() != img.Bounds().Dy() {
					t.Fatal("wrong dimensions")
				}
				e.Parallel, d.Parallel = false, false
				serial, err := e.Encode(img, q, bw)
				if err != nil || !bytes.Equal(encoded, serial) {
					t.Fatalf("serial encoder differs: %v", err)
				}
				got, err = d.Decode(serial, true)
				if err != nil {
					t.Fatal(err)
				}
				d.Parallel = true
				filtered := bytes.Clone(got.Pix)
				parallel, err := d.Decode(serial, true)
				if err != nil || !bytes.Equal(filtered, parallel.Pix) {
					t.Fatalf("postfilter decode: %v", err)
				}
			})
		}
	}
	if !sawRange {
		t.Fatal("test did not exercise the new container")
	}
}

func TestParallelEntropyReuse(t *testing.T) {
	e, d := NewEncoder(), NewDecoder()
	// Large inputs cross the entropy-worker threshold. Alternating dimensions
	// and channel counts checks buffer reuse after both growth and shrinkage.
	for _, size := range []image.Point{{257, 129}, {17, 9}, {129, 257}} {
		img := image.NewRGBA(image.Rect(0, 0, size.X, size.Y))
		for y := 0; y < size.Y; y++ {
			for x := 0; x < size.X; x++ {
				img.SetRGBA(x, y, color.RGBA{byte(x*7 + y*3), byte(x*3 + y*5), byte(x ^ y), 255})
			}
		}
		for _, bw := range []bool{false, true} {
			e.Parallel, d.Parallel = true, true
			parallel, err := e.Encode(img, 80, bw)
			if err != nil {
				t.Fatal(err)
			}
			parallel = bytes.Clone(parallel)
			decoded, err := d.Decode(parallel, false)
			if err != nil {
				t.Fatal(err)
			}
			pixels := bytes.Clone(decoded.Pix)
			e.Parallel, d.Parallel = false, false
			serial, err := e.Encode(img, 80, bw)
			if err != nil || !bytes.Equal(serial, parallel) {
				t.Fatalf("serial/parallel encoding differs: %v", err)
			}
			decoded, err = d.Decode(serial, false)
			if err != nil || !bytes.Equal(pixels, decoded.Pix) {
				t.Fatalf("serial/parallel decoding differs: %v", err)
			}
		}
	}
}

func TestQuantizedBlocks(t *testing.T) {
	// Values on opposite sides of the pattern threshold round to the same
	// output color. They must become solid instead of retaining a useless mask.
	for _, size := range []int{1, 2, 3, 4, 6, 8} {
		plane := make([]byte, size*size)
		for i := range plane {
			plane[i] = byte(127 + i%2)
		}
		var buf bytes.Buffer
		writer := newBitWriter(&buf)
		fg, bg, pattern, err := encodeBlockPlane(plane, size, size, 0, 0, size, size, 4, &writer)
		writer.flush()
		if err != nil || pattern || fg != 128 || bg != 128 || buf.Len() != 0 {
			t.Fatalf("size=%d fg=%d bg=%d pattern=%v err=%v", size, fg, bg, pattern, err)
		}
	}
	for v := 0; v < 256; v++ {
		if quantizeLevel(byte(v), 1) != byte(v) {
			t.Fatal("step=1 changed a color")
		}
		for _, step := range []int{2, 4, 8} {
			diff := int(quantizeLevel(byte(v), step)) - v
			if diff < -step/2 || diff > step/2 {
				t.Fatal("rounding exceeded error bound")
			}
		}
	}
}

func TestCorruptContainer(t *testing.T) {
	e := NewEncoder()
	d := NewDecoder()
	packed, err := e.Encode(compressionTestImage(), 10, false)
	if err != nil {
		t.Fatal(err)
	}
	packed, err = e.packer.compress(e.raw.Bytes(), nil, false)
	if err != nil {
		t.Fatal(err)
	}
	for _, n := range []int{0, 1, 3, 4, 18, 22, 25, 26, 30, 34, 38, len(packed) - 1} {
		if _, err := d.Decode(packed[:n], false); err == nil {
			t.Fatalf("accepted truncation at %d", n)
		}
	}
	// Not the last byte: the range coder's last byte decodes to other pixels
	// (the block stream has no checksum), no error.
	for _, offset := range []int{4, 9, 11, 13, 14, 18, 22, 26, 30, 34, 38} {
		bad := bytes.Clone(packed)
		bad[offset] ^= 0xff
		if _, err := d.Decode(bad, false); err == nil {
			t.Fatalf("accepted corruption at %d", offset)
		}
	}
	if _, err := d.Decode(append(bytes.Clone(packed), 0), false); err == nil {
		t.Fatal("accepted trailing bytes")
	}
	// Geometry must be checked before allocating a declared output stream.
	bad := binary.AppendUvarint(bytes.Clone(packed[:6]), 1<<32-1) // the width
	_, n := binary.Uvarint(packed[6:])
	bad = append(bad, packed[6+n:]...)
	if _, err := d.Decode(bad, false); err == nil {
		t.Fatal("accepted oversized image")
	}
	if _, err := d.Decode(packed, false); err != nil {
		t.Fatalf("decoder could not recover after errors: %v", err)
	}
}

func FuzzDecodeContainer(f *testing.F) {
	e := NewEncoder()
	_, err := e.Encode(compressionTestImage(), 10, false)
	if err != nil {
		f.Fatal(err)
	}
	packed, err := e.packer.compress(e.raw.Bytes(), nil, false)
	if err != nil {
		f.Fatal(err)
	}
	f.Add(packed)
	lossless, err := e.Encode(compressionTestImage(), 100, false)
	if err != nil {
		f.Fatal(err)
	}
	f.Add(bytes.Clone(lossless))
	f.Add([]byte(blockMagic))
	f.Fuzz(func(t *testing.T, data []byte) {
		// Keep mutation-driven memory use small while exercising actual decoding.
		if len(data) < 8 || string(data[:4]) != blockMagic {
			return
		}
		w, n := binary.Uvarint(data[6:])
		if n <= 0 || w > 128 {
			return
		}
		if h, k := binary.Uvarint(data[6+n:]); k <= 0 || h > 128 {
			return
		}
		d := NewDecoder()
		_, _ = d.Decode(data, false)
	})
}
