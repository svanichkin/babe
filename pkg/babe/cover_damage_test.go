package babe

import (
	"bytes"
	"encoding/binary"
	"fmt"
	"image"
	"image/color"
	"image/draw"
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
			if string(data[:4]) == splitMagic && n >= bspHeaderSize {
				cut := bytes.Clone(data[:n]) // its checksum made right
				binary.BigEndian.PutUint32(cut[20:], bspChecksum(cut))
				if err := decodeAll(cut); err != nil {
					t.Fatalf("file %d cut at %d (checksum right): %v", ci, n, err)
				}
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

// TestDamageBlockSmall sets every byte of small block files to every
// value: the header's sizes, the streams' lengths and methods.
func TestDamageBlockSmall(t *testing.T) {
	for _, pic := range []image.Image{damagePhoto(9, 7, 5), damageScreen(16, 8)} {
		for _, q := range []int{20, 60, 90} {
			for _, predict := range []bool{false, true} {
				e := NewEncoder()
				e.blockPredict = predict
				data, err := e.Encode(pic, q, false)
				if err != nil {
					t.Fatal(err)
				}
				for i := range data {
					bad := bytes.Clone(data)
					for v := 0; v < 256; v++ {
						bad[i] = byte(v)
						if err := decodeAll(bad); err != nil {
							t.Fatalf("q%d byte %d = %d: %v", q, i, v, err)
						}
					}
				}
			}
		}
	}
}

// TestDamagePhotoLossless changes every byte of lossless photos of two
// and three bands a few ways; pictures of other types and with
// transparency refused; a flat picture goes to the other lossless coder.
func TestDamagePhotoLossless(t *testing.T) {
	e := NewEncoder()
	e.Mode = ModeSplit
	nrgba := image.NewNRGBA(image.Rect(0, 0, 20, 12))
	draw.Draw(nrgba, nrgba.Rect, damagePhoto(20, 12, 8), image.Point{}, draw.Src)
	if _, err := e.Encode(nrgba, 100, false); err != nil {
		t.Fatal(err)
	}
	if data, err := e.Encode(damageScreen(32, 24), 100, false); err != nil || string(data[:4]) == photoLosslessMagic {
		t.Fatalf("a flat picture as a photo: %v", err)
	}
	if _, err := e.Encode(image.NewNRGBA(nrgba.Rect), 100, false); err == nil {
		t.Fatal("transparent lossless accepted")
	}
	for _, pic := range []image.Image{damagePhoto(24, 260, 6), damagePhoto(16, 390, 7)} {
		data, err := e.Encode(pic, 100, false)
		if err != nil || string(data[:4]) != photoLosslessMagic {
			t.Fatalf("not a lossless photo: %v", err)
		}
		for _, bad := range [][]byte{data[:4], data[:12], append(bytes.Clone(data), 0)} {
			if err := decodeAll(bad); err != nil {
				t.Fatal(err)
			}
		}
		for i := 0; i < len(data); i++ {
			if i >= 300 && i < len(data)-300 {
				i += 36 // the residuals between: a few
			}
			o := data[i]
			for _, v := range []byte{o ^ 1, o ^ 2, o ^ 3, 0, 0x80, 0xff} {
				bad := bytes.Clone(data)
				bad[i] = v
				if err := decodeAll(bad); err != nil {
					t.Fatalf("byte %d = %d: %v", i, v, err)
				}
			}
		}
	}
}

// TestDamageSplitBands cuts and pads a split file of several bands at its
// stream lengths, the checksum made right, and damages its streams.
func TestDamageSplitBands(t *testing.T) {
	e := NewEncoder()
	e.Mode = ModeSplit
	data, err := e.Encode(damagePhoto(400, 300, 9), 90, false)
	if err != nil || data[19] < 2 {
		t.Fatalf("%d bands: %v", data[19], err)
	}
	fix := func(b []byte) []byte {
		binary.BigEndian.PutUint32(b[20:], bspChecksum(b))
		return b
	}
	var bad [][]byte
	for n := bspHeaderSize; n < bspHeaderSize+64; n++ {
		bad = append(bad, fix(bytes.Clone(data[:n])))
	}
	bad = append(bad, fix(append(bytes.Clone(data), 0)))
	for i := bspHeaderSize; i < bspHeaderSize+400; i++ { // the streams' starts
		b := bytes.Clone(data)
		b[i] ^= 0xff
		bad = append(bad, fix(b))
	}
	for i := len(data) / 2; i < len(data); i += len(data) / 40 {
		b := bytes.Clone(data)
		b[i] ^= 0x5a
		bad = append(bad, fix(b))
	}
	for i, b := range bad {
		if err := decodeAll(b); err != nil {
			t.Fatalf("%d: %v", i, err)
		}
	}
}

// TestDamageCtxRange decodes a context range stream changed at every
// byte to every value, cut, and into the wrong length.
func TestDamageCtxRange(t *testing.T) {
	src := make([]byte, 300)
	for i := range src {
		src[i] = byte(i * i % 7 * (i % 3) * 40) // the four contexts
	}
	data := encodeCtxRange(nil, src, ctxRangeCounts(src))
	out := make([]byte, len(src))
	if err := decodeCtxRangeInto(out, data); err != nil || !bytes.Equal(out, src) {
		t.Fatalf("intact: %v", err)
	}
	if decodeCtxRangeInto(make([]byte, len(src)+40), data) == nil || decodeCtxRangeInto(out[:len(src)-40], data) == nil {
		t.Fatal("a wrong length accepted")
	}
	for n := range data {
		decodeCtxRangeInto(out, data[:n])
	}
	for i := range data {
		bad := bytes.Clone(data)
		for v := range 256 {
			bad[i] = byte(v)
			decodeCtxRangeInto(out, bad)
		}
	}
}

// TestDamageTextStripes damages text files of several stripes: their
// lengths, a cut, and stripes of two widths put together.
func TestDamageTextStripes(t *testing.T) {
	enc := func(w, h int) []byte {
		e := NewEncoder()
		e.Mode = ModeText
		data, err := e.Encode(damagePhoto(w, h, 10), 100, false)
		if err != nil || data[12] < 2 {
			t.Fatalf("%dx%d: %d stripes: %v", w, h, data[12], err)
		}
		return bytes.Clone(data)
	}
	a, b := enc(640, 480), enc(480, 480)
	if err := decodeAll(a); err != nil {
		t.Fatal(err)
	}
	n := int(a[12])
	head := 13 + 4*(n-1)
	for i := 12; i < head+8; i++ {
		for _, v := range []byte{0, 1, 0x7f, 0xff} {
			bad := bytes.Clone(a)
			bad[i] = v
			if err := decodeAll(bad); err != nil {
				t.Fatalf("byte %d = %d: %v", i, v, err)
			}
		}
	}
	// a's first stripe, then b's others: two widths.
	hb := 13 + 4*(int(b[12])-1)
	la, lb := int(binary.BigEndian.Uint32(a[13:])), int(binary.BigEndian.Uint32(b[13:]))
	mixed := append(bytes.Clone(b[:hb]), a[head:head+la]...)
	binary.BigEndian.PutUint32(mixed[13:], uint32(la))
	mixed = append(mixed, b[hb+lb:]...)
	if _, err := NewDecoder().Decode(mixed, false); err == nil {
		t.Fatal("stripes of two widths decoded")
	}
}

// TestMergeLayoutShort reads merge layouts from size streams that end
// before the merged bit and inside the quadtree.
func TestMergeLayoutShort(t *testing.T) {
	for _, b := range [][]byte{nil, {0x80}} {
		r := newBitReader(b)
		if _, err := mergeLayout(&r, 16, 16, nil); err == nil {
			t.Fatalf("%x: a short layout read", b)
		}
	}
}

// TestDamagePayloadCounts checks payloads whose layout and counts do not
// agree: a merged channel's size stream empty, quad and pixel blocks past
// the block count, a model of fewer than two symbols.
func TestDamagePayloadCounts(t *testing.T) {
	raw := func(q int) []byte {
		e := NewEncoder()
		if _, err := e.Encode(damagePhoto(64, 48, 12), q, false); err != nil {
			t.Fatal(err)
		}
		return bytes.Clone(e.raw.Bytes())
	}
	merged := raw(10)
	h, chans := splitPayload(merged)
	if !h.merged {
		t.Fatal("not merged")
	}
	chans[0].st[0] = nil
	if validatePayloadExt(joinPayload(merged, 0, chans), false) == nil {
		t.Fatal("an empty merged layout accepted")
	}
	for _, q := range []int{90, 100} { // 1/2 blocks: quads and pixels
		quads := raw(q)
		h, chans := splitPayload(quads)
		if h.small != 1 || h.macro != 2 {
			t.Fatalf("q%d: blocks %d/%d", q, h.small, h.macro)
		}
		for _, n := range []int{0, 1, 3} {
			chans[0].blocks = n
			validatePayloadExt(joinPayload(quads, 0, chans), false)
		}
		if h.merged { // flagged (none merged): a group merged, never with macroblocks of 2
			chans[0].st[0] = bytes.Repeat([]byte{0xff}, len(chans[0].st[0]))
			if validatePayloadExt(joinPayload(quads, 0, chans), false) == nil {
				t.Fatal("merged macroblocks of 2 accepted")
			}
		}
	}
	var m byteRangeModel
	if _, err := readByteRangeModel(make([]byte, 32), 2, &m); err == nil {
		t.Fatal("a model of no symbols read")
	}
}

// TestLosslessPalette16 refuses a paletted picture with 16-bit colours at
// q100 (its colours not 8-bit).
func TestLosslessPalette16(t *testing.T) {
	p := image.NewPaletted(image.Rect(0, 0, 8, 8), color.Palette{color.RGBA64{1, 2, 3, 0xffff}, color.RGBA64{0xffff, 0, 0, 0xffff}})
	if _, err := NewEncoder().Encode(p, 100, false); err == nil {
		t.Fatal("a 16-bit palette coded losslessly")
	}
}

// TestDamageSplitHybrid changes the bytes of split files' block layers
// (a screen's cell colours, a photo's noisy cells above blendTop) a few
// ways, the
// checksum made right.
func TestDamageSplitHybrid(t *testing.T) {
	for _, c := range []struct {
		pic image.Image
		q   int
	}{{damageScreen(64, 48), 40}, {damagePhoto(64, 48, 13), 95}, {damageScreen(64, 48), 99}} {
		e := NewEncoder()
		e.Mode, e.Blend = ModeSplit, true
		data, err := e.Encode(c.pic, c.q, false)
		if err != nil {
			t.Fatal(err)
		}
		data = bytes.Clone(data)
		for i := bspHeaderSize; i < min(len(data), bspHeaderSize+400); i++ {
			for _, v := range []byte{0, 1, 2, 0x7f, 0x80, 0xff} {
				bad := bytes.Clone(data)
				bad[i] = v
				binary.BigEndian.PutUint32(bad[20:], bspChecksum(bad))
				if err := decodeAll(bad); err != nil {
					t.Fatalf("q%d byte %d = %d: %v", c.q, i, v, err)
				}
			}
		}
	}
}

// TestUnpackDeltaShort reads change frames cut inside their reference's
// number and inside their palettes.
func TestUnpackDeltaShort(t *testing.T) {
	var rh [videoHead]byte
	rh[12], rh[16] = 128|8|32, 32 // a luma palette of step 32
	head := func(uint16) ([videoHead]byte, []byte, bool) { return rh, nil, true }
	for _, data := range [][]byte{
		{videoDelta | videoRefBack, 0, 5},
		{videoDelta | videoRefID, 0, 5, 1},
		{videoDelta, 0, 5, 0, 0, 1}, // the checksum's half, then one byte of the palette
	} {
		if _, _, err := unpackDelta(data, head); err == nil {
			t.Fatalf("%x: a short frame read", data)
		}
	}
}
