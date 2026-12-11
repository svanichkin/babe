package babe

import (
	"bytes"
	"encoding/binary"
	"image"
	"testing"
)

// TestChatKeyframeNoColour refuses a chat keyframe whose colour part is
// missing (its luma alone).
func TestChatKeyframeNoColour(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	enc.Chat = true
	key, err := enc.Encode(sceneFrame(0, 64, 48, image.YCbCrSubsampleRatio420), 20)
	if err != nil {
		t.Fatal(err)
	}
	luma, _, err := chatParts(key[1:])
	if err != nil {
		t.Fatal(err)
	}
	cut := binary.AppendUvarint([]byte{key[0]}, uint64(len(luma)))
	cut = append(cut, luma...)
	if NewBlockVideoDecoder(NewDecoder()).Decode(cut) == nil {
		t.Fatal("a chat keyframe without colours decoded")
	}
}

// TestPredictShortSizes refuses predicted values whose size stream ends
// before the macroblocks do.
func TestPredictShortSizes(t *testing.T) {
	h := payloadHeader{w: 16, h: 16, w4: 16, h4: 16, fullW: 16, fullH: 16, macro: 8, small: 4, groups: 4}
	if _, _, err := predictChannel(&h, 1, nil, nil, nil, []byte{1}, nil, false); err == nil {
		t.Fatal("predicted without sizes")
	}
}

// TestCopyOKChroma: a copy needs every channel's reference.
func TestCopyOKChroma(t *testing.T) {
	c := &bspCoder{joint: []*bspJoint{{ch: &bspChannel{}}}}
	if c.copyOK() {
		t.Fatal("a copy without the chroma's reference")
	}
}

// TestSignedRangeEmpty codes a value whose range is only 0: nothing sent.
func TestSignedRangeEmpty(t *testing.T) {
	var z, s bitModel
	var m uintModel
	sc := symCoder{e: newCtxEncoder(nil)}
	if sc.signedRange(&z, &s, &m, 0, 0, 0, true) != 0 {
		t.Fatal("not 0")
	}
}

// TestCellDrawn: outside the tile rows nothing is drawn; the block's own
// cell is.
func TestCellDrawn(t *testing.T) {
	v := &glyphValCoder{y0: 64, cx: 3, cy: 9, tilesX: 1, masks: []uint64{0, 0}}
	if v.cellDrawn(-1, 9) || v.cellDrawn(3, 7) || !v.cellDrawn(3, 9) {
		t.Fatal("cells drawn wrong")
	}
}

// TestPlanArenaLarge does not keep a large picture's arena.
func TestPlanArenaLarge(t *testing.T) {
	a := &planArena{nodes: make(tilePlan, 0, planArenaKeepMax+1)}
	putPlanArenas([]*planArena{a})
	planArenaMu.Lock()
	defer planArenaMu.Unlock()
	for _, f := range planArenaFree {
		if f == a {
			t.Fatal("a large arena kept")
		}
	}
}

// TestQuadTooFew: a quad block past the block count.
func TestQuadTooFew(t *testing.T) {
	streams := [5][]byte{{0xff}, {0}, nil, nil, nil}
	if validateQuadChannel(streams, 4, 1, 0, false) == nil {
		t.Fatal("quads past the count accepted")
	}
}

// TestDamageBlockLayers changes every byte of split files' block layers a
// few ways and decodes the layer alone: a screen's cell colours (in RGB)
// and a photo's noisy cells.
func TestDamageBlockLayers(t *testing.T) {
	const w, h = 64, 48
	planes := func() [][]byte {
		return [][]byte{make([]byte, w*h), make([]byte, w*h), make([]byte, w*h)}
	}
	for _, c := range []struct {
		pic image.Image
		q   int
	}{{damageScreen(w, h), 40}, {damagePhoto(w, h, 13), 95}} {
		e := NewEncoder()
		e.Mode, e.Blend = ModeSplit, true
		if _, err := e.Encode(c.pic, c.q, false); err != nil {
			t.Fatal(err)
		}
		layer := append([]byte(nil), e.bspHyb...)
		if len(layer) == 0 {
			t.Fatalf("q%d: no block layer", c.q)
		}
		var rgb [3][]byte
		if _, err := decodeHybridLayerRGB(layer, planes(), w, h, false, &rgb); err != nil {
			t.Fatalf("q%d intact: %v", c.q, err)
		}
		decodeHybridLayerRGB(layer[:2], planes(), w, h, false, &rgb)
		decodeCellColours(layer[:3], planes(), w, h, false, &rgb)
		for i := range layer {
			o := layer[i]
			for _, v := range []byte{0, 1, 2, 0x7f, 0x80, 0xff, o ^ 1, o ^ 0x10} {
				bad := append([]byte(nil), layer...)
				bad[i] = v
				decodeHybridLayerRGB(bad, planes(), w, h, false, &rgb)
			}
		}
		for n := 0; n < len(layer); n++ {
			decodeHybridLayerRGB(layer[:n], planes(), w, h, false, &rgb)
		}
	}
}

// TestBlockLayersEmpty decodes block layers whose cell flags are a byte on
// a large picture (read far past their end) and a value stream that is
// empty.
func TestBlockLayersEmpty(t *testing.T) {
	const w, h = 1024, 1024
	planes := [][]byte{make([]byte, w*h), make([]byte, w*h), make([]byte, w*h)}
	var rgb [3][]byte
	if _, err := decodeHybridLayerRGB([]byte{8, 4, 2 | 8 | 16, 1, 0xff}, planes, w, h, false, &rgb); err == nil {
		t.Fatal("a block layer of no cell flags read")
	}
	cc := append([]byte{0, 3 | 16 | 32, 64, 0, 1, 0xff}, make([]byte, ccBands(w, h))...)
	if _, err := decodeCellColours(cc, planes, w, h, false, &rgb); err == nil {
		t.Fatal("cell colours of no cell flags read")
	}
	masks := []uint64{1}
	v := newGlyphValCoder([]byte{}, nil, 0, make([]byte, 64*64), 64, masks, 0, 1, 1)
	if !v.bad {
		t.Fatal("an empty value stream not flagged")
	}
	v.code(0, 0, 0, 8)
}

// TestBlockVideoResyncCopy refuses a resync frame that copies: the
// receiver has nothing to copy from then. Its map made by the map coder,
// one tile a copy.
func TestBlockVideoResyncCopy(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	dec := NewBlockVideoDecoder(NewDecoder())
	key, err := enc.Encode(panFrame(0, 96, 64), 30)
	if err != nil {
		t.Fatal(err)
	}
	if err := dec.Decode(bytes.Clone(key)); err != nil {
		t.Fatal(err)
	}
	tw := 6
	var m tileMap
	m.resize(tw * 4)
	m.restart()
	m.mode[5], m.shift[5] = tileCopy, [2]int8{-4, 0}
	mb := m.encode(tw)
	resync := binary.AppendUvarint([]byte{blockVideoResync}, 0)
	resync = binary.AppendUvarint(resync, uint64(len(mb)))
	resync = append(resync, mb...)
	if err := dec.Decode(resync); err == nil {
		t.Fatal("a resync frame copied")
	}
}

// panFrame is a texture shifted dx pixels left: whole tiles copy.
func panFrame(dx, w, h int) *image.YCbCr {
	f := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			sx := x + dx
			f.Y[y*w+x] = byte(60 + (sx/8+y/8)%2*80 + sx%8*2)
			f.Cb[y*w+x], f.Cr[y*w+x] = byte(100+sx%40), byte(140-y%30)
		}
	}
	return f
}

// TestDamageSubtileMaps sets every byte of the maps of subtile frames to
// every value (the atlas then missing or short for them).
func TestDamageSubtileMaps(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	var frames [][]byte
	for f := 0; f < 6; f++ {
		b, err := enc.EncodeLadder(sceneFrame(f*3, 64, 48, image.YCbCrSubsampleRatio420), 10)
		if err != nil {
			t.Fatal(err)
		}
		if len(b) > 0 {
			frames = append(frames, bytes.Clone(b))
		}
	}
	for fi, b := range frames {
		if b[0] != blockVideoSubtiles {
			continue
		}
		for i := 1; i < min(len(b), 48); i++ {
			for v := range 256 {
				dec := NewBlockVideoDecoder(NewDecoder())
				for _, p := range frames[:fi] {
					dec.Decode(p)
				}
				bad := bytes.Clone(b)
				bad[i] = byte(v)
				dec.Decode(bad)
			}
		}
	}
}

// TestDamageSplitChange changes the bytes of split video change frames'
// images (their copies, shifts and offsets) a few ways, the checksum made
// right, and decodes them against their reference.
func TestDamageSplitChange(t *testing.T) {
	enc, _ := splitSourceTestEncoder()
	dec := NewSplitVideoDecoder(NewDecoder())
	w, h := 96, 64
	for f := 0; f < 6; f++ {
		b, _, _, _, err := enc.Encode(panFrame(f*3, w, h), []int{30, 40, 60}[f%3])
		if err != nil {
			t.Fatal(err)
		}
		if len(b) == 0 {
			continue
		}
		b = bytes.Clone(b)
		if b[0] != videoKey {
			refID, img, err := unpackDelta(b, dec.ring.head)
			if err != nil {
				t.Fatal(err)
			}
			ref, _ := dec.ring.get(refID, w, h)
			for i := bspHeaderSize; i < min(len(img), bspHeaderSize+600); i++ {
				o := img[i]
				for _, v := range []byte{0, 1, 0x7f, 0x80, 0xff, o ^ 1, o ^ 0x20} {
					bad := bytes.Clone(img)
					bad[i] = v
					binary.BigEndian.PutUint32(bad[20:], bspChecksum(bad))
					d := NewDecoder()
					d.Ref, d.refHalf = ref, b[0]&videoHalf != 0
					func() {
						defer func() {
							if r := recover(); r != nil {
								t.Fatalf("frame %d byte %d = %d: panic %v", f, i, v, r)
							}
						}()
						d.Decode(bad, false)
					}()
				}
			}
		}
		if _, _, _, _, _, err := dec.Decode(b); err != nil {
			t.Fatalf("frame %d: %v", f, err)
		}
	}
}

// TestBTCEdges: a leaf with no error to remove tries no mask; a flat
// mask has no blur fit.
func TestBTCEdges(t *testing.T) {
	const w = 16
	c := newBSPCoder(&symCoder{}, newBSPChannel(w, w, 16, 16, nil), 0, w)
	c.src = make([]byte, w*w)
	for i := range c.src {
		c.src[i] = byte(40 + (i%w+i/w)%2*150)
	}
	c.btcFine = true
	if _, _, ok := c.btcBest(0, 0, 8, 8, 100, 0, 1, false); ok {
		t.Fatal("a texture for no error")
	}
	if a, _ := c.btcBlurFit(0, 0, 8, 8, 100, 1, texMask{}, 1); a != 0 {
		t.Fatal("a blur fit of a flat mask")
	}
}

// TestBlockVideoExposureEdge brightens a still picture whose sides are not
// whole tiles: the edge tiles copy themselves with a luma offset.
func TestBlockVideoExposureEdge(t *testing.T) {
	for _, chat := range []bool{false, true} {
		enc := NewBlockVideoEncoder(NewEncoder())
		enc.noSubtiles, enc.Chat = true, chat
		dec := NewBlockVideoDecoder(NewDecoder())
		for f := 0; f < 6; f++ {
			fr := panFrame(0, 70, 45)
			for i := range fr.Y {
				fr.Y[i] = byte(min(255, int(fr.Y[i])+8*f))
			}
			b, err := enc.Encode(fr, 30)
			if err != nil {
				t.Fatal(err)
			}
			if len(b) > 0 {
				if err := dec.Decode(bytes.Clone(b)); err != nil {
					t.Fatalf("frame %d: %v", f, err)
				}
			}
		}
	}
}

// TestPatternShort reads an 8x8 pattern of four 4x4 quarters cut after a
// byte.
func TestPatternShort(t *testing.T) {
	s, m := smallBlock, macroBlock
	defer func() { smallBlock, macroBlock = s, m }()
	smallBlock, macroBlock = 4, 8
	br := newBitReader([]byte{0xa5})
	if _, err := readPatternComposite(&br, 8, 8); err == nil {
		t.Fatal("a cut pattern read")
	}
}

// TestBlockBits2x2: two tones of one level are one (2x2 and larger); two
// levels a pattern (written).
func TestBlockBits2x2(t *testing.T) {
	for _, side := range []int{2, 4} {
		plane := make([]byte, side*side)
		for i := range plane {
			plane[i] = byte(100 + (i+i/side)%2*10)
		}
		if _, _, pat, _ := encodeBlockBits(plane, side, side, 0, 0, side, side, 32); pat {
			t.Fatalf("%d: one level a pattern", side)
		}
	}
	var out bytes.Buffer
	pw := newBitWriter(&out)
	s := &encoderChannelScratch{quantStep: 1}
	if _, _, pat := s.block([]byte{20, 230, 230, 20}, 2, 2, 0, 0, 2, 2, &pw); !pat {
		t.Fatal("two levels not a pattern")
	}
}

// TestRectStatsJoint: a chroma plane's statistics without the tile's
// tables.
func TestRectStatsJoint(t *testing.T) {
	const w = 16
	c := newBSPCoder(&symCoder{}, newBSPChannel(w, w, 16, 16, nil), 0, w)
	c.src, c.smooth = make([]byte, w*w), make([]byte, w*w)
	j := &bspJoint{src: make([]byte, w*w), smooth: make([]byte, w*w)}
	for i := range j.src {
		j.src[i] = byte(i)
	}
	c.joint = []*bspJoint{j}
	if st := c.rectStats(1, 0, 0, 0, 8, 8, 8, 8); st.s1 == 0 {
		t.Fatal("no chroma statistics")
	}
}

// TestScreenWithPhoto codes a screen with a photo in it: its tiles' cells
// counted as photo-like.
func TestScreenWithPhoto(t *testing.T) {
	pic := damageScreen(128, 96)
	ph := damagePhoto(40, 40, 15)
	for y := 0; y < 40; y++ {
		for x := 0; x < 40; x++ {
			pic.Set(70+x, 40+y, ph.At(x, y))
		}
	}
	for _, q := range []int{20, 40, 70} {
		e := NewEncoder()
		e.Mode, e.Blend = ModeSplit, true
		data, err := e.Encode(pic, q, false)
		if err != nil {
			t.Fatal(err)
		}
		if _, err := NewDecoder().Decode(data, true); err != nil {
			t.Fatal(err)
		}
	}
}

// TestGlyphValuesShort decodes small blocks' values past the stream's end.
func TestGlyphValuesShort(t *testing.T) {
	v := newGlyphValCoder([]byte{8}, []byte{}, 0, make([]byte, 64*64), 64, []uint64{1}, 0, 1, 1)
	v.code(0, 0, 0, 2)
	if !v.bad {
		t.Fatal("values past the end read")
	}
}

// TestSplitLosslessGradients codes flat gradients losslessly in split's cell
// colours: colours the cache holds that the prediction gives cheaper.
func TestSplitLosslessGradients(t *testing.T) {
	for _, per := range []int{12, 20, 40} {
		im := image.NewRGBA(image.Rect(0, 0, 128, 128))
		for y := 0; y < 128; y++ {
			for x := 0; x < 128; x++ {
				v := uint8(40 + (x/4+y)%per*5)
				o := 4 * (y*128 + x)
				im.Pix[o], im.Pix[o+1], im.Pix[o+2], im.Pix[o+3] = v, v/2+30, 200-v/2, 255
			}
		}
		e := NewEncoder()
		e.Mode, e.Blend = ModeSplit, true
		data, err := e.Encode(im, 100, false)
		if err != nil {
			t.Fatal(err)
		}
		got, err := NewDecoder().Decode(data, true)
		if err != nil || !bytes.Equal(got.Pix, im.Pix) {
			t.Fatalf("period %d: not lossless: %v", per, err)
		}
	}
}
