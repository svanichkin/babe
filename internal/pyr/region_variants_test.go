package pyr

import (
	"image"
	"testing"
)

func TestVariantDictionaryKeepsCollisionsAndOldIDs(t *testing.T) {
	const side = 16
	r := image.Rect(0, 0, side, side)
	base := image.NewYCbCr(image.Rect(0, 0, 2*side, side), image.YCbCrSubsampleRatio444)
	var e RegionEncoder
	var d RegionDecoder
	packet, err := e.Encode(base, 100)
	if err != nil {
		t.Fatal(err)
	}
	ack, err := d.Decode(packet)
	if err != nil {
		t.Fatal(err)
	}
	e.Acknowledge(ack)
	send := func(commands []byte) []byte {
		t.Helper()
		b := make([]byte, regionHeader)
		copy(b, "PYRC")
		e.seq++
		le.PutUint64(b[4:], e.seq)
		le.PutUint16(b[13:], 2*side)
		le.PutUint16(b[15:], side)
		a, err := d.Decode(append(b, commands...))
		if err != nil {
			t.Fatal(err)
		}
		return a
	}
	// The first row is outside the averaged descriptor's sample points.
	// Every patch has the same hash, but a different nine-bit pattern.
	patch := func(n int) pixels {
		p := compact(make([]byte, 3*side*side), side, side)
		for i := range p.p[0] {
			p.p[0][i] = 95
		}
		for bit := range 9 {
			if n&(1<<bit) != 0 {
				p.p[0][bit] = 180
			}
		}
		return p
	}
	for i := range 300 {
		p := patch(i)
		b := e.saveVariant(paint(r, 2*side, p, 0), r, p)
		e.Acknowledge(send(b))
	}
	groups, states := e.VariantState()
	if groups != 1 || states != 300 || len(d.variants) != states {
		t.Fatalf("groups=%d states=%d decoder=%d", groups, states, len(d.variants))
	}
	p := patch(3)
	for i := range p.p[0] {
		p.p[0][i] += 2
	} // preserve the learned hash under a change in brightness
	v := e.variants.find(p, 4, noiseRange{})
	if v == nil || v.id != 4 || !v.confirmed {
		t.Fatal("old pose not found after a shift in brightness")
	}
	other := r.Add(image.Pt(side, 0))
	if len(e.saveVariant(nil, other, p)) != 0 {
		t.Fatal("recreated old pose at a new location")
	}
	edit := e.variantEdit(other, v)
	if edit.data[0] != useVariant {
		t.Fatal("not an ID reference")
	}
	send(edit.data)
	if !matches(view(planes(d.Picture()), other), patch(3), 0) {
		t.Fatal("decoder restored a different pose from the same hash")
	}
}

func TestVariantPendingAndAtomicEviction(t *testing.T) {
	r := image.Rect(0, 0, 8, 8)
	im := image.NewYCbCr(r, image.YCbCrSubsampleRatio444)
	var e RegionEncoder
	var d RegionDecoder
	key, err := e.Encode(im, 100)
	if err != nil {
		t.Fatal(err)
	}
	if _, err = d.Decode(key); err != nil {
		t.Fatal(err)
	}
	// Exercise the budget boundary with room for a single new variant.
	e.variants.bytes = variantBudget - variantCost(8, 8)
	d.variantBytes = e.variants.bytes
	packet := func(seq uint64, b []byte) []byte {
		h := append([]byte(nil), key[:regionHeader]...)
		le.PutUint64(h[4:], seq)
		h[12] = 0
		return append(h, b...)
	}
	p := planes(im)
	ack, err := d.Decode(packet(2, e.saveVariant(nil, r, p)))
	if err != nil {
		t.Fatal(err)
	}
	e.seq = 2
	v := e.variants.find(p, 4, noiseRange{})
	if v == nil || v.confirmed {
		t.Fatal("unexpected ACK")
	}
	edit := e.variantEdit(r, v)
	if edit.data[0] != defineVariant {
		t.Fatal("missing inline definition after lost ACK")
	}
	if _, err = d.Decode(packet(3, edit.data)); err != nil {
		t.Fatal(err)
	}
	e.seq = 3
	for i := range im.Y {
		im.Y[i] = 192
	}
	b := e.saveVariant(paint(r, 8, p, 0), r, p)
	e.Acknowledge(ack)
	if e.variants.byID[v.id] != nil {
		t.Fatal("late ACK revived evicted ID")
	}
	valid := packet(4, b)
	if _, err = d.Decode(append(append([]byte(nil), valid...), 255)); err == nil {
		t.Fatal("invalid packet accepted")
	}
	if d.Sequence() != 3 || d.variants[v.id].id != v.id || len(d.variants) != 1 {
		t.Fatal("failed packet mutated dictionary")
	}
	if _, err = d.Decode(valid); err != nil {
		t.Fatal(err)
	}
	if len(d.variants) != 1 || d.variants[v.id].id != 0 || d.variantBytes != e.variants.bytes {
		t.Fatal("dictionary eviction diverged")
	}
}

func TestRegionTintedPrototypeAtNewPosition(t *testing.T) {
	base := cacheFrame(48, 32, -20, -20)
	r := image.Rect(4, 5, 16, 17)
	dst := r.Add(image.Pt(20, 0))
	for y := r.Min.Y; y < r.Max.Y; y++ {
		for x := r.Min.X; x < r.Max.X; x++ {
			base.Y[y*base.YStride+x] = byte(80 + (x*13+y*19)%130)
		}
	}
	var e RegionEncoder
	var d RegionDecoder
	b, err := e.Encode(base, 100)
	if err != nil {
		t.Fatal(err)
	}
	if _, err := d.Decode(b); err != nil {
		t.Fatal(err)
	}
	// Install a reconstructed texture once, exactly as storeVariant does in a frame.
	b = append([]byte(nil), b[:regionHeader]...)
	b[12] = 0
	le.PutUint64(b[4:], 2)
	b = e.saveVariant(b, r, view(e.work, r))
	ack, err := d.Decode(b)
	if err != nil {
		t.Fatal(err)
	}
	e.seq = 2
	e.Acknowledge(ack)
	frame := copyFrame(nil, e.Picture())
	putTint(view(planes(frame), dst), view(e.work, r), [3]int{16, -8, 12})
	e.source = planes(frame)
	e.prev = planes(e.Picture())
	edit := e.tinted(dst, 4)
	if len(edit.data) == 0 || edit.data[0] != tintVariant || edit.id == 0 || e.Stats.HashHits != 1 {
		t.Fatal("learned hash did not select the moved, recoloured prototype")
	}
	packet := append([]byte(nil), b[:regionHeader]...)
	le.PutUint64(packet[4:], 3)
	packet = append(packet, edit.data...)
	if _, err := d.Decode(packet[:len(packet)-1]); err == nil || d.Sequence() != 2 {
		t.Fatal("accepted incomplete colour parameters")
	}
	if _, err := d.Decode(packet); err != nil {
		t.Fatal(err)
	}
	if !matches(view(planes(d.Picture()), dst), view(planes(frame), dst), 0) {
		t.Fatal("recoloured prototype differs across peers")
	}
}

func TestRegionPackedCommandsCommitAtomically(t *testing.T) {
	const w, h = 32, 24
	var e RegionEncoder
	var d RegionDecoder
	frame := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
	key, err := e.Encode(frame, 100)
	if err != nil {
		t.Fatal(err)
	}
	if _, err = d.Decode(key); err != nil {
		t.Fatal(err)
	}
	raw := append([]byte(nil), key[:regionHeader]...)
	le.PutUint64(raw[4:], 2)
	raw[12] = 0
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			raw = append(raw, command(solidRegion, image.Rect(x, y, x+1, y+1), w)...)
			raw = append(raw, 100, 110, 120)
		}
	}
	packet := e.packCommands(raw)
	if packet[regionHeader] != packedCommands || len(packet) >= len(raw) {
		t.Fatal("repeated command stream was not packed")
	}
	if _, err = d.Decode(packet[:len(packet)-1]); err == nil || d.Sequence() != 1 || d.Picture().Y[0] != 0 {
		t.Fatal("partial packed frame was committed")
	}
	if _, err = d.Decode(packet); err != nil {
		t.Fatal(err)
	}
	for i, y := range d.Picture().Y {
		if y != 100 || d.Picture().Cb[i] != 110 || d.Picture().Cr[i] != 120 {
			t.Fatal("packed frame lost commands")
		}
	}
}

func TestRegionQuantizerLevels(t *testing.T) {
	for step := 4; step <= 24; step++ {
		src := image.NewYCbCr(image.Rect(0, 0, 39, 14), image.YCbCrSubsampleRatio444)
		for i := range src.Y {
			src.Y[i] = byte(i)
			src.Cb[i] = byte(174 + i%11)
			src.Cr[i] = 255
		}
		p := quantized(planes(src), step)
		b := levelPaint(make([]byte, 3*p.w*p.h), p, nil, step)
		dst := planes(image.NewYCbCr(src.Rect, image.YCbCrSubsampleRatio444))
		if _, err := readLevels(b[:len(b)-1], dst); err == nil {
			t.Fatal("accepted truncated quantizer levels")
		}
		rest, err := readLevels(b, dst)
		if err != nil || len(rest) != 0 || !matches(p, dst, 0) {
			t.Fatalf("quantizer step %d failed round trip", step)
		}
	}
}

func TestRegionReusesTileInsidePaint(t *testing.T) {
	const width, height = 48, 24
	r := image.Rect(10, 6, 34, 22)
	tile := image.Rect(19, 9, 27, 17)
	sample := image.Rect(1, 1, 9, 9)
	frame := image.NewYCbCr(image.Rect(0, 0, width, height), image.YCbCrSubsampleRatio444)
	texture := view(planes(frame), sample)
	for k := range texture.p {
		for y := 0; y < texture.h; y++ {
			for x := 0; x < texture.w; x++ {
				texture.p[k][y*texture.stride+x] = byte(4 * (14 + (x*17+y*29+x*y*11+k*9)%40))
			}
		}
	}

	var enc RegionEncoder
	var dec RegionDecoder
	b, err := enc.Encode(frame, 100)
	if err != nil {
		t.Fatal(err)
	}
	if _, err := dec.Decode(b); err != nil {
		t.Fatal(err)
	}
	header := append([]byte(nil), b[:regionHeader]...)
	header[12] = 0
	le.PutUint64(header[4:], 2)
	definition := enc.saveVariant(append([]byte(nil), header...), sample, view(enc.work, sample))
	ack, err := dec.Decode(definition)
	if err != nil {
		t.Fatal(err)
	}
	enc.seq = 2
	enc.Acknowledge(ack)

	enc.prev = planes(enc.Picture())
	enc.work = planes(copyFrame(nil, enc.Picture()))
	enc.source = planes(copyFrame(nil, enc.Picture()))
	dst := view(enc.source, r)
	for k, plane := range dst.p {
		for y := 0; y < dst.h; y++ {
			for x := 0; x < dst.w; x++ {
				plane[y*dst.stride+x] = byte(4 * (10 + (x*17+y*19+x*y*3+k*5)%50))
			}
		}
	}
	view(enc.source, tile).put(view(enc.prev, sample))
	enc.tilePhase = image.Pt(3, 1)
	le.PutUint64(header[4:], 3)
	whole := enc.paintEdit(r, quantized(dst, 4), 4, false)
	if skipped := enc.reuseTiles(header, whole, []regionEdit{}, 4, 4); len(skipped) != regionHeader || enc.Stats.TileHits != 0 {
		t.Fatal("tile references replaced a zero-byte prediction")
	}
	packet := enc.reuseTiles(header, whole, nil, 4, 4)
	if enc.Stats.TileHits != 1 || len(packet)-regionHeader >= len(whole.data) {
		t.Fatalf("expected a cheaper tile reference, got %d hits, %d vs %d bytes", enc.Stats.TileHits, len(packet)-regionHeader, len(whole.data))
	}
	if _, err := dec.Decode(packet); err != nil {
		t.Fatal(err)
	}
	if !matches(planes(dec.Picture()), enc.work, 0) || !matches(view(enc.work, r), dst, 0) {
		t.Fatal("patch borders or referenced texture reconstructed incorrectly")
	}
}
