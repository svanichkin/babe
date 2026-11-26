package pyr

import (
	"encoding/binary"
	"image"
	"testing"
)

func TestRegionAtlasCropsInteriorOfConfirmedVariant(t *testing.T) {
	f := image.NewYCbCr(image.Rect(0, 0, 48, 24), image.YCbCrSubsampleRatio444)
	for i := range f.Y {
		f.Y[i] = byte(4 * ((i*17 + i/48*11 + i*i/3) % 63))
		f.Cb[i], f.Cr[i] = 104, 152
	}
	var e RegionEncoder
	var d RegionDecoder
	key, err := e.Encode(f, 100)
	if err != nil {
		t.Fatal(err)
	}
	if _, err = d.Decode(key); err != nil {
		t.Fatal(err)
	}
	e.selectAtlas()
	if e.atlasIndex >= 0 {
		t.Fatal("unacknowledged key admitted as a source")
	}
	head := append([]byte(nil), key[:regionHeader]...)
	head[12] = 0
	le.PutUint64(head[4:], 2)
	sample := image.Rect(0, 0, 16, 16)
	def := e.saveVariant(append([]byte(nil), head...), sample, view(e.work, sample))
	ack, err := d.Decode(def)
	if err != nil {
		t.Fatal(err)
	}
	dest := image.Rect(30, 6, 37, 12)
	slice := image.Rect(4, 6, 11, 12)
	e.source = planes(copyFrame(nil, f))
	view(e.source, dest).put(view(e.work, slice))
	if ed := e.fragment(dest, 0); len(ed.data) != 0 {
		t.Fatal("used pending variant")
	}
	e.Acknowledge(ack)
	ed := e.fragment(dest, 0)
	if len(ed.data) == 0 || ed.data[0] != cropVariant {
		t.Fatal("missed interior at new position and size")
	}
	le.PutUint64(head[4:], 3)
	b := append(head, ed.data...)
	if _, err = d.Decode(b[:len(b)-1]); err == nil || d.Sequence() != 2 {
		t.Fatal("committed truncated crop")
	}
	if _, err = d.Decode(b); err != nil {
		t.Fatal(err)
	}
	if !matches(view(planes(d.Picture()), dest), view(e.work, slice), 0) {
		t.Fatal("wrong crop")
	}
}

func TestRegionAtlasChannelIDsAndLiterals(t *testing.T) {
	f := image.NewYCbCr(image.Rect(0, 0, 4, 4), image.YCbCrSubsampleRatio444)
	for i := range f.Y {
		c := byte(24)
		if i%2 == 0 {
			c = 160
		}
		f.Y[i], f.Cb[i], f.Cr[i] = c, c, c
	}
	e := RegionEncoder{}
	d := RegionDecoder{}
	key, err := e.Encode(f, 100)
	if err != nil {
		t.Fatal(err)
	}
	ack, err := d.Decode(key)
	if err != nil {
		t.Fatal(err)
	}
	e.Acknowledge(ack)
	e.selectAtlas()
	e.source = planes(copyFrame(nil, f))
	e.work = planes(copyFrame(nil, e.Picture()))
	r := image.Rect(0, 0, 1, 1)
	p := view(e.source, r)
	p.p[0][0], p.p[1][0], p.p[2][0] = 24, 160, 24
	head := append([]byte(nil), key[:regionHeader]...)
	head[12] = 0
	le.PutUint64(head[4:], 2)
	edit := e.paintEdit(r, p, 4, false)
	b, ok := e.applyAtlas(head, edit, p, 4, -1)
	if !ok || e.usedCache[0] != channelSource {
		t.Fatal("did not reference observed channel values")
	}
	if _, err = d.Decode(b[:len(b)-1]); err == nil || d.Sequence() != 1 {
		t.Fatal("accepted truncated colour")
	}
	if _, err = d.Decode(b); err != nil || !matches(view(planes(d.Picture()), r), p, 0) {
		t.Fatal(err)
	}
	// A channel outside every cached level must be introduced explicitly.
	p.p[0][0] = 96
	edit = e.paintEdit(r, p, 4, false)
	b, ok = e.applyAtlas(head, edit, p, 4, -1)
	if ok && e.usedCache[0] != rawSource {
		t.Fatal("novel colour counted as a hit")
	}
	if !ok {
		b = append(head, edit.data...)
	}
	binary.LittleEndian.PutUint64(b[4:], 3)
	if _, err = d.Decode(b); err != nil || d.Picture().Y[0] != 96 {
		t.Fatal("wrong literal", err)
	}
}

func TestRegionAtlasRefreshWaitsForMatchingACK(t *testing.T) {
	var e RegionEncoder
	var d RegionDecoder
	f := image.NewYCbCr(image.Rect(0, 0, 16, 16), image.YCbCrSubsampleRatio444)
	key, err := e.Encode(f, 100)
	if err != nil {
		t.Fatal(err)
	}
	first, err := d.Decode(key)
	if err != nil {
		t.Fatal(err)
	}
	e.Acknowledge(first)
	for i := range f.Y {
		f.Y[i] = byte(80 + 4*(i%27))
		f.Cb[i] = 124
		f.Cr[i] = 160
	}
	update, err := e.Encode(f, 100)
	if err != nil {
		t.Fatal(err)
	}
	ack, err := d.Decode(update)
	if err != nil {
		t.Fatal(err)
	}
	refresh := -1
	for i, slot := range e.atlas {
		if slot.seq == e.seq {
			refresh = i
		}
	}
	if refresh < 0 || d.atlas[refresh] != d.Picture() {
		t.Fatal("novel scene did not install the decoded snapshot at both peers")
	}
	e.Acknowledge(first)
	e.selectAtlas()
	if e.atlasIndex == refresh {
		t.Fatal("stale ACK promoted an unconfirmed snapshot")
	}
	e.Acknowledge(ack)
	e.selectAtlas()
	if e.atlasIndex != refresh {
		t.Fatal("newly confirmed snapshot unavailable")
	}
	e.ForceKeyframe()
	key, err = e.Encode(f, 100)
	if err != nil {
		t.Fatal(err)
	}
	if _, err = d.Decode(key); err != nil {
		t.Fatal(err)
	}
	e.Acknowledge(ack)
	e.selectAtlas()
	if e.atlasIndex >= 0 {
		t.Fatal("old ACK survived a keyframe restart")
	}
}

func TestRegionMapConfirmedCoverage(t *testing.T) {
	var e RegionEncoder
	var d RegionDecoder
	f := image.NewYCbCr(image.Rect(0, 0, 8, 8), image.YCbCrSubsampleRatio444)
	key, err := e.Encode(f, 100)
	if err != nil {
		t.Fatal(err)
	}
	ack, err := d.Decode(key)
	if err != nil {
		t.Fatal(err)
	}
	e.TemperatureMap()
	if e.Stats.MapCoveredPixels != 0 {
		t.Fatal("covered an unconfirmed picture")
	}
	e.Acknowledge(ack)
	m := e.TemperatureMap()
	if e.Stats.MapCoveredPixels != 64 || m.RGBAAt(0, 0).G != 112 {
		t.Fatal("missing stationary cached background")
	}
	e.shown = copyFrame(nil, e.shown)
	e.shown.Cr[1] ^= 128
	e.usedCache = make([]byte, 64)
	e.usedCache[0] = textureSource
	m = e.TemperatureMap()
	if e.Stats.MapCoveredPixels != 63 || e.Stats.MapPixels != 64 || m.RGBAAt(0, 0).G != 220 || m.RGBAAt(1, 0).B == 0 {
		t.Fatal("active reference, changed chroma or coverage counted incorrectly")
	}
}

func TestRegionBatchedLocalPalette(t *testing.T) {
	var e RegionEncoder
	var d RegionDecoder
	f := image.NewYCbCr(image.Rect(0, 0, 19, 8), image.YCbCrSubsampleRatio444)
	for i := range f.Y {
		f.Y[i] = 32
		if i%19 >= 16 {
			f.Y[i] = 160
		}
	}
	key, err := e.Encode(f, 100)
	if err != nil {
		t.Fatal(err)
	}
	ack, err := d.Decode(key)
	if err != nil {
		t.Fatal(err)
	}
	e.Acknowledge(ack)
	src := planes(d.Picture())
	var pal atlasPalette
	pal.build(src)
	if pal.page(image.Pt(16, 0))[0] == pal.page(image.Pt(0, 0))[0] {
		t.Fatal("edge page uses wrong colours")
	}
	head := append([]byte(nil), key[:regionHeader]...)
	head[12] = 0
	le.PutUint64(head[4:], 2)
	packet := append([]byte(nil), head...)
	var run []atlasSpan
	for _, r := range []image.Rectangle{image.Rect(17, 2, 18, 3), image.Rect(14, 0, 19, 4), image.Rect(16, 1, 18, 3)} {
		start := len(packet)
		packet = append(packet, command(localRegion0, r, 19)...)
		body := len(packet)
		packet = append(packet, localFill)
		run = append(run, atlasSpan{start, body, len(packet), r})
	}
	packet = appendAtlasBatch(head, packet, run, 19)
	if _, err := d.Decode(packet[:len(packet)-1]); err == nil || d.Sequence() != 1 || d.Picture().Y[18] != 160 {
		t.Fatal("partial packet changed the decoder")
	}
	if _, err := d.Decode(packet); err != nil {
		t.Fatal(err)
	}
	if d.Picture().Y[18] != 32 || d.Picture().Y[1*19+16] != 160 {
		t.Fatal("wrong colours across page boundary or overlapping edits replayed out of order")
	}
	invalid := append([]byte(nil), packet...)
	le.PutUint64(invalid[4:], 3)
	invalid[len(invalid)-1] = localFill + 15
	if _, err := d.Decode(invalid); err == nil || d.Sequence() != 2 {
		t.Fatal("accepted undefined local colour")
	}
}
