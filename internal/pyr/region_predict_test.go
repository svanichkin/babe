package pyr

import (
	"image"
	"testing"
)

func TestRegionPredictsFromCacheWithLocalCorrection(t *testing.T) {
	frame := image.NewYCbCr(image.Rect(0, 0, 48, 24), image.YCbCrSubsampleRatio444)
	sample := image.Rect(1, 1, 17, 17)
	target := sample.Add(image.Pt(24, 0))
	texture := view(planes(frame), sample)
	for k, plane := range texture.p {
		for y := 0; y < texture.h; y++ {
			for x := 0; x < texture.w; x++ {
				plane[y*texture.stride+x] = byte(4 * (18 + (x*17+y*29+x*y*11+k*9)%30))
			}
		}
	}

	var enc RegionEncoder
	var dec RegionDecoder
	packet, err := enc.Encode(frame, 100)
	if err != nil {
		t.Fatal(err)
	}
	if _, err := dec.Decode(packet); err != nil {
		t.Fatal(err)
	}
	header := append([]byte(nil), packet[:regionHeader]...)
	header[12] = 0
	le.PutUint64(header[4:], 2)
	packet = enc.saveVariant(append([]byte(nil), header...), sample, view(enc.work, sample))
	ack, err := dec.Decode(packet)
	if err != nil {
		t.Fatal(err)
	}
	enc.seq = 2
	enc.Acknowledge(ack)

	enc.prev = planes(enc.Picture())
	enc.work = planes(copyFrame(nil, enc.Picture()))
	enc.source = planes(copyFrame(nil, enc.Picture()))
	src := view(enc.source, target)
	src.put(view(enc.prev, sample))
	src.p[0][0] += 32
	whole := enc.paintEdit(target, src, 4, false)
	edits := enc.predictPaint(whole, 4, 4, image.Point{})
	if len(edits) != 2 || edits[0].data[0] != useVariant || edits[1].r != image.Rect(25, 1, 29, 5) {
		t.Fatalf("wanted a cache reference and one local correction, got %d edits", len(edits))
	}
	le.PutUint64(header[4:], 3)
	packet = header
	for _, edit := range edits {
		packet = enc.apply(packet, edit)
	}
	if len(packet)-regionHeader >= len(whole.data) {
		t.Fatal("predicted region cost more than paint")
	}
	if _, err := dec.Decode(packet); err != nil {
		t.Fatal(err)
	}
	if !matches(planes(dec.Picture()), enc.work, 0) || !matches(view(enc.work, target), src, 0) {
		t.Fatal("prediction and local correction reconstructed the wrong pixels")
	}
}
