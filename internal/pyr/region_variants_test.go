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
	} // cross the 95/96 luminance bucket boundary
	v := e.variants.find(p, 4, noiseRange{})
	if v == nil || v.id != 4 || !v.confirmed {
		t.Fatal("old pose not found across the hash boundary")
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
