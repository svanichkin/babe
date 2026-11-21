package babe

import (
	"bytes"
	"testing"
)

func TestAcknowledgedPaletteOnlyAnnouncesWhenUsed(t *testing.T) {
	sender := newAcknowledgedPalette(true)
	receiver := newAcknowledgedPalette(false)
	if err := sender.seed(0); err != nil {
		t.Fatal(err)
	}
	if err := receiver.seed(0); err != nil {
		t.Fatal(err)
	}
	tab := &sender.tab[0][pkCell4]
	a, b := pkey{0x1234}, pkey{0x5678}
	sender.beginFrame()
	for range 16 {
		tab.find(a)
	}
	first := sender.wrapAcknowledgedPalette([]byte{blockVideoKey, 1})
	defs, _, err := parseAcknowledgedPalette(first)
	if err != nil || len(defs) != 1 {
		t.Fatalf("first definitions %d %v", len(defs), err)
	}
	if err = receiver.installDefinitions(defs, false); err != nil {
		t.Fatal(err)
	}
	sender.beginFrame()
	for range 16 {
		tab.find(b)
	}
	other := sender.wrapAcknowledgedPalette([]byte{blockVideoChange, 1})
	d2, _, err := parseAcknowledgedPalette(other)
	if err != nil || len(d2) != 1 || d2[0].id == defs[0].id {
		t.Fatalf("other definitions %v %v", d2, err)
	}
	// The earlier mask does not get its own retransmission when absent.
	if err = receiver.installDefinitions(d2, false); err != nil {
		t.Fatal(err)
	}
	sender.beginFrame()
	if _, ok := tab.find(a); !ok {
		t.Fatal("unacknowledged mask not announced with its index")
	}
	retry := sender.wrapAcknowledgedPalette([]byte{blockVideoChange, 1})
	again, _, err := parseAcknowledgedPalette(retry)
	if err != nil || len(again) != 1 || again[0] != defs[0] {
		t.Fatalf("repeated mask: %v %v", again, err)
	}
	if err = receiver.installDefinitions(again, false); err != nil {
		t.Fatal(err)
	}
	if err = sender.installDefinitions(again, true); err != nil {
		t.Fatal(err)
	}
	sender.beginFrame()
	idx, ok := tab.find(a)
	if !ok || idx != defs[0].id.index {
		t.Fatal("confirmed index not used")
	}
	end := sender.wrapAcknowledgedPalette([]byte{blockVideoChange, 1})
	remaining, _, err := parseAcknowledgedPalette(end)
	if err != nil || len(remaining) != 0 {
		t.Fatalf("confirmed mask re-announced: %v %v", remaining, err)
	}
}

func TestAcknowledgedPaletteSurvivesKeyAndFrameLoss(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	dec := NewBlockVideoDecoder(NewDecoder())
	enc.UseAcknowledgedPalette()
	dec.UseAcknowledgedPalette()
	any := false
	for i := 0; i < 20; i++ {
		if i == 14 {
			enc.ForceKeyframe()
		}
		b, err := enc.Encode(paletteFrame(i, 64, 48), 50)
		if err != nil {
			t.Fatalf("encode %d: %v", i, err)
		}
		if len(b) == 0 {
			continue
		}
		defs, _, err := parseAcknowledgedPalette(b)
		if err != nil {
			t.Fatal(err)
		}
		any = any || len(defs) > 0
		if i == 13 {
			continue
		} // Lost frame: no definitions or acknowledgement arrive.
		if err = dec.Decode(b); err != nil {
			t.Fatalf("decode %d: %v", i, err)
		}
		if !bytes.Equal(enc.Shown().Pix, dec.Picture().Pix) {
			t.Fatalf("different frame %d", i)
		}
		if i != 10 && i != 11 {
			if err = enc.AcknowledgePaletteFrame(b); err != nil {
				t.Fatal(err)
			}
		} // Lost ACKs.
	}
	if !any {
		t.Fatal("no palette definitions produced")
	}
}

func TestAcknowledgedPaletteCopiesPretrained(t *testing.T) {
	p := newAcknowledgedPalette(true)
	if err := p.seed(15); err != nil {
		t.Fatal(err)
	}
	original := &staticTabs[15][0][0]
	if len(original.keys) == 0 || len(p.tab[0][pkCell4].keys) != len(original.keys) {
		t.Fatal("pretrained palette not copied")
	}
	before := original.keys[0]
	if i, ok := p.tab[0][pkCell4].find(before); !ok || i != 0 {
		t.Fatal("pretrained index unavailable")
	}
	p.beginFrame()
	var fresh pkey
	for x := uint64(1); x < 65536; x++ {
		k := pkey{x}
		if _, ok := original.idx[k]; !ok {
			fresh = k
			break
		}
	}
	for range 16 {
		p.tab[0][pkCell4].find(fresh)
	}
	if original.keys[0] != before || len(original.keys) != 256 {
		t.Fatal("pretrained palette modified")
	}
	if len(p.tab[0][pkCell4].keys) != len(original.keys)+1 {
		t.Fatal("adaptive entry not added to copied palette")
	}
	if err := p.seed(15); err != nil || len(p.tab[0][pkCell4].keys) != 257 {
		t.Fatal("reseed reset adaptive entries")
	}
}

func TestAcknowledgedPaletteQualityChanges(t *testing.T) {
	enc := NewBlockVideoEncoder(NewEncoder())
	dec := NewBlockVideoDecoder(NewDecoder())
	enc.UseAcknowledgedPalette()
	dec.UseAcknowledgedPalette()
	for i, q := range []int{0, 15, 35, 50, 20, 0, 40, 5, 70, 15, 0, 35} {
		f := paletteFrame(i, 64, 48)
		b, err := enc.Encode(f, q)
		if err != nil {
			t.Fatalf("q%d encode: %v", q, err)
		}
		if len(b) == 0 {
			continue
		}
		if err = dec.Decode(b); err != nil {
			t.Fatalf("q%d decode: %v", q, err)
		}
		if !bytes.Equal(enc.Shown().Pix, dec.Picture().Pix) {
			t.Fatalf("q%d differs", q)
		}
		if err = enc.AcknowledgePaletteFrame(b); err != nil {
			t.Fatal(err)
		}
	}
}
