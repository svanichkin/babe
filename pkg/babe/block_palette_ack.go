package babe

import (
	"encoding/binary"
	"fmt"
)

// paletteID identifies an immutable entry in one channel and palette kind.
type paletteID struct {
	c, k  byte
	index uint16
}
type paletteDefinition struct {
	id  paletteID
	key pkey
}

const maxPaletteDefinitions = 3 * pkKinds * 4096

func newAcknowledgedPalette(sender bool) *AdaptivePalette {
	p := NewAdaptivePalette()
	p.ackMode = true
	p.sender = sender
	for c := range p.tab {
		for k := range p.tab[c] {
			p.tab[c][k].owner = p
			p.tab[c][k].channel = c
			p.tab[c][k].kind = k
			p.entries[c][k] = make(map[pkey]uint16)
			p.seen[c][k] = make(map[pkey]uint32)
		}
	}
	return p
}

// seed copies the pre-trained entries into this stream's own mutable table.
func (p *AdaptivePalette) seed(q byte) error {
	p.mu.Lock()
	defer p.mu.Unlock()
	if q > 99 {
		return fmt.Errorf("block video: invalid initial palette quality")
	}
	if p.seeded {
		if p.seedQ != q {
			return fmt.Errorf("block video: initial palette mismatch")
		}
		return nil
	}
	for c := range p.tab {
		for k := 0; k < 2; k++ {
			s := k
			if k == pkCell8 {
				s = 2
			} // 8x8 masks are ordered in 4x4 quarters.
			original := &staticTabs[q][min(c, 1)][s]
			t := &p.tab[c][k]
			t.keys = append([]pkey(nil), original.keys...)
			t.present = make([]bool, len(t.keys))
			for i, key := range t.keys {
				t.idx[key], t.present[i] = uint16(i), true
			}
		}
	}
	p.seedQ, p.seeded = q, true
	return nil
}

func (p *AdaptivePalette) beginFrame() {
	p.mu.Lock()
	defer p.mu.Unlock()
	p.frameDefs = p.frameDefs[:0]
	p.frameSeen = make(map[paletteID]bool)
}

// find uses only acknowledged slots. A pending slot is announced again only
// if its mask actually appears in this frame.
func (t *palTab) find(key pkey) (uint16, bool) {
	p := t.owner
	if p == nil || !p.ackMode {
		i, ok := t.idx[key]
		return i, ok
	}
	p.mu.Lock()
	defer p.mu.Unlock()
	t = &p.tab[t.channel][t.kind]
	if i, ok := t.idx[key]; ok {
		return i, true
	}
	if !p.sender {
		return 0, false
	}
	c, k := t.channel, t.kind
	i, exists := p.entries[c][k][key]
	if !exists {
		if len(p.seen[c][k]) >= 8192 {
			clear(p.seen[c][k])
		}
		p.seen[c][k][key]++
		threshold := uint32(16)
		if k >= pkGroup {
			threshold = 64
		}
		if p.seen[c][k][key] < threshold || len(t.keys) >= 4096 {
			return 0, false
		}
		i = uint16(len(t.keys))
		p.entries[c][k][key] = i
		t.keys = append(t.keys, key)
		// The local decoder may use the definition in this frame, but the
		// encoder will not use it without an announcement until confirmed.
		t.present = append(t.present, true)
		delete(p.seen[c][k], key)
	}
	id := paletteID{byte(c), byte(k), i}
	if p.frameSeen[id] {
		return i, true
	}
	p.frameDefs = append(p.frameDefs, paletteDefinition{id, key})
	p.frameSeen[id] = true
	return i, true
}

func paletteDefinitionShape(k int) (int, int) {
	if k == pkCell4 {
		return 1, 2
	}
	if k == pkCell8 {
		return 1, 8
	}
	if k < pkGroup || k >= pkKinds {
		return 0, 0
	}
	side := [3]int{2, 4, 8}[(k-pkGroup)%3]
	n := 4
	if k >= pkGroup+3 {
		n = 9
	}
	return n, (side*side + 7) / 8
}

// wrapAcknowledgedPalette attaches definitions to the frame containing them.
// Uppercase frame types distinguish this format from the legacy palette.
func (p *AdaptivePalette) wrapAcknowledgedPalette(frame []byte) []byte {
	p.mu.Lock()
	defer p.mu.Unlock()
	defs := []byte{p.seedQ}
	defs = binary.AppendUvarint(defs, uint64(len(p.frameDefs)))
	for _, d := range p.frameDefs {
		defs = append(defs, d.id.c, d.id.k)
		defs = binary.BigEndian.AppendUint16(defs, d.id.index)
		n, width := paletteDefinitionShape(int(d.id.k))
		for j := 0; j < n; j++ {
			for shift := (width - 1) * 8; shift >= 0; shift -= 8 {
				defs = append(defs, byte(d.key[j]>>shift))
			}
		}
	}
	typ := byte('C')
	if frame[0] == blockVideoKey {
		typ = 'K'
	}
	out := []byte{typ}
	out = binary.AppendUvarint(out, uint64(len(defs)))
	out = append(out, defs...)
	return append(out, frame[1:]...)
}

func parseAcknowledgedPalette(frame []byte) ([]paletteDefinition, []byte, error) {
	if len(frame) < 2 || frame[0] != 'K' && frame[0] != 'C' {
		return nil, nil, fmt.Errorf("block video: invalid palette frame")
	}
	size, n := binary.Uvarint(frame[1:])
	if n <= 0 || size > uint64(len(frame)-1-n) {
		return nil, nil, fmt.Errorf("block video: invalid palette definitions")
	}
	data := frame[1+n : 1+n+int(size)]
	body := frame[1+n+int(size):]
	if len(data) == 0 || data[0] > 99 {
		return nil, nil, fmt.Errorf("block video: invalid initial palette")
	}
	data = data[1:]
	count, n := binary.Uvarint(data)
	if n <= 0 || count > maxPaletteDefinitions || count > uint64((len(data)-max(n, 0))/5) {
		return nil, nil, fmt.Errorf("block video: invalid palette count")
	}
	data = data[n:]
	defs := make([]paletteDefinition, 0, count)
	for range count {
		if len(data) < 4 {
			return nil, nil, fmt.Errorf("block video: short palette definition")
		}
		id := paletteID{data[0], data[1], binary.BigEndian.Uint16(data[2:])}
		data = data[4:]
		num, width := paletteDefinitionShape(int(id.k))
		if id.c >= 3 || num == 0 || id.index >= 4096 || len(data) < num*width {
			return nil, nil, fmt.Errorf("block video: invalid palette entry")
		}
		var key pkey
		for j := 0; j < num; j++ {
			for range width {
				key[j] = key[j]<<8 | uint64(data[0])
				data = data[1:]
			}
		}
		defs = append(defs, paletteDefinition{id, key})
	}
	if len(data) != 0 {
		return nil, nil, fmt.Errorf("block video: trailing palette definitions")
	}
	typ := blockVideoChange
	if frame[0] == 'K' {
		typ = blockVideoKey
	}
	inner := append([]byte{typ}, body...)
	return defs, inner, nil
}

func (p *AdaptivePalette) installDefinitions(defs []paletteDefinition, confirm bool) error {
	p.mu.Lock()
	defer p.mu.Unlock()
	for _, d := range defs {
		t := &p.tab[d.id.c][d.id.k]
		i := int(d.id.index)
		if p.sender {
			if i >= len(t.keys) || t.keys[i] != d.key {
				return fmt.Errorf("block video: unknown palette acknowledgement")
			}
		} else {
			for len(t.keys) <= i {
				t.keys = append(t.keys, pkey{})
				t.present = append(t.present, false)
			}
			if t.present[i] && t.keys[i] != d.key {
				return fmt.Errorf("block video: conflicting palette entry")
			}
			t.keys[i] = d.key
		}
		if !p.sender || confirm {
			t.present[i] = true
			t.idx[d.key] = d.id.index
		}
	}
	return nil
}

// AcknowledgePaletteFrame marks the definitions carried by a received frame
// as known to the receiver. Calling it repeatedly is safe.
func (v *BlockVideoEncoder) AcknowledgePaletteFrame(frame []byte) error {
	if v.Enc.Palette == nil || !v.Enc.Palette.ackMode {
		return nil
	}
	defs, _, err := parseAcknowledgedPalette(frame)
	if err != nil {
		return err
	}
	return v.Enc.Palette.installDefinitions(defs, true)
}

// PaletteFrameAcknowledgement keeps only the definitions needed to process
// a later acknowledgement, without retaining the encoded picture.
func PaletteFrameAcknowledgement(frame []byte) ([]byte, error) {
	if len(frame) < 2 || frame[0] != 'K' && frame[0] != 'C' {
		return nil, fmt.Errorf("block video: invalid palette frame")
	}
	size, n := binary.Uvarint(frame[1:])
	if n <= 0 || size > uint64(len(frame)-1-n) {
		return nil, fmt.Errorf("block video: invalid palette definitions")
	}
	end := 1 + n + int(size)
	if end <= 1+n {
		return nil, fmt.Errorf("block video: missing initial palette")
	}
	count, k := binary.Uvarint(frame[2+n : end])
	if k <= 0 || count > maxPaletteDefinitions {
		return nil, fmt.Errorf("block video: invalid palette count")
	}
	if count == 0 {
		return nil, nil
	}
	return append([]byte(nil), frame[:end]...), nil
}
