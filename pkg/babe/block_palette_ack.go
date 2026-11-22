package babe

import (
	"encoding/binary"
	"errors"
	"fmt"
)

// The adaptive palette over a path that loses frames (block video; the
// user's scheme, 2026-11-22). Nothing of the palette is sent: both sides
// learn it from the frames, but only from frames the receiver is known to
// have. Each frame is numbered; the receiver's decoder notes the cells and
// groups of each frame it decodes, and the receiver acknowledges the
// frame's number. The coder takes frames in order: one acknowledged is
// learnt from, one not acknowledged within palSyncWait later frames is
// passed over. Each frame tells which frames before it were taken: the
// last taken (resolved) and those passed over among the palSyncWindow
// before it, so the receiver takes the same frames in the same order,
// before decoding the frame, and both palettes stay the same. A frame lost
// or an acknowledgement lost costs nothing but that frame's learning.
// Keyframes keep the palette. Only when the receiver cannot tell what was
// taken (a gap longer than palSyncWindow) the two start again: the
// receiver reports ErrPaletteSync, the coder's ResetPalette starts a new
// epoch, and every frame carries the epoch.
//
// A frame: 'P', the frame's number, the epoch, the frame's number less the
// last taken, the count of frames passed over and each as the last taken
// less it (uvarints), then the frame (blockVideoKey, Change or Subtiles).

const (
	palSyncTag    = 'P'
	palSyncWait   = 16 // frames after which one not acknowledged is passed over
	palSyncWindow = 64 // frames passed over that a frame lists
)

// ErrPaletteSync: the receiver cannot follow the coder's palette (a gap of
// frames longer than palSyncWindow): the coder must ResetPalette.
var ErrPaletteSync = errors.New("block video: palette out of step, reset needed")

// palSync is an adaptive palette's state for a lossy path.
type palSync struct {
	on       bool
	notes    map[uint32]*[3][pkKinds][]pkey // the cells and groups of each frame decoded, not yet taken
	resolved uint32                         // the frames up to this one are taken or passed over
	cur      uint32                         // the frame being decoded
	epoch    uint32
	// The coder's.
	next    uint32          // the next frame's number (from 1)
	acked   map[uint32]bool // frames acknowledged, not yet taken
	skipped []uint32        // frames passed over, the newest last
}

func newSyncedPalette() *AdaptivePalette {
	p := NewAdaptivePalette()
	p.sync = palSync{on: true, notes: map[uint32]*[3][pkKinds][]pkey{}, acked: map[uint32]bool{}, next: 1}
	return p
}

// stash keeps what was noted of the frame decoded for when it is taken.
func (p *AdaptivePalette) stash() {
	n := new([3][pkKinds][]pkey)
	for c := range p.learn {
		for k := range p.learn[c] {
			n[c][k] = append([]pkey(nil), p.learn[c][k]...)
			p.learn[c][k] = p.learn[c][k][:0]
		}
	}
	if p.sync.cur > p.sync.resolved {
		p.sync.notes[p.sync.cur] = n
	}
}

// take learns from frame f's notes (none: nothing).
func (p *AdaptivePalette) take(f uint32) {
	n := p.sync.notes[f]
	delete(p.sync.notes, f)
	if n == nil {
		return
	}
	for c := range p.learn {
		for k := range p.learn[c] {
			p.learn[c][k] = append(p.learn[c][k][:0], n[c][k]...)
		}
	}
	p.learnCommit()
}

// resolveTo takes the frames after the last taken up to r but those in
// skip, in order. The receiver cannot tell for a frame it has notes of
// more than palSyncWindow before r whether it was passed over: out of step.
func (p *AdaptivePalette) resolveTo(r uint32, skip map[uint32]bool) error {
	s := &p.sync
	if r <= s.resolved {
		return nil
	}
	for f := s.resolved + 1; f <= r; f++ {
		if r-f >= palSyncWindow && s.notes[f] != nil {
			return ErrPaletteSync
		}
		if skip[f] {
			delete(s.notes, f)
			continue
		}
		p.take(f)
	}
	s.resolved = r
	return nil
}

// advance is the coder's taking before frame next: in order, frames
// acknowledged taken, frames not acknowledged within palSyncWait passed
// over.
func (p *AdaptivePalette) advance() {
	s := &p.sync
	for f := s.resolved + 1; f < s.next; f++ {
		switch {
		case s.acked[f]:
			delete(s.acked, f)
			p.take(f)
		case s.next-f > palSyncWait:
			delete(s.notes, f)
			s.skipped = append(s.skipped, f)
		default:
			return
		}
		s.resolved = f
	}
}

// header is the frame number's and the taking's header (the coder's), and
// the number.
func (p *AdaptivePalette) header() ([]byte, uint32) {
	s := &p.sync
	f := s.next
	s.next++
	// The frames passed over within the window before the last taken.
	for len(s.skipped) > 0 && s.resolved-s.skipped[0] >= palSyncWindow {
		s.skipped = s.skipped[1:]
	}
	h := []byte{palSyncTag}
	h = binary.AppendUvarint(h, uint64(f))
	h = binary.AppendUvarint(h, uint64(s.epoch))
	h = binary.AppendUvarint(h, uint64(f-s.resolved))
	h = binary.AppendUvarint(h, uint64(len(s.skipped)))
	for _, k := range s.skipped {
		h = binary.AppendUvarint(h, uint64(s.resolved-k))
	}
	return h, f
}

// syncHeader reads a frame's header: its number, epoch, the last taken,
// those passed over, and the frame inside.
func syncHeader(data []byte) (f, epoch, resolved uint32, skip map[uint32]bool, inner []byte, err error) {
	bad := fmt.Errorf("block video: a bad palette header")
	if len(data) < 2 || data[0] != palSyncTag {
		return 0, 0, 0, nil, nil, bad
	}
	p := 1
	uv := func() (uint64, bool) {
		v, k := binary.Uvarint(data[p:])
		if k <= 0 {
			return 0, false
		}
		p += k
		return v, true
	}
	fv, ok1 := uv()
	ev, ok2 := uv()
	rv, ok3 := uv()
	nv, ok4 := uv()
	if !ok1 || !ok2 || !ok3 || !ok4 || fv == 0 || fv > 1<<32-1 || rv > fv || nv > palSyncWindow {
		return 0, 0, 0, nil, nil, bad
	}
	f, epoch, resolved = uint32(fv), uint32(ev), uint32(fv-rv)
	skip = map[uint32]bool{}
	for range nv {
		d, ok := uv()
		if !ok || d > uint64(resolved) {
			return 0, 0, 0, nil, nil, bad
		}
		skip[resolved-uint32(d)] = true
	}
	if p >= len(data) {
		return 0, 0, 0, nil, nil, bad
	}
	return f, epoch, resolved, skip, data[p:], nil
}

// receive readies the receiver's palette for frame data (its header): a
// new epoch starts it again, the frames taken before are taken; it returns
// the frame inside.
func (p *AdaptivePalette) receive(data []byte) ([]byte, error) {
	f, epoch, resolved, skip, inner, err := syncHeader(data)
	if err != nil {
		return nil, err
	}
	s := &p.sync
	if epoch != s.epoch {
		p.Reset()
		s.notes, s.epoch, s.resolved = map[uint32]*[3][pkKinds][]pkey{}, epoch, resolved
	}
	if err := p.resolveTo(resolved, skip); err != nil {
		return nil, err
	}
	s.cur = f
	return inner, nil
}

// UseAcknowledgedPalette codes the masks by a palette learnt from the
// frames the receiver acknowledged (block_palette_ack.go); the receiver's
// decoder uses BlockVideoDecoder.UseAcknowledgedPalette, and each frame's
// acknowledgement goes back to AcknowledgePaletteFrame.
func (v *BlockVideoEncoder) UseAcknowledgedPalette() {
	p := newSyncedPalette()
	v.dec.Dec.Palette, v.Enc.Palette = p, p
}

// UseAcknowledgedPalette learns the palette the coder codes with.
func (d *BlockVideoDecoder) UseAcknowledgedPalette() { d.Dec.Palette = newSyncedPalette() }

// ResetPalette starts the palette again on both sides (the receiver
// reported ErrPaletteSync).
func (v *BlockVideoEncoder) ResetPalette() {
	p := v.Enc.Palette
	if p == nil || !p.sync.on {
		return
	}
	p.Reset()
	s := &p.sync
	s.epoch++
	s.resolved = s.next - 1
	s.notes, s.acked, s.skipped = map[uint32]*[3][pkKinds][]pkey{}, map[uint32]bool{}, nil
}

// PaletteFrameAcknowledgement is what the receiver sends back for frame
// (its number), nil for a frame without the palette.
func PaletteFrameAcknowledgement(frame []byte) ([]byte, error) {
	if len(frame) == 0 || frame[0] != palSyncTag {
		return nil, nil
	}
	f, k := binary.Uvarint(frame[1:])
	if k <= 0 {
		return nil, fmt.Errorf("block video: a bad palette header")
	}
	return binary.AppendUvarint([]byte{palSyncTag}, f), nil
}

// AcknowledgePaletteFrame tells the coder the receiver has the frame (the
// frame itself or its PaletteFrameAcknowledgement).
func (v *BlockVideoEncoder) AcknowledgePaletteFrame(frame []byte) error {
	p := v.Enc.Palette
	if p == nil || !p.sync.on || len(frame) == 0 || frame[0] != palSyncTag {
		return nil
	}
	f, k := binary.Uvarint(frame[1:])
	if k <= 0 || f == 0 {
		return fmt.Errorf("block video: a bad palette acknowledgement")
	}
	if uint32(f) > p.sync.resolved && uint32(f) < p.sync.next {
		p.sync.acked[uint32(f)] = true
	}
	return nil
}

// BlockVideoKeyframe reports whether a block video frame is a keyframe
// (behind the palette's header too).
func BlockVideoKeyframe(frame []byte) bool {
	if len(frame) > 0 && frame[0] == palSyncTag {
		_, _, _, _, inner, err := syncHeader(frame)
		return err == nil && (inner[0] == blockVideoKey || inner[0] == blockVideoChatKey)
	}
	return len(frame) > 0 && (frame[0] == blockVideoKey || frame[0] == blockVideoChatKey)
}
