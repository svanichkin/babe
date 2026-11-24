// The lossy region stream uses its own signature. A packet is one atomic
// edit of the previous picture. Copies always read the previous picture,
// while a save snapshots the already reconstructed pixels at that command.
package pyr

import (
	"encoding/binary"
	"errors"
	"image"

	"github.com/klauspost/compress/s2"
	"github.com/klauspost/compress/zstd"
)

const (
	regionSlots  = 256
	regionHeader = 17 // magic, sequence, key flag, width, height
)
const (
	paintRaw byte = iota
	paintPacked
	moveRegion
	useRegion
	saveRegion
	defineRegion    // both paints and installs the sample
	cropRegion      // restore a visible portion of a larger cached element
	patchRegion     // add a compressed residual to the current canvas
	meanPatchRegion // add a compressed residual to the shared temporal prediction
	storeVariant
	useVariant
	defineVariant
	forgetVariant
)

var ErrRegionSequence = errors.New("pyr: missing region frame")
var errRegion = errors.New("pyr: invalid region packet")

type pixels struct {
	p            [3][]byte
	stride, w, h int
}

func planes(im *image.YCbCr) pixels {
	return pixels{[3][]byte{im.Y, im.Cb, im.Cr}, im.YStride, im.Rect.Dx(), im.Rect.Dy()}
}

func (p pixels) at(x, y, w, h int) pixels {
	for i := range p.p {
		p.p[i] = p.p[i][y*p.stride+x:]
	}
	p.w, p.h = w, h
	return p
}
func (p pixels) put(src pixels) {
	for k := range p.p {
		for y := 0; y < p.h; y++ {
			copy(p.p[k][y*p.stride:][:p.w], src.p[k][y*src.stride:][:p.w])
		}
	}
}
func (p pixels) bytes() []byte {
	b := make([]byte, 3*p.w*p.h)
	compact(b, p.w, p.h).put(p)
	return b
}
func compact(b []byte, w, h int) pixels {
	n := w * h
	return pixels{[3][]byte{b[:n], b[n : 2*n], b[2*n:]}, w, w, h}
}

type regionSample struct {
	id uint64
	px pixels
}
type RegionDecoder struct {
	frame        *image.YCbCr
	seq          uint64
	slots        [regionSlots]regionSample
	patchDecoder *zstd.Decoder
	prediction   regionPrediction
	variants     map[uint64]regionSample
	variantBytes int
}

func (d *RegionDecoder) Sequence() uint64      { return d.seq }
func (d *RegionDecoder) Picture() *image.YCbCr { return d.frame }

// Decode returns an eight-byte packet acknowledgement after a successful
// commit. Duplicate delivery of the last packet may regenerate its ACK.
func (d *RegionDecoder) Decode(packet []byte) ([]byte, error) {
	if len(packet) < regionHeader || string(packet[:4]) != "PYRC" {
		return nil, errRegion
	}
	seq := le.Uint64(packet[4:])
	key := packet[12] == 1
	w, h := int(le.Uint16(packet[13:])), int(le.Uint16(packet[15:]))
	if seq == 0 || packet[12] > 1 || !dimensions(w, h) {
		return nil, errRegion
	}
	if d.frame != nil && seq == d.seq {
		return le.AppendUint64(nil, seq), nil
	}
	if seq < d.seq || (!key && (d.frame == nil || seq != d.seq+1 || w != d.frame.Rect.Dx() || h != d.frame.Rect.Dy())) {
		return nil, ErrRegionSequence
	}
	next := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
	dst := planes(next)
	slots := d.slots
	variants := variantEdits{base: d.variants, bytes: d.variantBytes}
	var prev pixels
	if key {
		slots = [regionSlots]regionSample{}
		variants = variantEdits{}
	} else {
		prev = planes(d.frame)
		dst.put(prev)
	}
	b := packet[regionHeader:]
	if len(b) == 0 {
		return nil, errRegion
	}
	first := true
	read := func() (uint64, bool) {
		v, n := binary.Uvarint(b)
		if n <= 0 {
			return 0, false
		}
		b = b[n:]
		return v, true
	}
	for len(b) > 0 {
		op := b[0]
		b = b[1:]
		if op == forgetVariant {
			id, ok := read()
			old := variants.get(id)
			if (first && key) || !ok || id == 0 || old.id != id {
				return nil, errRegion
			}
			variants.bytes -= variantCost(old.px.w, old.px.h)
			variants.set(id, regionSample{})
			continue
		}
		pos, ok := read()
		if !ok || pos >= uint64(w*h) || len(b) < 2 {
			return nil, errRegion
		}
		x, y := int(pos)%w, int(pos)/w
		width, wok := read()
		height, hok := read()
		if !wok || !hok || width == 0 || height == 0 || width > uint64(w-x) || height > uint64(h-y) {
			return nil, errRegion
		}
		rw, rh := int(width), int(height)
		if first && key && ((op != paintRaw && op != paintPacked) || x != 0 || y != 0 || rw != w || rh != h) {
			return nil, errRegion
		}
		first = false
		area := dst.at(x, y, rw, rh)
		var id uint64
		if op == saveRegion || op == useRegion || op == defineRegion || op == cropRegion || op == useVariant || op == storeVariant || op == defineVariant {
			id, ok = read()
			if !ok || id == 0 {
				return nil, errRegion
			}
		}
		switch op {
		case patchRegion, meanPatchRegion:
			size, ok := read()
			if !ok || size == 0 || size > uint64(len(b)) {
				return nil, errRegion
			}
			base := area
			if op == meanPatchRegion {
				if key || d.prediction.im == nil {
					return nil, errRegion
				}
				base = planes(d.prediction.im).at(x, y, rw, rh)
			}
			if err := d.applyPatch(area, b[:size], base); err != nil {
				return nil, err
			}
			b = b[size:]
		case useRegion, useVariant:
			s := slots[id%regionSlots]
			if op == useVariant {
				s = variants.get(id)
			}
			if s.id != id || s.px.w != rw || s.px.h != rh {
				return nil, errRegion
			}
			area.put(s.px)
		case cropRegion:
			s := slots[id%regionSlots]
			off, ok := read()
			if !ok || s.id != id || off >= uint64(s.px.w*s.px.h) {
				return nil, errRegion
			}
			sx, sy := int(off)%s.px.w, int(off)/s.px.w
			if sx+rw > s.px.w || sy+rh > s.px.h {
				return nil, errRegion
			}
			area.put(s.px.at(sx, sy, rw, rh))
		case moveRegion:
			src, ok := read()
			if key || !ok || src >= uint64(w*h) {
				return nil, errRegion
			}
			sx, sy := int(src)%w, int(src)/w
			if sx+rw > w || sy+rh > h {
				return nil, errRegion
			}
			area.put(prev.at(sx, sy, rw, rh))
		case paintRaw, paintPacked, defineRegion, saveRegion, storeVariant, defineVariant:
			if op != saveRegion && op != storeVariant {
				kind := op
				if op == defineRegion || op == defineVariant {
					if len(b) == 0 || b[0] > paintPacked {
						return nil, errRegion
					}
					kind, b = b[0], b[1:]
				}
				n := 3 * rw * rh
				if kind == paintPacked {
					size, ok := read()
					if !ok || size > uint64(len(b)) || size > uint64(s2.MaxEncodedLen(n)) {
						return nil, errRegion
					}
					code := b[:size]
					b = b[size:]
					if m, err := s2.DecodedLen(code); err != nil || m != n {
						return nil, errRegion
					}
					raw, err := s2.Decode(nil, code)
					if err != nil {
						return nil, errRegion
					}
					area.put(compact(raw, rw, rh))
				} else {
					if len(b) < n {
						return nil, errRegion
					}
					area.put(compact(b[:n], rw, rh))
					b = b[n:]
				}
			}
			if op == storeVariant || op == defineVariant {
				old := variants.get(id)
				if old.id != 0 {
					if old.px.w != rw || old.px.h != rh || !matches(old.px, area, 0) {
						return nil, errRegion
					}
				} else {
					cost := variantCost(rw, rh)
					if variants.bytes+cost > variantBudget {
						return nil, errRegion
					}
					variants.bytes += cost
					variants.set(id, regionSample{id, compact(area.bytes(), rw, rh)})
				}
			}
			if op == saveRegion || op == defineRegion {
				if rw*rh > slotCapacity(int(id%regionSlots)) || slots[id%regionSlots].id > id {
					return nil, errRegion
				}
				old := slots[id%regionSlots]
				if old.id == id {
					if old.px.w != rw || old.px.h != rh || !matches(old.px, area, 0) {
						return nil, errRegion
					}
				} else {
					slots[id%regionSlots] = regionSample{id, compact(area.bytes(), rw, rh)}
				}
			}
		default:
			return nil, errRegion
		}
	}
	d.variants, d.variantBytes = variants.commit(), variants.bytes
	d.frame, d.seq, d.slots = next, seq, slots
	d.prediction.update(next, key)
	return le.AppendUint64(nil, seq), nil
}

func command(op byte, r image.Rectangle, w int) []byte {
	b := binary.AppendUvarint([]byte{op}, uint64(r.Min.Y*w+r.Min.X))
	b = binary.AppendUvarint(b, uint64(r.Dx()))
	return binary.AppendUvarint(b, uint64(r.Dy()))
}
func paint(r image.Rectangle, w int, px pixels, id uint64) []byte {
	raw := px.bytes()
	code := s2.Encode(nil, raw)
	kind := paintRaw
	data := raw
	if len(code)+binary.MaxVarintLen16 < len(raw) {
		kind = paintPacked
		data = append(binary.AppendUvarint(nil, uint64(len(code))), code...)
	}
	var b []byte
	if id == 0 {
		b = command(kind, r, w)
	} else {
		b = binary.AppendUvarint(command(defineRegion, r, w), id)
		b = append(b, kind)
	}
	return append(b, data...)
}

// Slot budgets bound memory while admitting a complete large background
// and many smaller objects. No restriction on aspect ratio or placement.
func slotCapacity(i int) int {
	switch {
	case i == 0:
		return maxPixels
	case i < 4:
		return 1024 * 1024
	case i < 32:
		return 64 * 1024
	default:
		return 4096
	}
}
