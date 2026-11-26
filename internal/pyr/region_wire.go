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
	tintVariant
	solidRegion
	packedCommands // wraps an entire sequence of region commands
	paintPoint
	paintLevels
	atlasRegion0
	atlasRegion1
	atlasPoint0
	atlasPoint1
	cropVariant
	refreshAtlas0
	refreshAtlas1
	atlasBatch0
	atlasBatch1
	localRegion0
	localRegion1
	localPoint0
	localPoint1
)

// Local motion vectors fit in the opcode. A point has implicit dimensions.
const (
	nearMoveBase  byte = 64
	nearPointBase byte = 128
	nearMoveCodes      = 7 * 7
)

func localMoveOpcode(op byte) bool {
	return op >= nearMoveBase && op < nearMoveBase+nearMoveCodes || op >= nearPointBase && op < nearPointBase+nearMoveCodes
}

func moveCommand(r image.Rectangle, src image.Point, width int) []byte {
	off := src.Sub(r.Min)
	if abs(off.X) > 3 || abs(off.Y) > 3 {
		return binary.AppendUvarint(command(moveRegion, r, width), uint64(src.Y*width+src.X))
	}
	code := byte((off.Y+3)*7 + off.X + 3)
	if r.Dx() == 1 && r.Dy() == 1 {
		return binary.AppendUvarint([]byte{nearPointBase + code}, uint64(r.Min.Y*width+r.Min.X))
	}
	return command(nearMoveBase+code, r, width)
}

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
	atlas        [atlasSlots]*image.YCbCr
	palette      [atlasSlots]*atlasPalette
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
	if b[0] == packedCommands {
		n, used := binary.Uvarint(b[1:])
		if used <= 0 || n == 0 || n > uint64(commandLimit(w, h)) {
			return nil, errRegion
		}
		decoder, err := d.zstdDecoder()
		if err != nil {
			return nil, err
		}
		b, err = decoder.DecodeAll(b[1+used:], make([]byte, 0, int(n)))
		if err != nil || len(b) != int(n) {
			return nil, errRegion
		}
	}
	refreshSlot := -1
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
		if op == atlasBatch0 || op == atlasBatch1 {
			slot := op - atlasBatch0
			if key || d.atlas[slot] == nil {
				return nil, errRegion
			}
			src, pal := d.atlasSource(slot)
			var err error
			b, err = readAtlasBatch(b, dst, src, pal)
			if err != nil {
				return nil, err
			}
			first = false
			continue
		}
		if op == refreshAtlas0 || op == refreshAtlas1 {
			if key || first || len(b) != 0 {
				return nil, errRegion
			}
			refreshSlot = int(op - refreshAtlas0)
			break
		}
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
		if !ok || pos >= uint64(w*h) {
			return nil, errRegion
		}
		x, y := int(pos)%w, int(pos)/w
		width, height := uint64(1), uint64(1)
		wok, hok := true, true
		local := localMoveOpcode(op)
		if op != paintPoint && op != atlasPoint0 && op != atlasPoint1 && op != localPoint0 && op != localPoint1 && !(local && op >= nearPointBase) {
			width, wok = read()
			height, hok = read()
		}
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
		if op == saveRegion || op == useRegion || op == defineRegion || op == cropRegion || op == cropVariant || op == useVariant || op == storeVariant || op == defineVariant {
			id, ok = read()
			if !ok || id == 0 {
				return nil, errRegion
			}
		}
		if local {
			code := int(op % nearMoveBase)
			sx, sy := x+code%7-3, y+code/7-3
			if key || sx < 0 || sy < 0 || sx+rw > w || sy+rh > h {
				return nil, errRegion
			}
			area.put(prev.at(sx, sy, rw, rh))
			continue
		}
		switch op {
		case atlasRegion0, atlasRegion1, atlasPoint0, atlasPoint1, localRegion0, localRegion1, localPoint0, localPoint1:
			slot := (op - atlasRegion0) % atlasSlots
			if op >= localRegion0 {
				slot = (op - localRegion0) % atlasSlots
			}
			if key || d.atlas[slot] == nil {
				return nil, errRegion
			}
			src, pal := d.atlasSource(slot)
			var err error
			b, err = readAtlas(b, dst, src, pal, image.Rect(x, y, x+rw, y+rh), op >= localRegion0)
			if err != nil {
				return nil, err
			}
		case paintLevels:
			var err error
			b, err = readLevels(b, area)
			if err != nil {
				return nil, err
			}
		case paintPoint:
			if len(b) < 3 {
				return nil, errRegion
			}
			for k := range area.p {
				area.p[k][0] = b[k]
			}
			b = b[3:]
		case solidRegion:
			if len(b) < 3 {
				return nil, errRegion
			}
			putSolid(area, [3]byte{b[0], b[1], b[2]})
			b = b[3:]
		case tintVariant:
			source, ok := read()
			if !ok || len(b) < 3 {
				return nil, errRegion
			}
			var base pixels
			if source == 0 {
				if key {
					return nil, errRegion
				}
				base = prev.at(x, y, rw, rh)
			} else {
				s := variants.get(source)
				if s.id != source || s.px.w != rw || s.px.h != rh {
					return nil, errRegion
				}
				base = s.px
			}
			putTint(area, base, [3]int{int(int8(b[0])), int(int8(b[1])), int(int8(b[2]))})
			b = b[3:]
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
		case cropRegion, cropVariant:
			s := slots[id%regionSlots]
			if op == cropVariant {
				s = variants.get(id)
			}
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
	if key {
		clear(d.atlas[:])
		clear(d.palette[:])
	}
	if key || seq%atlasInterval == 0 {
		refreshSlot = int((seq / atlasInterval) % atlasSlots)
	}
	if refreshSlot >= 0 {
		d.atlas[refreshSlot] = next
		d.palette[refreshSlot] = nil
	}
	d.prediction.update(next, key)
	return le.AppendUint64(nil, seq), nil
}

func (d *RegionDecoder) atlasSource(slot byte) (pixels, *atlasPalette) {
	src := planes(d.atlas[slot])
	if d.palette[slot] == nil {
		d.palette[slot] = new(atlasPalette)
		d.palette[slot].build(src)
	}
	return src, d.palette[slot]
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

// Even tiny edits carry positions and dimensions. Coding them together lets
// neighbouring edits share symbols without changing their reconstruction.
func commandLimit(w, h int) int { return min(32<<20, 64*w*h+256) }

func (e *RegionEncoder) packCommands(packet []byte) []byte {
	commands := packet[regionHeader:]
	if len(commands) < 256 || len(commands) > commandLimit(e.bounds.Dx(), e.bounds.Dy()) {
		return packet
	}
	if e.commandEncoder == nil {
		z, err := zstd.NewWriter(nil, zstd.WithEncoderConcurrency(1), zstd.WithEncoderLevel(zstd.SpeedDefault), zstd.WithWindowSize(128<<10))
		if err != nil {
			return packet
		}
		e.commandEncoder = z
	}
	out := append([]byte(nil), packet[:regionHeader]...)
	out = binary.AppendUvarint(append(out, packedCommands), uint64(len(commands)))
	out = e.commandEncoder.EncodeAll(commands, out)
	if len(out) >= len(packet) {
		return packet
	}
	return out
}
