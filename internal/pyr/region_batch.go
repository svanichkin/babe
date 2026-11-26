package pyr

import (
	"encoding/binary"
	"image"
)

// Positions and sizes are encoded together; texture tokens remain in their
// original order so later edits still see earlier writes on the same canvas.
const maxAtlasBatch = 64

type atlasSpan struct {
	start, body, end int
	r                image.Rectangle
}

func (e *RegionEncoder) batchAtlas(packet []byte) []byte {
	var out []byte
	copied := 0
	for i := 0; i < len(e.atlasSpans); {
		j := i + 1
		for j < len(e.atlasSpans) && j-i < maxAtlasBatch && e.atlasSpans[j-1].end == e.atlasSpans[j].start {
			j++
		}
		run := e.atlasSpans[i:j]
		i = j
		if len(run) < 2 {
			continue
		}
		first, last := run[0].start, run[len(run)-1].end
		if out == nil {
			out = make([]byte, 0, len(packet))
		}
		out = append(out, packet[copied:first]...)
		begin := len(out)
		out = appendAtlasBatch(out, packet, run, e.bounds.Dx())
		if len(out)-begin >= last-first {
			out = append(out[:begin], packet[first:last]...)
		}
		copied = last
	}
	if out == nil {
		return packet
	}
	out = append(out, packet[copied:]...)
	saved := len(packet) - len(out)
	e.Stats.Payload.References -= saved
	e.Stats.Payload.AddressSavings += saved
	return out
}

func appendAtlasBatch(out, packet []byte, run []atlasSpan, w int) []byte {
	slot := (packet[run[0].start] - localRegion0) % atlasSlots
	out = append(out, atlasBatch0+slot)
	out = binary.AppendUvarint(out, uint64(len(run)))
	shapeStart := len(out)
	out = append(out, make([]byte, (len(run)+1)/2)...)
	last := 0
	for i, span := range run {
		r := span.r
		pos := r.Min.Y*w + r.Min.X
		out = binary.AppendVarint(out, int64(pos-last))
		last = pos
		shape := 15
		if r.Dx() <= 4 && r.Dy() <= 4 {
			shape = (r.Dy()-1)*4 + r.Dx() - 1
		}
		out[shapeStart+i/2] |= byte(shape) << uint(4*(i%2))
		if shape == 15 {
			out = binary.AppendUvarint(out, uint64(r.Dx()))
			out = binary.AppendUvarint(out, uint64(r.Dy()))
		}
	}
	for _, span := range run {
		out = append(out, packet[span.body:span.end]...)
	}
	return out
}

func readAtlasBatch(b []byte, dst, src pixels, pal *atlasPalette) ([]byte, error) {
	count, n := binary.Uvarint(b)
	if n <= 0 || count < 2 || count > maxAtlasBatch || count > uint64(len(b[n:])/2) {
		return nil, errRegion
	}
	shapes := b[n : n+(int(count)+1)/2]
	b = b[n+len(shapes):]
	var rects [maxAtlasBatch]image.Rectangle
	last := 0
	for i := range int(count) {
		d, used := binary.Varint(b)
		if used <= 0 || d < -int64(last) || d >= int64(dst.w*dst.h-last) {
			return nil, errRegion
		}
		pos := last + int(d)
		last = pos
		b = b[used:]
		shape := (shapes[i/2] >> uint(4*(i%2))) & 15
		width, height := uint64(shape%4+1), uint64(shape/4+1)
		if shape == 15 {
			width, used = binary.Uvarint(b)
			if used <= 0 {
				return nil, errRegion
			}
			b = b[used:]
			height, used = binary.Uvarint(b)
			if used <= 0 {
				return nil, errRegion
			}
			b = b[used:]
		}
		x, y := pos%dst.w, pos/dst.w
		if width == 0 || height == 0 || width > uint64(dst.w-x) || height > uint64(dst.h-y) {
			return nil, errRegion
		}
		rects[i] = image.Rect(x, y, x+int(width), y+int(height))
	}
	for _, r := range rects[:count] {
		var err error
		b, err = readAtlas(b, dst, src, pal, r, true)
		if err != nil {
			return nil, err
		}
	}
	return b, nil
}
