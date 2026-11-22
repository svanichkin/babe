package pyr

import (
	"encoding/binary"
	"fmt"
	"image"
)

// Cache expansions once, in tile order. The input can never make a cycle:
// each child's level must be exactly one below its parent's.
type block struct {
	level int
	px    [64]uint32
}

// Decoder needs only the ordered packets, not the encoder's statistics.
type Decoder struct {
	w, h   int
	next   uint32
	blocks []block
	prev   *image.YCbCr // read-only after publication, also for the caller
}

func (d *Decoder) Decode(packet []byte) (*image.YCbCr, error) {
	if len(packet) < header || string(packet[:4]) != "PYR1" {
		return nil, fmt.Errorf("pyr: invalid header")
	}
	seq := le.Uint32(packet[4:])
	w, h := int(le.Uint16(packet[8:])), int(le.Uint16(packet[10:]))
	n := int(le.Uint16(packet[12:]))
	mode := packet[14]
	p := packet[header:]
	if !dimensions(w, h) || mode > modeChanges || (mode >= modeSolid && n != 0) {
		return nil, fmt.Errorf("pyr: invalid frame")
	}
	blocks := d.blocks
	if seq == 0 {
		blocks = nil
	} else if seq != d.next || w != d.w || h != d.h {
		return nil, fmt.Errorf("pyr: frame out of sequence")
	}
	if len(blocks)+n > maxRules {
		return nil, fmt.Errorf("pyr: too many rules")
	}
	for range n {
		if len(p) == 0 {
			return nil, fmt.Errorf("pyr: missing definition")
		}
		l := int(p[0])
		size := definitionSize(l)
		if l < 1 || l > levels || len(p) < size {
			return nil, fmt.Errorf("pyr: invalid definition")
		}
		b := block{level: l}
		if l == 1 {
			b.px[0], b.px[1] = pixel(p[1:]), pixel(p[4:])
		} else {
			half := 1 << (l - 1)
			for i := range 2 {
				id := int(le.Uint16(p[1+2*i:]))
				if id >= len(blocks) || blocks[id].level != l-1 {
					return nil, fmt.Errorf("pyr: invalid child")
				}
				copy(b.px[i*half:], blocks[id].px[:half])
			}
		}
		blocks = append(blocks, b)
		p = p[size:]
	}
	if (mode == modeRaw && len(p) != 3*w*h) || (mode == modeBlocks && len(p) < (w*h+63)/64) ||
		(mode == modeSolid && len(p) != 3) || (mode == modeChanges && (seq == 0 || len(p) < 4 || len(p) > maxChangesBytes)) {
		return nil, fmt.Errorf("pyr: invalid payload length")
	}
	im := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
	switch mode {
	case modeSolid:
		for i := range im.Y {
			im.Y[i], im.Cb[i], im.Cr[i] = p[0], p[1], p[2]
		}
	case modeChanges:
		copyFrame(im, d.prev)
		next := 0
		for len(p) > 0 {
			skip, n := binary.Uvarint(p)
			if n <= 0 || len(p)-n < 3 || skip >= uint64(w*h-next) {
				return nil, fmt.Errorf("pyr: invalid changed pixel")
			}
			i := next + int(skip)
			im.Y[i], im.Cb[i], im.Cr[i] = p[n], p[n+1], p[n+2]
			next = i + 1
			p = p[n+3:]
		}
	case modeRaw:
		copy(im.Y, p[:w*h])
		copy(im.Cb, p[w*h:2*w*h])
		copy(im.Cr, p[2*w*h:])
	case modeBlocks:
		for y := 0; y < h; y += 8 {
			for x := 0; x < w; x += 8 {
				var err error
				p, err = decodeTile(im, x, y, blocks, p)
				if err != nil {
					return nil, err
				}
			}
		}
		if len(p) != 0 {
			return nil, fmt.Errorf("pyr: trailing payload")
		}
	}
	d.w, d.h, d.next, d.blocks = w, h, seq+1, blocks
	d.prev = im
	return im, nil
}

func decodeTile(im *image.YCbCr, x, y int, blocks []block, p []byte) ([]byte, error) {
	w, h := im.Rect.Dx(), im.Rect.Dy()
	pos := 0
	inside := func(i int) bool { return x+order[i].x < w && y+order[i].y < h }
	put := func(v uint32) {
		i := (y+order[pos].y)*w + x + order[pos].x
		im.Y[i], im.Cb[i], im.Cr[i] = byte(v>>16), byte(v>>8), byte(v)
		pos++
	}
	for pos < 64 {
		if !inside(pos) {
			pos++
			continue
		}
		if len(p) == 0 {
			return nil, fmt.Errorf("pyr: short tile")
		}
		tag := int(p[0])
		p = p[1:]
		if tag < 128 {
			count := tag + 1
			if count > 64 || len(p) < 3*count {
				return nil, fmt.Errorf("pyr: invalid literal run")
			}
			for range count {
				for pos < 64 && !inside(pos) {
					pos++
				}
				if pos == 64 {
					return nil, fmt.Errorf("pyr: run outside tile")
				}
				put(pixel(p))
				p = p[3:]
			}
		} else {
			if len(p) == 0 {
				return nil, fmt.Errorf("pyr: truncated reference")
			}
			id := (tag&127)<<8 | int(p[0])
			p = p[1:]
			if id >= len(blocks) {
				return nil, fmt.Errorf("pyr: unknown reference")
			}
			b := &blocks[id]
			n := 1 << b.level
			if pos%n != 0 || !inside(pos+n-1) {
				return nil, fmt.Errorf("pyr: misplaced reference")
			}
			for _, v := range b.px[:n] {
				put(v)
			}
		}
	}
	return p, nil
}
