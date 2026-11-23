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
	if !dimensions(w, h) || mode > modeTiles || ((mode == modeSolid || mode == modeChanges) && n != 0) {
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
		(mode == modeSolid && len(p) != 3) || (mode == modeChanges && (seq == 0 || len(p) < 4 || len(p) > maxChangesBytes)) ||
		(mode == modeTiles && (seq == 0 || d.prev == nil || len(p) < 2)) {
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
	case modeTiles:
		copyFrame(im, d.prev)
		tw, th := (w+7)/8, (h+7)/8
		t := 0
		for len(p) > 0 {
			run, k := binary.Uvarint(p)
			if k <= 0 || run >= uint64(tw*th-t) || len(p) == k {
				return nil, fmt.Errorf("pyr: invalid tile run")
			}
			t += int(run)
			kind := p[k]
			p = p[k+1:]
			x, y := (t%tw)*8, (t/tw)*8
			if kind == 0 {
				var err error
				if p, err = decodeTile(im, x, y, blocks, p); err != nil {
					return nil, err
				}
			} else if !copyTile(im, d.prev, x, y, kind) {
				return nil, fmt.Errorf("pyr: invalid tile copy")
			}
			t++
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

// copyTile puts the tile at (x, y) from prev shifted by kind's shift: false
// when the kind is no shift or a source pixel is off the picture.
func copyTile(im, prev *image.YCbCr, x, y int, kind byte) bool {
	dx, dy, ok := copyShift(kind)
	if !ok {
		return false
	}
	w, h := im.Rect.Dx(), im.Rect.Dy()
	for yy := y; yy < min(h, y+8); yy++ {
		sy := yy + dy
		if sy < 0 || sy >= h {
			return false
		}
		for xx := x; xx < min(w, x+8); xx++ {
			sx := xx + dx
			if sx < 0 || sx >= w {
				return false
			}
			i, j := yy*w+xx, sy*w+sx
			im.Y[i], im.Cb[i], im.Cr[i] = prev.Y[j], prev.Cb[j], prev.Cr[j]
		}
	}
	return true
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
