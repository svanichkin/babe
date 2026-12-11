package babe

import (
	"encoding/binary"
)

// A plain block picture (no split, corners, gradients, dithering;
// lossy) decoded as libjpeg-turbo does: each channel into a plane of its
// own (whole rows of a block written at once), the chroma blurred there,
// then the conversion to RGBA in one NEON/SSE2 pass (ycc2rgba). Before, each
// channel was written into the RGBA picture a byte in four, the chroma blur
// took it out and back, and the conversion walked the picture once more.

// channelStreams are a block channel segment's streams (the layout
// decodeChannelToPix reads).
type channelStreams struct {
	blockCount         int
	size, typ, pattern bitReader
	fg, bg             deltaStream
	kinds              []byte // the luma's block sizes by 4x4 cell (block_rhomb.go), nil: not kept
	kw                 int    // kinds' row
}

// mark records the s x s block at (x, y) in cs.kinds: by 4x4 cell its size
// (8 for 8 and more, 4, 2 for smaller).
func (cs *channelStreams) mark(x, y, s int) {
	if cs.kinds == nil {
		return
	}
	if s < 4 {
		cs.kinds[(y/4)*cs.kw+x/4] = 2
		return
	}
	v := byte(min(8, s))
	for cy := y / 4; cy < (y+s+3)/4; cy++ {
		for cx := x / 4; cx < min(cs.kw, (x+s+3)/4); cx++ {
			if i := cy*cs.kw + cx; i < len(cs.kinds) {
				cs.kinds[i] = v
			}
		}
	}
}

// parseChannel reads the streams of a block channel's segment (checked by
// validatePayloadExt: its lengths and counts fit).
func parseChannel(data []byte, ext bool) channelStreams {
	var cs channelStreams
	pos := 0
	u32 := func() int {
		v := int(binary.BigEndian.Uint32(data[pos:]))
		pos += 4
		return v
	}
	slice := func() []byte {
		n := u32()
		s := data[pos : pos+n]
		pos += n
		return s
	}
	cs.blockCount = u32()
	cs.size, cs.typ, cs.pattern = newBitReader(slice()), newBitReader(slice()), newBitReader(slice())
	fg, bg := slice(), slice()
	if ext && len(fg) == 0 {
		return cs // the values given apart (the chat mode): set by the caller
	}
	cs.fg, cs.bg = newDeltaStream(fg, cs.blockCount), newDeltaStream(bg, len(bg))
	return cs
}

// left is the number of bits br has still to read.
func (br *bitReader) left() int { return (len(br.data)-br.idx)*8 - int(br.bit) }

// nibMask expands a row of four mask bits (the first pixel the most
// significant) into four bytes (the first pixel the lowest), 0xff where set:
// a row of a block drawn as fg&m | bg&^m in one word, as JPEG's decoders
// take several bits a table look-up.
var nibMask = func() (t [16]uint32) {
	for n := range t {
		for i := range 4 {
			if n>>(3-i)&1 != 0 {
				t[n] |= 0xff << (8 * i)
			}
		}
	}
	return t
}()

// planeBlock fills or draws (its pattern from cs) the s x s block at (x, y)
// of plane (w a row), its type bit read from cs (the streams' lengths
// checked before: validatePayloadExt).
func (cs *channelStreams) planeBlock(plane []byte, w, x, y, s int) {
	t := cs.typ.readBitFast()
	cs.mark(x, y, s)
	fg := cs.fg.nextFast()
	o := y*w + x
	if !t {
		switch s {
		case 8:
			v := uint64(fg) * 0x0101010101010101
			for r := range 8 {
				binary.LittleEndian.PutUint64(plane[o+r*w:], v)
			}
		case 4:
			v := uint32(fg) * 0x01010101
			for r := range 4 {
				binary.LittleEndian.PutUint32(plane[o+r*w:], v)
			}
		case 2:
			v := uint16(fg) * 0x0101
			binary.LittleEndian.PutUint16(plane[o:], v)
			binary.LittleEndian.PutUint16(plane[o+w:], v)
		default:
			for r := 0; r < s; r++ {
				row := plane[o+r*w : o+r*w+s]
				for i := range row {
					row[i] = fg
				}
			}
		}
		return
	}
	bg := cs.bg.nextFast()
	fg4, bg4 := uint32(fg)*0x01010101, uint32(bg)*0x01010101
	row4 := func(dst []byte, nib uint32) {
		m := nibMask[nib]
		binary.LittleEndian.PutUint32(dst, fg4&m|bg4&^m)
	}
	pick := func(bit uint8) byte {
		if bit != 0 {
			return fg
		}
		return bg
	}
	switch {
	case s == 8 && smallBlock == 4 && macroBlock == 8:
		// Four 4x4 quadrants, each 16 bits row by row (readPatternComposite).
		for q := range 4 {
			bits := uint32(cs.pattern.readBitsFast(8))<<8 | uint32(cs.pattern.readBitsFast(8))
			qo := o + (q>>1)*4*w + (q&1)*4
			for r := range 4 {
				row4(plane[qo+r*w:], bits>>(12-4*r)&15)
			}
		}
	case s == 4:
		bits := uint32(cs.pattern.readBitsFast(8))<<8 | uint32(cs.pattern.readBitsFast(8))
		for r := range 4 {
			row4(plane[o+r*w:], bits>>(12-4*r)&15)
		}
	case s == 2:
		b := cs.pattern.readBitsFast(4)
		plane[o], plane[o+1] = pick(b>>3&1), pick(b>>2&1)
		plane[o+w], plane[o+w+1] = pick(b>>1&1), pick(b&1)
	case s == 1:
		plane[o] = pick(cs.pattern.readBitsFast(1))
	default:
		pattern, _ := readPatternComposite(&cs.pattern, s, s)
		shift := s*s - 1
		for r := 0; r < s; r++ {
			row := plane[o+r*w : o+r*w+s]
			for i := range row {
				v := bg
				if pattern>>shift&1 != 0 {
					v = fg
				}
				row[i] = v
				shift--
			}
		}
	}
}

// quadPlane decodes the main area (fullW x fullH) of a channel of 2x2
// macroblocks of single pixels into plane (w a row) as planeBlock would
// block by block, inline: a macroblock whole (solid, or two-tone with four
// mask bits) or four pixels, each a type bit and a value (a set type bit:
// a second value and a mask bit).
func (cs *channelStreams) quadPlane(plane []byte, w, fullW, fullH int) {
	for my := 0; my < fullH; my += 2 {
		row0, row1 := plane[my*w:my*w+fullW], plane[(my+1)*w:(my+1)*w+fullW]
		for mx := 0; mx < fullW; mx += 2 {
			a, b := row0[mx:mx+2:mx+2], row1[mx:mx+2:mx+2]
			if cs.size.readBitFast() {
				t := cs.typ.readBitFast()
				fg := cs.fg.nextFast()
				if !t {
					a[0], a[1], b[0], b[1] = fg, fg, fg, fg
				} else {
					c := [2]byte{cs.bg.nextFast(), fg}
					m := cs.pattern.readBitsFast(4)
					a[0], a[1], b[0], b[1] = c[m>>3&1], c[m>>2&1], c[m>>1&1], c[m&1]
				}
				continue
			}
			var v [4]byte
			for k := range v {
				t := cs.typ.readBitFast()
				fg := cs.fg.nextFast()
				if t {
					bg := cs.bg.nextFast()
					if cs.pattern.readBitsFast(1) == 0 {
						fg = bg
					}
				}
				v[k] = fg
			}
			a[0], a[1], b[0], b[1] = v[0], v[1], v[2], v[3]
		}
	}
}

// decodeChannelToPlane decodes the block channel segment data of a w x h
// picture into plane (w a row), as decodeChannelToPix does into RGBA (the
// lossless 2x2 macroblocks of 1x1 blocks: decodeQuadImage's); merged: the
// payload's flat macroblocks merged (block_merge.go), each merged group
// filled at once.
func decodeChannelToPlane(data []byte, w, h int, plane []byte, merged bool, kinds []byte, chat *chatState) (err error) {
	cs := parseChannel(data, chat != nil)
	lw4, lh4 := (w/smallBlock)*smallBlock, (h/smallBlock)*smallBlock
	l := palLayout{lw4, lh4, (lw4 / macroBlock) * macroBlock, (lh4 / macroBlock) * macroBlock, macroBlock, smallBlock, merged}
	if chat != nil {
		// The chat mode (block_chat.go): the values from the colour part,
		// the blocks and masks kept for the colour.
		if err := chat.chatLuma(&cs, l); err != nil {
			return err
		}
		pat := cs.pattern.data
		defer func() {
			if err == nil {
				chat.cells, err = layoutCells(l, cs.size.data, cs.typ.data, pat, nil)
			}
		}()
	}
	if kinds != nil {
		cs.kinds, cs.kw = kinds, (w+3)/4
		clear(kinds)
	}
	w4, h4 := (w/smallBlock)*smallBlock, (h/smallBlock)*smallBlock
	fullW, fullH := (w4/macroBlock)*macroBlock, (h4/macroBlock)*macroBlock
	gw := fullW / macroBlock
	var lead []int8
	if merged {
		lead, _ = mergeLayout(&cs.size, gw, fullH/macroBlock, nil) // checked by validatePayloadExt
	}
	if macroBlock == 2 { // small blocks of 1
		cs.quadPlane(plane, w, fullW, fullH)
	}
	for my := 0; my < fullH && !(macroBlock == 2 && smallBlock == 1); my += macroBlock {
		for mx := 0; mx < fullW; mx += macroBlock {
			l := 0
			if lead != nil {
				l = int(lead[(my/macroBlock)*gw+mx/macroBlock])
				if l < 0 {
					continue // covered by its group's leader
				}
			}
			if l > 0 {
				{
					// A merged group: its type bit (solid) and one value.
					cs.typ.readBitFast()
					v := cs.fg.nextFast()
					s := l * macroBlock
					cs.mark(mx, my, s)
					for r := my; r < my+s; r++ {
						row := plane[r*w+mx : r*w+mx+s]
						for i := range row {
							row[i] = v
						}
					}
					continue
				}
			}
			if cs.size.readBitFast() {
				cs.planeBlock(plane, w, mx, my, macroBlock)
				continue
			}
			for by := 0; by < macroBlock; by += smallBlock {
				for bx := 0; bx < macroBlock; bx += smallBlock {
					cs.planeBlock(plane, w, mx+bx, my+by, smallBlock)
				}
			}
		}
	}
	for my := 0; my < fullH; my += smallBlock {
		for mx := fullW; mx < w4; mx += smallBlock {
			cs.planeBlock(plane, w, mx, my, smallBlock)
		}
	}
	for my := fullH; my < h4; my += smallBlock {
		for mx := 0; mx < w4; mx += smallBlock {
			cs.planeBlock(plane, w, mx, my, smallBlock)
		}
	}
	return nil
}

// decodePlainPlanes decodes a plain block picture's channel segments
// (cb, cr nil when absent) into d's planes, blurs the chroma (r > 0) and
// converts them into pix (RGBA, stride a row).
func (d *Decoder) decodePlainPlanes(segs [3][]byte, w, h, r int, merged bool, pix []byte, stride int) error {
	for c := range 3 {
		d.planes[c] = grow(d.planes[c], w*h)
	}
	y, cb, cr := d.planes[0], d.planes[1], d.planes[2]
	if (w/smallBlock)*smallBlock != w || (h/smallBlock)*smallBlock != h || segs[1] == nil || segs[2] == nil {
		// Pixels no block covers, and absent chroma: black, grey.
		clear(y)
		for _, p := range [2][]byte{cb, cr} {
			for i := range p {
				p[i] = 128
			}
		}
	}
	var errs [3]error
	keepKinds := macroBlock >= 4 && (!d.blockVideo || d.videoKinds)
	d.kindsOK = keepKinds
	if keepKinds {
		d.blockKinds = grow(d.blockKinds, ((w+3)/4)*((h+3)/4))
	}
	runParallel(3, d.Parallel, func(c int) {
		if segs[c] == nil {
			return
		}
		var kinds []byte
		if c == 0 && keepKinds {
			kinds = d.blockKinds
		}
		var chat *chatState
		if c == 0 {
			chat = d.chat
		}
		if errs[c] = decodeChannelToPlane(segs[c], w, h, d.planes[c], merged, kinds, chat); errs[c] != nil {
			return
		}
		if kinds != nil && !d.blockVideo {
			// The corners' rhombi on the luma, as it is decoded
			// (block_rhomb.go), while the chroma is decoded and blurred.
			d.blockRhombi(d.planes[0], kinds, w, h)
		}
		if c > 0 && r > 0 {
			boxBlurPlane(d.planes[c], w, h, r, false)
		}
	})
	for _, err := range errs {
		if err != nil {
			return err
		}
	}
	if d.chat != nil {
		// The chat mode's colour by the luma's blocks (block_chat.go).
		d.chat.drawChat(cb, cr, w, h, smallBlock == 4 && macroBlock == 8)
	}
	if d.yccWanted {
		d.setYCC(y, cb, cr, w, w, w, h) // DecodeNative: no conversion
		return nil
	}
	parallelRows(d.Parallel, w, h, func(y0, y1 int) {
		for row := y0; row < y1; row++ {
			ycc2rgba(y[row*w:(row+1)*w], cb[row*w:(row+1)*w], cr[row*w:(row+1)*w], pix[row*stride:row*stride+4*w])
		}
	})
	return nil
}
