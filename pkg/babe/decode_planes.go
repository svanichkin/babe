package babe

import (
	"encoding/binary"
	"fmt"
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
	// The palettes (block_palette.go, usePalette): on, the next two-tone
	// block, the masks the indices give (palOK) by two-tone block, the
	// masks drawn, the layout's scratch, the adaptive palette and channel.
	palOn    bool
	palK     int
	palPre   []uint64
	palOK    []bool
	palMasks []uint64
	palW     palWork
	palAP    *AdaptivePalette
	palC     int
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

// parseChannel reads the streams of a block channel's segment data.
func parseChannel(data []byte, ext bool) (channelStreams, error) {
	var cs channelStreams
	pos := 0
	u32 := func(label string) (uint32, error) {
		if len(data)-pos < 4 {
			return 0, fmt.Errorf("decodeChannel: truncated while reading %s", label)
		}
		v := binary.BigEndian.Uint32(data[pos : pos+4])
		pos += 4
		return v, nil
	}
	slice := func(label string) ([]byte, uint32, error) {
		n, err := u32(label + " length")
		if err != nil {
			return nil, 0, err
		}
		if n > uint32(len(data)-pos) {
			return nil, 0, fmt.Errorf("decodeChannel: truncated while reading %s", label)
		}
		s := data[pos : pos+int(n)]
		pos += int(n)
		return s, n, nil
	}
	blockCount, err := u32("blockCount")
	if err != nil {
		return cs, err
	}
	sizeBytes, _, err := slice("sizeStream")
	if err != nil {
		return cs, err
	}
	typeBytes, _, err := slice("typeStream")
	if err != nil {
		return cs, err
	}
	patternBytes, _, err := slice("patternStream")
	if err != nil {
		return cs, err
	}
	fgPacked, fgLen, err := slice("FG packed data")
	if err != nil {
		return cs, err
	}
	if ext && fgLen == 0 {
		// The values given apart (the chat mode): set by the caller.
		cs.blockCount = int(blockCount)
		cs.size, cs.typ, cs.pattern = newBitReader(sizeBytes), newBitReader(typeBytes), newBitReader(patternBytes)
		if _, _, err := slice("BG packed data"); err != nil {
			return cs, err
		}
		return cs, nil
	}
	if blockCount > 0 && fgLen < blockCount {
		return cs, fmt.Errorf("decodeChannel: FG packed data too short")
	}
	if cs.fg, err = newDeltaStream(fgPacked, int(blockCount)); err != nil {
		return cs, err
	}
	bgPacked, bgLen, err := slice("BG packed data")
	if err != nil {
		return cs, err
	}
	if bgLen > blockCount {
		return cs, fmt.Errorf("decodeChannel: BG packed data too long")
	}
	if cs.bg, err = newDeltaStream(bgPacked, int(bgLen)); err != nil {
		return cs, err
	}
	cs.blockCount = int(blockCount)
	cs.size, cs.typ, cs.pattern = newBitReader(sizeBytes), newBitReader(typeBytes), newBitReader(patternBytes)
	return cs, nil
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
// of plane (w a row), its type bit read from cs (the stream's length checked
// before: decodeChannelToPlane).
func (cs *channelStreams) planeBlock(plane []byte, w, x, y, s int) error {
	t := cs.typ.readBitFast()
	cs.mark(x, y, s)
	fg := cs.fg.nextFast()
	o := y*w + x
	if o < 0 || o+(s-1)*w+s > len(plane) {
		return fmt.Errorf("decodeChannel: index out of range")
	}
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
		return nil
	}
	if cs.bg.i >= cs.bg.n {
		return fmt.Errorf("decodeChannel: BG stream truncated")
	}
	bg := cs.bg.nextFast()
	fg4, bg4 := uint32(fg)*0x01010101, uint32(bg)*0x01010101
	if cs.palOn && (s == 2 || s == 4 || s == 8) {
		// By the palettes (block_palette.go): the mask in the stream's
		// order, given by an index or read as ever.
		m, err := cs.palMask(s)
		if err != nil {
			return err
		}
		row := func(dst []byte, nib uint64) {
			mm := nibMask[nib&15]
			binary.LittleEndian.PutUint32(dst, fg4&mm|bg4&^mm)
		}
		switch {
		case s == 2:
			pick := func(bit uint64) byte {
				if bit != 0 {
					return fg
				}
				return bg
			}
			plane[o], plane[o+1] = pick(m>>3&1), pick(m>>2&1)
			plane[o+w], plane[o+w+1] = pick(m>>1&1), pick(m&1)
		case s == 4:
			for r := range 4 {
				row(plane[o+r*w:], m>>(12-4*r))
			}
		case smallBlock == 4 && macroBlock == 8:
			for q := range 4 {
				qo := o + (q>>1)*4*w + (q&1)*4
				sub := m >> (48 - 16*q)
				for r := range 4 {
					row(plane[qo+r*w:], sub>>(12-4*r))
				}
			}
		default:
			for r := range 8 {
				b := m >> (56 - 8*r)
				row(plane[o+r*w:], b>>4)
				row(plane[o+r*w+4:], b)
			}
		}
		return nil
	}
	if cs.pattern.left() < s*s {
		return fmt.Errorf("decodeChannel: pattern stream truncated")
	}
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
		pattern, err := readPatternComposite(&cs.pattern, s, s)
		if err != nil {
			return err
		}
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
	return nil
}

// quadPlane decodes the main area (fullW x fullH) of a channel of 2x2
// macroblocks of single pixels into plane (w a row) as planeBlock would
// block by block, inline: a macroblock whole (solid, or two-tone with four
// mask bits) or four pixels, each a type bit and a value (a set type bit:
// a second value and a mask bit); lead: the merged groups (nil: none). It
// returns the blocks read.
func (cs *channelStreams) quadPlane(plane []byte, w, fullW, fullH, gw int, lead []int8) (int, error) {
	blocks := 0
	for my := 0; my < fullH; my += 2 {
		row0, row1 := plane[my*w:my*w+fullW], plane[(my+1)*w:(my+1)*w+fullW]
		for mx := 0; mx < fullW; mx += 2 {
			if lead != nil {
				if l := int(lead[(my/2)*gw+mx/2]); l < 0 {
					continue // covered by its group's leader
				} else if l > 0 {
					if blocks >= cs.blockCount {
						return 0, fmt.Errorf("unexpected end of blocks in main area")
					}
					// A merged group: its type bit (solid) and one value.
					cs.typ.readBitFast()
					v := cs.fg.nextFast()
					s := 2 * l
					cs.mark(mx, my, s)
					if my+s > fullH || mx+s > fullW {
						return 0, fmt.Errorf("decodeChannel: index out of range")
					}
					for r := my; r < my+s; r++ {
						row := plane[r*w+mx : r*w+mx+s]
						for i := range row {
							row[i] = v
						}
					}
					blocks++
					continue
				}
			}
			a, b := row0[mx:mx+2:mx+2], row1[mx:mx+2:mx+2]
			if cs.size.readBitFast() {
				if blocks >= cs.blockCount {
					return 0, fmt.Errorf("unexpected end of blocks in main area")
				}
				t := cs.typ.readBitFast()
				fg := cs.fg.nextFast()
				if !t {
					a[0], a[1], b[0], b[1] = fg, fg, fg, fg
				} else {
					if cs.bg.i >= cs.bg.n || !cs.palOn && cs.pattern.left() < 4 {
						return 0, fmt.Errorf("decodeChannel: pattern streams truncated")
					}
					c := [2]byte{cs.bg.nextFast(), fg}
					var m uint8
					if cs.palOn {
						// By the palettes (block_palette.go).
						pm, err := cs.palMask(2)
						if err != nil {
							return 0, err
						}
						m = uint8(pm)
					} else {
						m = cs.pattern.readBitsFast(4)
					}
					a[0], a[1], b[0], b[1] = c[m>>3&1], c[m>>2&1], c[m>>1&1], c[m&1]
				}
				blocks++
				continue
			}
			if blocks+4 > cs.blockCount {
				return 0, fmt.Errorf("unexpected end of blocks in macro grid")
			}
			var v [4]byte
			for k := range v {
				t := cs.typ.readBitFast()
				fg := cs.fg.nextFast()
				if t {
					if cs.bg.i >= cs.bg.n || cs.pattern.left() < 1 {
						return 0, fmt.Errorf("decodeChannel: pattern streams truncated")
					}
					bg := cs.bg.nextFast()
					if cs.pattern.readBitsFast(1) == 0 {
						fg = bg
					}
				}
				v[k] = fg
			}
			a[0], a[1], b[0], b[1] = v[0], v[1], v[2], v[3]
			blocks += 4
		}
	}
	return blocks, nil
}

// decodeChannelToPlane decodes the block channel segment data of a w x h
// picture into plane (w a row), as decodeChannelToPix does into RGBA (the
// lossless 2x2 macroblocks of 1x1 blocks: decodeQuadImage's); merged: the
// payload's flat macroblocks merged (block_merge.go), each merged group
// filled at once.
func decodeChannelToPlane(data []byte, w, h int, plane []byte, merged bool, kinds []byte, palette bool, c int, ap *AdaptivePalette, chat *chatState) (err error) {
	cs, err0 := parseChannel(data, chat != nil)
	if err0 != nil {
		return err0
	}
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
				var drawn []uint64
				if cs.palOn {
					drawn = cs.palMasks
				}
				chat.cells, err = layoutCells(l, cs.size.data, cs.typ.data, pat, drawn)
			}
		}()
	}
	if palette {
		if err := cs.usePalette(c, l, ap); err != nil {
			return err
		}
		defer cs.palNote() // learnt from, once drawn
	}
	if kinds != nil {
		cs.kinds, cs.kw = kinds, (w+3)/4
		clear(kinds)
	}
	w4, h4 := (w/smallBlock)*smallBlock, (h/smallBlock)*smallBlock
	fullW, fullH := (w4/macroBlock)*macroBlock, (h4/macroBlock)*macroBlock
	useMacro := macroBlock > smallBlock
	gw := fullW / macroBlock
	var lead []int8
	sizeBits := gw * (fullH / macroBlock)
	if merged {
		if lead, err = mergeLayout(&cs.size, gw, fullH/macroBlock, nil); err != nil {
			return err
		}
		if lead != nil {
			sizeBits = 0
			for _, l := range lead {
				if l == 0 {
					sizeBits++
				}
			}
		}
	}
	// A size bit a macroblock, a type bit a block: checked once, then read
	// without checks.
	if cs.size.left() < sizeBits {
		return fmt.Errorf("decodeChannel: size stream too short")
	}
	if cs.typ.left() < cs.blockCount {
		return fmt.Errorf("decodeChannel: type stream too short")
	}
	blocks := 0
	if macroBlock == 2 && smallBlock == 1 {
		var err error
		if blocks, err = cs.quadPlane(plane, w, fullW, fullH, gw, lead); err != nil {
			return err
		}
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
			if blocks >= cs.blockCount {
				return fmt.Errorf("unexpected end of blocks in main area")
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
					blocks++
					continue
				}
			}
			big := cs.size.readBitFast()
			if useMacro && big {
				if err := cs.planeBlock(plane, w, mx, my, macroBlock); err != nil {
					return err
				}
				blocks++
				continue
			}
			for by := 0; by < macroBlock; by += smallBlock {
				for bx := 0; bx < macroBlock; bx += smallBlock {
					if blocks >= cs.blockCount {
						return fmt.Errorf("unexpected end of blocks in macro grid")
					}
					if err := cs.planeBlock(plane, w, mx+bx, my+by, smallBlock); err != nil {
						return err
					}
					blocks++
				}
			}
		}
	}
	for my := 0; my < fullH; my += smallBlock {
		for mx := fullW; mx < w4; mx += smallBlock {
			if blocks >= cs.blockCount {
				return fmt.Errorf("unexpected end of blocks in right stripe")
			}
			if err := cs.planeBlock(plane, w, mx, my, smallBlock); err != nil {
				return err
			}
			blocks++
		}
	}
	for my := fullH; my < h4; my += smallBlock {
		for mx := 0; mx < w4; mx += smallBlock {
			if blocks >= cs.blockCount {
				return fmt.Errorf("unexpected end of blocks in bottom stripe")
			}
			if err := cs.planeBlock(plane, w, mx, my, smallBlock); err != nil {
				return err
			}
			blocks++
		}
	}
	if blocks != cs.blockCount {
		return fmt.Errorf("block count mismatch: used %d of %d", blocks, cs.blockCount)
	}
	if cs.fg.i != cs.fg.n {
		return fmt.Errorf("color stream mismatch: fg used=%d expected=%d", cs.fg.i, cs.fg.n)
	}
	if cs.bg.i != cs.bg.n {
		return fmt.Errorf("color stream mismatch: bg used=%d expected=%d", cs.bg.i, cs.bg.n)
	}
	return nil
}

// decodePlainPlanes decodes a plain block picture's channel segments
// (cb, cr nil when absent) into d's planes, blurs the chroma (r > 0) and
// converts them into pix (RGBA, stride a row).
func (d *Decoder) decodePlainPlanes(segs [3][]byte, w, h, r int, merged, palette bool, pix []byte, stride int) error {
	var ap *AdaptivePalette
	if palette {
		ap = d.Palette
	}
	if d.GlyphsOnly {
		segs[1], segs[2] = nil, nil // the luma alone, as grey
	}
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
		if errs[c] = decodeChannelToPlane(segs[c], w, h, d.planes[c], merged, kinds, palette, c, ap, chat); errs[c] != nil {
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
