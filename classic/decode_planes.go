package classic

import (
	"encoding/binary"
	"fmt"
)

// A plain classic picture (no -smooth, corners, gradients, dithering;
// lossy) decoded as libjpeg-turbo does: each channel into a plane of its
// own (whole rows of a block written at once), the chroma blurred there,
// then the conversion to RGBA in one NEON/SSE2 pass (ycc2rgba). Before, each
// channel was written into the RGBA picture a byte in four, the chroma blur
// took it out and back, and the conversion walked the picture once more.

// channelStreams are a classic channel segment's streams (the layout
// decodeChannelToPix reads).
type channelStreams struct {
	blockCount         int
	size, typ, pattern bitReader
	fg, bg             deltaStream
}

// parseChannel reads the streams of a classic channel's segment data.
func parseChannel(data []byte) (channelStreams, error) {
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

// planeBlock fills or draws (its pattern from cs) the s x s block at (x, y)
// of plane (w a row), its type bit read from cs.
func (cs *channelStreams) planeBlock(plane []byte, w, x, y, s int) error {
	t, err := cs.typ.readBit()
	if err != nil {
		return err
	}
	fg := cs.fg.nextFast()
	o := y*w + x
	if o < 0 || o+(s-1)*w+s > len(plane) {
		return fmt.Errorf("decodeChannel: index out of range")
	}
	if !t {
		for r := 0; r < s; r++ {
			row := plane[o+r*w : o+r*w+s]
			for i := range row {
				row[i] = fg
			}
		}
		return nil
	}
	if cs.bg.i >= cs.bg.n {
		return fmt.Errorf("decodeChannel: BG stream truncated")
	}
	bg := cs.bg.nextFast()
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
	return nil
}

// decodeChannelToPlane decodes the classic channel segment data of a w x h
// picture into plane (w a row), as decodeChannelToPix does into RGBA (not
// the 2x2 macroblocks of 1x1 blocks: decodeQuadImage's).
func decodeChannelToPlane(data []byte, w, h int, plane []byte) error {
	cs, err := parseChannel(data)
	if err != nil {
		return err
	}
	w4, h4 := (w/smallBlock)*smallBlock, (h/smallBlock)*smallBlock
	fullW, fullH := (w4/macroBlock)*macroBlock, (h4/macroBlock)*macroBlock
	useMacro := macroBlock > smallBlock
	blocks := 0
	for my := 0; my < fullH; my += macroBlock {
		for mx := 0; mx < fullW; mx += macroBlock {
			if blocks >= cs.blockCount {
				return fmt.Errorf("unexpected end of blocks in main area")
			}
			big, err := cs.size.readBit()
			if err != nil {
				return err
			}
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

// decodePlainPlanes decodes a plain classic picture's channel segments
// (cb, cr nil when absent) into d's planes, blurs the chroma (r > 0) and
// converts them into pix (RGBA, stride a row).
func (d *Decoder) decodePlainPlanes(segs [3][]byte, w, h, r int, pix []byte, stride int) error {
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
	runParallel(3, d.Parallel, func(c int) {
		if segs[c] == nil {
			return
		}
		if errs[c] = decodeChannelToPlane(segs[c], w, h, d.planes[c]); errs[c] != nil {
			return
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
