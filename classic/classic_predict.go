package classic

import (
	"encoding/binary"
	"fmt"
)

// Predicted values of the classic payload (channel mask flag 16,
// Encoder.ClassicPredict, -cpred, experimental). The first value of each
// block is stored as its difference (encodeDelta8) from the JPEG-LS median
// of the pixels left of, above and above-left of the block's top-left
// corner, as decoded; the second value of a two-tone block as its
// difference from the block's first. Without the flag both are differences
// from the stream's value before (the block before, in the stream's order).
//
// The blocks' layout comes from the size and type streams alone, so the
// encoder writes the payload as ever and then rewrites the two value
// streams of each channel in one pass over the blocks (drawing them, for
// the medians of the next), and the decoder undoes that pass before its
// usual decoding. Measured on Kodak, GB82 and GB82-SC at q10-70 (the value
// streams are 35-90% of the files): -1.7% to -21% of the files (median of
// the edges' means instead of the corner pixels: better by about 1% on
// photos at q30-70, worse at q10 and on screens; the second value as a
// difference from the stream's before: better on screens at q10-50 only).
const channelFlagPredict = 1 << 4

// predictPayload rewrites the value streams of a raw classic payload: to
// predicted differences (forward, setting the flag) or back to the plain
// ones (clearing it). The channels go in parallel when parallel is set.
func predictPayload(raw []byte, forward, parallel bool) ([]byte, error) {
	h, err := parsePayloadHeader(raw)
	if err != nil {
		return nil, err
	}
	if has := raw[9]&channelFlagPredict != 0; has == forward {
		return nil, fmt.Errorf("classic: predicted values flag %v already", has)
	}
	// The pattern layouts read by readPatternComposite follow the globals.
	smallBlock, macroBlock = h.small, h.macro
	type chanStreams struct {
		blocks int
		st     [5][]byte
		fg, bg []byte
		err    error
	}
	chans := make([]chanStreams, h.channels)
	r := payloadReader{data: raw, pos: payloadHeaderSize}
	for c := range chans {
		if chans[c].blocks, err = r.u32(); err != nil {
			return nil, err
		}
		for s := range chans[c].st {
			n, err := r.u32()
			if err != nil {
				return nil, err
			}
			if n < 0 || n > len(raw)-r.pos {
				return nil, fmt.Errorf("classic: truncated stream")
			}
			chans[c].st[s] = raw[r.pos : r.pos+n]
			r.pos += n
		}
	}
	if r.pos != len(raw) {
		return nil, fmt.Errorf("classic: trailing payload")
	}
	runParallel(len(chans), parallel, func(c int) {
		ch := &chans[c]
		ch.fg, ch.bg, ch.err = predictChannel(&h, ch.blocks, ch.st[0], ch.st[1], ch.st[2], ch.st[3], ch.st[4], forward)
	})
	out := make([]byte, 0, len(raw))
	out = append(out, raw[:payloadHeaderSize]...)
	out[9] ^= channelFlagPredict
	for _, ch := range chans {
		if ch.err != nil {
			return nil, ch.err
		}
		out = binary.BigEndian.AppendUint32(out, uint32(ch.blocks))
		for _, b := range [5][]byte{ch.st[0], ch.st[1], ch.st[2], ch.fg, ch.bg} {
			out = binary.BigEndian.AppendUint32(out, uint32(len(b)))
			out = append(out, b...)
		}
	}
	return out, nil
}

// predictor walks one channel's blocks, rewriting their values and drawing
// them into plane (for the medians of the next).
type predictor struct {
	w            int
	plane        []byte
	typeR, patR  bitReader
	fgIn, bgIn   []byte
	fgOut, bgOut []byte
	fi, bi       int
	prevF, prevB byte // the plain streams' values before
	forward      bool
}

// pred is the median of the decoded pixels at the corner (x, y).
func (p *predictor) pred(x, y int) byte {
	w, pl := p.w, p.plane
	switch {
	case x > 0 && y > 0:
		o := y*w + x
		return byte(medianPredict(int(pl[o-1]), int(pl[o-w]), int(pl[o-w-1])))
	case x > 0:
		return pl[y*w+x-1]
	case y > 0:
		return pl[(y-1)*w+x]
	}
	return 128
}

// first rewrites the next first value against pred and returns it.
func (p *predictor) first(pred byte) (byte, error) {
	i := p.fi
	if i >= len(p.fgIn) {
		return 0, fmt.Errorf("classic: more blocks than first values")
	}
	var f byte
	if p.forward {
		f = p.fgIn[i]
		if i > 0 {
			f = decodeDelta8(p.prevF, int8(f))
		}
		p.fgOut[i] = byte(encodeDelta8(pred, f))
	} else {
		f = decodeDelta8(pred, int8(p.fgIn[i]))
		p.fgOut[i] = f
		if i > 0 {
			p.fgOut[i] = byte(encodeDelta8(p.prevF, f))
		}
	}
	p.prevF = f
	p.fi++
	return f, nil
}

// block rewrites and draws the block of side bs at (x, y).
func (p *predictor) block(x, y, bs int) error {
	pat, err := p.typeR.readBit()
	if err != nil {
		return err
	}
	f, err := p.first(p.pred(x, y))
	if err != nil {
		return err
	}
	w := p.w
	if !pat {
		for j := 0; j < bs; j++ {
			row := p.plane[(y+j)*w+x : (y+j)*w+x+bs]
			for i := range row {
				row[i] = f
			}
		}
		return nil
	}
	i := p.bi
	if i >= len(p.bgIn) {
		return fmt.Errorf("classic: more two-tone blocks than second values")
	}
	var g byte
	if p.forward {
		g = p.bgIn[i]
		if i > 0 {
			g = decodeDelta8(p.prevB, int8(g))
		}
		p.bgOut[i] = byte(encodeDelta8(f, g))
	} else {
		g = decodeDelta8(f, int8(p.bgIn[i]))
		p.bgOut[i] = g
		if i > 0 {
			p.bgOut[i] = byte(encodeDelta8(p.prevB, g))
		}
	}
	p.prevB = g
	p.bi++
	var mask uint64
	if bs > 1 {
		if mask, err = readPatternComposite(&p.patR, bs, bs); err != nil {
			return err
		}
	}
	n := bs * bs
	for j := 0; j < bs; j++ {
		row := p.plane[(y+j)*w+x : (y+j)*w+x+bs]
		for i := range row {
			v := g
			if mask>>(n-1-(j*bs+i))&1 != 0 {
				v = f
			}
			row[i] = v
		}
	}
	return nil
}

// pixel rewrites and draws a 1x1 block (never two-tone) at (x, y).
func (p *predictor) pixel(x, y int) error {
	if _, err := p.typeR.readBit(); err != nil {
		return err
	}
	f, err := p.first(p.pred(x, y))
	p.plane[y*p.w+x] = f
	return err
}

// predictChannel walks one channel's blocks as the decoder does and
// rewrites its first (fgIn) and second (bgIn) value streams.
func predictChannel(h *payloadHeader, blocks int, sizeB, typeB, patB, fgIn, bgIn []byte, forward bool) (fgOut, bgOut []byte, err error) {
	if len(fgIn) != blocks || len(bgIn) > blocks {
		return nil, nil, fmt.Errorf("classic: value streams of %d and %d for %d blocks", len(fgIn), len(bgIn), blocks)
	}
	p := &predictor{w: h.w, plane: make([]byte, h.w*h.h), typeR: newBitReader(typeB), patR: newBitReader(patB),
		fgIn: fgIn, bgIn: bgIn, fgOut: make([]byte, len(fgIn)), bgOut: make([]byte, len(bgIn)), forward: forward}
	sizeR := newBitReader(sizeB)
	// small blocks of side s: pixels by the short path.
	small := func(x, y, s int) error {
		if s == 1 {
			return p.pixel(x, y)
		}
		return p.block(x, y, s)
	}
	useMacro := h.macro > h.small
	for my := 0; my < h.fullH; my += h.macro {
		for mx := 0; mx < h.fullW; mx += h.macro {
			big, err := sizeR.readBit()
			if err != nil {
				return nil, nil, err
			}
			if useMacro && big {
				if err := p.block(mx, my, h.macro); err != nil {
					return nil, nil, err
				}
				continue
			}
			for by := 0; by < h.macro; by += h.small {
				for bx := 0; bx < h.macro; bx += h.small {
					if err := small(mx+bx, my+by, h.small); err != nil {
						return nil, nil, err
					}
				}
			}
		}
	}
	for my := 0; my < h.fullH; my += h.small {
		for mx := h.fullW; mx < h.w4; mx += h.small {
			if err := small(mx, my, h.small); err != nil {
				return nil, nil, err
			}
		}
	}
	for my := h.fullH; my < h.h4; my += h.small {
		for mx := 0; mx < h.w4; mx += h.small {
			if err := small(mx, my, h.small); err != nil {
				return nil, nil, err
			}
		}
	}
	if p.fi != len(fgIn) || p.bi != len(bgIn) {
		return nil, nil, fmt.Errorf("classic: %d of %d first and %d of %d second values used", p.fi, len(fgIn), p.bi, len(bgIn))
	}
	return p.fgOut, p.bgOut, nil
}

// medianPredict is the JPEG-LS (LOCO-I) median of left a, top b and
// top-left c.
func medianPredict(a, b, c int) int {
	return max(min(a, b), min(max(a, b), a+b-c))
}
