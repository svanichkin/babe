package babe

// A block payload channel's layout (its size and type streams) walked
// block by block: the chat mode (block_chat.go) and the cell list
// (block_cells.go) read it.

// palLayout is what a channel's layout depends on.
type palLayout struct {
	w4, h4, fullW, fullH, macro, small int
	merged                             bool
}

// lblock is a block of a channel's layout: corner, side, two-tone.
type lblock struct {
	x, y, side int32
	two        bool
}

// walkLayout lists a channel's blocks in the stream's order from its size
// and type streams: the coder's own, or checked (validatePayloadExt), so
// they hold every block.
func walkLayout(l palLayout, sizes, types []byte, out []lblock) []lblock {
	out = out[:0]
	sizeR, typeR := newBitReader(sizes), newBitReader(types)
	gw := l.fullW / l.macro
	var lead []int8
	if l.merged {
		lead, _ = mergeLayout(&sizeR, gw, (l.fullH / l.macro), nil)
	}
	one := func(x, y, s int) {
		t, _ := typeR.readBit()
		out = append(out, lblock{int32(x), int32(y), int32(s), t})
	}
	for my := 0; my < l.fullH; my += l.macro {
		for mx := 0; mx < l.fullW; mx += l.macro {
			if lead != nil {
				if g := lead[(my/l.macro)*gw+mx/l.macro]; g != 0 {
					if g > 0 {
						one(mx, my, int(g)*l.macro)
					}
					continue
				}
			}
			if big, _ := sizeR.readBit(); l.macro > l.small && big {
				one(mx, my, l.macro)
				continue
			}
			for by := 0; by < l.macro; by += l.small {
				for bx := 0; bx < l.macro; bx += l.small {
					one(mx+bx, my+by, l.small)
				}
			}
		}
	}
	for my := 0; my < l.fullH; my += l.small {
		for mx := l.fullW; mx < l.w4; mx += l.small {
			one(mx, my, l.small)
		}
	}
	for my := l.fullH; my < l.h4; my += l.small {
		for mx := 0; mx < l.w4; mx += l.small {
			one(mx, my, l.small)
		}
	}
	return out
}

// readBitsN reads n bits (at most 64) as they were written (a stream
// holding them).
func readBitsN(br *bitReader, n int) uint64 {
	var m uint64
	for n > 0 {
		k := min(8, n)
		v, _ := br.readBits(uint8(k))
		m = m<<k | uint64(v)
		n -= k
	}
	return m
}

// palCarry is block video's models carried from picture to picture (anew
// at keyframes and resyncs on both sides): each channel's macroblock sizes
// and block types coded bit by bit, each bit's model chosen by the
// palRestOrder bits before it, the stream's method methodCtxBits when that
// is smaller than a still picture's (container.go).
type palCarry struct {
	meta [3][2]metaCarry // each channel's sizes and types streams' models
}

// metaCarry is a sizes or types stream's models carried.
type metaCarry struct {
	m   [1 << palRestOrder]bitModel
	set bool
}

func (c *metaCarry) ready() {
	if !c.set {
		resetBitModels(c.m[:])
		c.set = true
	}
}

const palRestOrder = 8

// encodeRestBits codes rest's bits by the models (updated).
func encodeRestBits(rest []byte, models *[1 << palRestOrder]bitModel) []byte {
	e := newCtxEncoder(make([]byte, 0, len(rest)/2+8))
	var h uint32
	for _, b := range rest {
		for i := 7; i >= 0; i-- {
			bit := uint32(b>>i) & 1
			e.encode(&models[h], bit)
			h = (h<<1 | bit) & (1<<palRestOrder - 1)
		}
	}
	return e.finishShort()
}

func decodeRestBits(dst, src []byte, models *[1 << palRestOrder]bitModel) error {
	d := newCtxDecoder(src)
	var h uint32
	for j := range dst {
		var b byte
		for range 8 {
			bit := d.decode(&models[h])
			b = b<<1 | byte(bit)
			h = (h<<1 | bit) & (1<<palRestOrder - 1)
		}
		dst[j] = b
	}
	return d.err()
}
