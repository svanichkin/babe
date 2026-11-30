package babe

import (
	"encoding/binary"
	"fmt"
	"image"
	"math/bits"
)

// The chat mode of block video (BlockVideoEncoder.Chat; the user's idea,
// 2026-11-22): a block is a shape and two colours, as text's cells. A
// picture of the video (a keyframe, an atlas) is coded as luma's layout,
// types and masks alone (the block payload without its values); each
// block's colours, one for a solid block, two for a two-tone one (the
// pixels under its mask, the others), each (Y, Cb, Cr), go in the colour
// part, which the decoder reads before it draws: the luma by their Y, the
// colour by their Cb and Cr over the luma's masks. The colour then needs
// neither its own layout, types and masks nor a blur, and its edges are
// the luma's.
//
// A colour: Y quantized by the picture's luma step, Cb and Cr by 8 (as
// text's palette, 5 bits each). Each colour in the blocks' order (a
// block's first, then its second) is coded by adaptive binary models: as
// the one before (a bit), else in the colour palette (a bit; then its
// index, of the palette's width), else as it is (Y 8 bits, Cb and Cr 5).
// The colour palette is a kind of the adaptive palette (pkColour): learnt
// from the colours of the frames taken, its size by gain; without one,
// only "as the one before" and "as it is".
//
// The colour part: the luma's step (a byte), a uvarint of the coded
// length, the coded colours.

// chatColour is a colour of the chat mode: Y (as drawn), Cb and Cr's 5-bit
// codes.
type chatColour struct{ y, cb, cr byte }

func (c chatColour) key(step byte) pkey {
	return pkey{uint64(step)<<24 | uint64(c.y)<<16 | uint64(c.cb)<<8 | uint64(c.cr)}
}

func chatC5(v int) byte   { return byte(min(31, (v+4)>>3)) }
func chatC8(c5 byte) byte { return c5 << 3 } // 128 stays 128: grey stays grey

// layoutCells lists a channel's blocks in the stream's order with their
// masks (in the stream's order; 0: solid): from its pattern stream as
// written (pattern), or from the masks drawn by two-tone ordinal (drawn).
func layoutCells(l palLayout, sizes, types, pattern []byte, drawn []uint64) ([]CellAt, error) {
	blocks, err := walkLayout(l, sizes, types, nil)
	if err != nil {
		return nil, err
	}
	out := make([]CellAt, len(blocks))
	pr := newBitReader(pattern)
	k := 0
	for i, b := range blocks {
		out[i] = CellAt{int(b.x), int(b.y), int(b.side), 0}
		if !b.two {
			continue
		}
		if drawn != nil {
			if k >= len(drawn) {
				return nil, fmt.Errorf("block: more two-tone blocks than masks drawn")
			}
			out[i].Mask = drawn[k]
			k++
			continue
		}
		if out[i].Mask, err = readBitsN(&pr, int(b.side*b.side)); err != nil {
			return nil, err
		}
	}
	return out, nil
}

// cellRaster is a cell's mask raster (an 8x8 mask of 4x4 quarters
// reordered).
func cellRaster(c CellAt, quartered bool) uint64 {
	if c.Side == 8 && quartered {
		return quartersRaster(c.Mask)
	}
	return c.Mask
}

// cellHas is whether the cell's mask (raster m) sets pixel (x, y).
func cellHas(c CellAt, m uint64, x, y int) bool {
	return c.Mask != 0 && m>>(c.Side*c.Side-1-((y-c.Y)*c.Side+(x-c.X)))&1 != 0
}

// chatModels are the colours' models.
type chatModels struct {
	near    [2][2]bitModel // as the block above's, as the one left's (by role)
	same    [2]bitModel
	inPal   [2]bitModel
	hi, lo  [256]bitModel
	diff    [2][3]signedModel // a colour's components against the one before of its role (first, second)
	sharedY signedModel       // a shared block's second Y (its Cb, Cr the first's)
	lastHit int
}

// signedModel codes a small signed number: zero, its sign, its size less
// one in unary (up to 15, then 8 bits as they are).
type signedModel struct {
	zero, sign bitModel
	unary      [16]bitModel
}

func newChatModels() *chatModels {
	m := &chatModels{}
	for k := range m.near {
		resetBitModels(m.near[k][:])
	}
	resetBitModels(m.same[:])
	resetBitModels(m.inPal[:])
	resetBitModels(m.hi[:])
	resetBitModels(m.lo[:])
	m.sharedY.zero, m.sharedY.sign = bitModel{prob: 1 << 15}, bitModel{prob: 1 << 15}
	resetBitModels(m.sharedY.unary[:])
	for r := range m.diff {
		for c := range m.diff[r] {
			s := &m.diff[r][c]
			s.zero, s.sign = bitModel{prob: 1 << 15}, bitModel{prob: 1 << 15}
			resetBitModels(s.unary[:])
		}
	}
	return m
}

func (s *signedModel) encode(e *ctxEncoder, v int) {
	e.encode(&s.zero, b2u(v == 0))
	if v == 0 {
		return
	}
	e.encode(&s.sign, b2u(v < 0))
	a := absInt(v) - 1
	for i := 0; i < 16; i++ {
		if i == 15 {
			e.encodeDirect(uint32(a-15), 8)
			return
		}
		e.encode(&s.unary[i], b2u(a == i))
		if a == i {
			return
		}
	}
}

// cost is what encode(v) costs, in 1/256 bits.
func (s *signedModel) cost(v int) int {
	c := bitCost(&s.zero, b2u(v == 0))
	if v == 0 {
		return c
	}
	c += bitCost(&s.sign, b2u(v < 0))
	a := absInt(v) - 1
	for i := 0; i < 15; i++ {
		c += bitCost(&s.unary[i], b2u(a == i))
		if a == i {
			return c
		}
	}
	return c + 8*256
}

func (s *signedModel) decode(d *ctxDecoder) int {
	if d.decode(&s.zero) == 1 {
		return 0
	}
	neg := d.decode(&s.sign) == 1
	a := 15
	for i := 0; i < 15; i++ {
		if d.decode(&s.unary[i]) == 1 {
			a = i
			break
		}
	}
	if a == 15 {
		a = 15 + int(d.decodeDirect(8))
	}
	if neg {
		return -(a + 1)
	}
	return a + 1
}

// BlockChatShared: a two-tone block of the chat mode with a side up to
// this has one Cb, Cr for its two tones (the whole block's), its second
// colour only a Y (0: none).
var BlockChatShared = 4

// chatRoles are the colours' roles of blocks (side, two-tone): 0 a
// block's first, 1 its second, 2 a shared block's second.
func chatRoles(n int, block func(int) (int, bool)) []byte {
	var roles []byte
	for i := 0; i < n; i++ {
		side, two := block(i)
		roles = append(roles, 0)
		if two {
			roles = append(roles, 1+byte(b2u(side <= BlockChatShared)))
		}
	}
	return roles
}

// chatBlock is a block of a chat picture: its corner, side, two-tone.
type chatBlock struct {
	x, y, s int
	two     bool
}

// chatNear is, for each colour of blocks (in order; a two-tone block's
// two), the colour of the block above it and of the block left of it (of
// the same role; a solid one's only) as the index of an earlier colour, -1
// none: both sides from the layout alone. A map of 2 x 2 cells holds each
// block's index as it is passed.
func chatNear(blocks []chatBlock) (above, left []int32) {
	const g = 2
	mx, my := 0, 0
	for _, b := range blocks {
		mx, my = max(mx, b.x+b.s), max(my, b.y+b.s)
	}
	gw, gh := (mx+g-1)/g, (my+g-1)/g
	owner := make([]int32, gw*gh)
	for i := range owner {
		owner[i] = -1
	}
	first := make([]int32, len(blocks))
	n := int32(0)
	for i, b := range blocks {
		first[i] = n
		n++
		if b.two {
			n++
		}
	}
	above, left = make([]int32, n), make([]int32, n)
	at := func(x, y, role int) int32 {
		if x < 0 || y < 0 {
			return -1
		}
		o := owner[(y/g)*gw+x/g]
		if o < 0 {
			return -1
		}
		if blocks[o].two {
			return first[o] + int32(role)
		}
		return first[o]
	}
	for i, b := range blocks {
		for r := 0; r < 1+b2i(b.two); r++ {
			k := first[i] + int32(r)
			above[k], left[k] = at(b.x, b.y-1, r), at(b.x-1, b.y, r)
		}
		for y := b.y / g; y < (b.y+b.s+g-1)/g; y++ {
			for x := b.x / g; x < (b.x+b.s+g-1)/g; x++ {
				owner[y*gw+x] = int32(i)
			}
		}
	}
	return above, left
}

// chatIn is whether c is among cs.
func chatIn(cs []chatColour, c chatColour) bool {
	for _, x := range cs {
		if x == c {
			return true
		}
	}
	return false
}

// chatWidth is a palette's index width.
func chatWidth(t *palTab) int {
	if t == nil || len(t.keys) < 2 {
		return 0
	}
	return bits.Len(uint(len(t.keys) - 1))
}

// encodeChatColours codes the colours (cols) of a picture by the palette t
// (nil: none).
// m: the models (carried from picture to picture by video; nil: new);
// above, left: each colour's neighbours' (chatNear).
func encodeChatColours(cols []chatColour, roles []byte, step byte, t *palTab, m *chatModels, above, left []int32) []byte {
	e := newCtxEncoder(make([]byte, 0, len(cols)))
	if m == nil {
		m = newChatModels()
	}
	w := chatWidth(t)
	prev := [2]chatColour{{128, 16, 16}, {128, 16, 16}}
	st := max(1, int(step))
	for i, c := range cols {
		r := roles[i]
		if r == 2 {
			// A shared block's second: its Y alone, against the block
			// above's second (else the last second's).
			pr := prev[1]
			if above[i] >= 0 {
				pr = cols[above[i]]
			}
			prev[1] = c
			statKind(statChatY)
			m.sharedY.encode(e, (int(c.y)-int(pr.y))/st)
			continue
		}
		prevOf := prev[r]
		prev[r] = c
		s := i > 0 && c == cols[i-1]
		if i > 0 {
			statKind(statChatSame)
			e.encode(&m.same[b2u(i > 1 && cols[i-1] == cols[i-2])], b2u(s))
		}
		if s {
			continue
		}
		// As the block above's or the one left's (each when there and not
		// one tried already).
		hit := false
		var tried [3]chatColour
		nt := 0
		if i > 0 {
			tried[0], nt = cols[i-1], 1
		}
		for k, j := range [2]int32{above[i], left[i]} {
			if j < 0 || chatIn(tried[:nt], cols[j]) {
				continue
			}
			hit = c == cols[j]
			statKind(statChatNear)
			e.encode(&m.near[k][r], b2u(hit))
			if hit {
				break
			}
			tried[nt], nt = cols[j], nt+1
		}
		if hit {
			continue
		}
		if above[i] >= 0 {
			prevOf = cols[above[i]] // the difference from the block above's
		}
		if t != nil && len(t.keys) > 0 {
			idx, ok := t.idx[c.key(step)]
			if dy := int(c.y) - int(prevOf.y); ok && dy%st == 0 {
				// In the palette: its index or the differences, whichever
				// costs less by the models now (the decoder reads either).
				pc := bitCost(&m.inPal[m.lastHit], 1) + treeCost(&m.hi, idx>>8, max(0, w-8)) + treeCost(&m.lo, idx&255, min(w, 8))
				dc := bitCost(&m.inPal[m.lastHit], 0) + m.diff[r][0].cost(dy/st) +
					m.diff[r][1].cost(int(c.cb)-int(prevOf.cb)) + m.diff[r][2].cost(int(c.cr)-int(prevOf.cr))
				ok = pc <= dc
			}
			statKind(statChatPal)
			e.encode(&m.inPal[m.lastHit], b2u(ok))
			m.lastHit = int(b2u(ok))
			if ok {
				encodeTree(e, &m.hi, idx>>8, max(0, w-8))
				encodeTree(e, &m.lo, idx&255, min(w, 8))
				continue
			}
		}
		statKind(statChatY)
		m.diff[r][0].encode(e, (int(c.y)-int(prevOf.y))/st)
		statKind(statChatC)
		m.diff[r][1].encode(e, int(c.cb)-int(prevOf.cb))
		m.diff[r][2].encode(e, int(c.cr)-int(prevOf.cr))
	}
	statKind(statOther)
	return e.finishShort()
}

// decodeChatColours decodes n colours coded by encodeChatColours.
func decodeChatColours(src []byte, roles []byte, step byte, t *palTab, m *chatModels, above, left []int32) ([]chatColour, error) {
	d := newCtxDecoder(src)
	if m == nil {
		m = newChatModels()
	}
	w := chatWidth(t)
	n := len(roles)
	cols := make([]chatColour, n)
	prev := [2]chatColour{{128, 16, 16}, {128, 16, 16}}
	st := max(1, int(step))
	for i := range cols {
		r := roles[i]
		if r == 2 {
			if i == 0 {
				return nil, fmt.Errorf("block video: a shared colour first")
			}
			pr := prev[1]
			if above[i] >= 0 && above[i] < int32(i) {
				pr = cols[above[i]]
			}
			y := int(pr.y) + m.sharedY.decode(d)*st
			if y < 0 || y > 255 {
				return nil, fmt.Errorf("block video: a bad colour")
			}
			cols[i] = chatColour{byte(y), cols[i-1].cb, cols[i-1].cr}
			prev[1] = cols[i]
			continue
		}
		prevOf := prev[r]
		if i > 0 && d.decode(&m.same[int(b2u(i > 1 && cols[i-1] == cols[i-2]))]) == 1 {
			cols[i] = cols[i-1]
			prev[r] = cols[i]
			continue
		}
		hit := false
		var tried [3]chatColour
		nt := 0
		if i > 0 {
			tried[0], nt = cols[i-1], 1
		}
		for k, j := range [2]int32{above[i], left[i]} {
			if j < 0 || j >= int32(i) || chatIn(tried[:nt], cols[j]) {
				continue
			}
			if d.decode(&m.near[k][r]) == 1 {
				cols[i], hit = cols[j], true
				break
			}
			tried[nt], nt = cols[j], nt+1
		}
		if hit {
			prev[r] = cols[i]
			continue
		}
		if above[i] >= 0 && above[i] < int32(i) {
			prevOf = cols[above[i]]
		}
		if t != nil && len(t.keys) > 0 {
			ok := d.decode(&m.inPal[m.lastHit])
			m.lastHit = int(ok)
			if ok == 1 {
				idx := int(decodeTree(d, &m.hi, max(0, w-8)))<<8 | int(decodeTree(d, &m.lo, min(w, 8)))
				if idx >= len(t.keys) {
					return nil, fmt.Errorf("block video: a colour index out of range")
				}
				k := t.keys[idx][0]
				cols[i] = chatColour{byte(k >> 16), byte(k >> 8), byte(k)}
				prev[r] = cols[i]
				continue
			}
		}
		y := int(prevOf.y) + m.diff[r][0].decode(d)*st
		cb := int(prevOf.cb) + m.diff[r][1].decode(d)
		cr := int(prevOf.cr) + m.diff[r][2].decode(d)
		if y < 0 || y > 255 || cb < 0 || cb > 31 || cr < 0 || cr > 31 {
			return nil, fmt.Errorf("block video: a bad colour")
		}
		cols[i] = chatColour{byte(y), byte(cb), byte(cr)}
		prev[r] = cols[i]
	}
	return cols, d.err()
}

// chatColours are the colours of a picture whose luma's blocks are cells:
// each cell's first (under its mask; a solid cell's only) and second, in
// the cells' order, from img: Y by step, Cb and Cr by 8.
func chatColours(img *image.YCbCr, cells []CellAt, quartered bool, step int) []chatColour {
	w, h := img.Rect.Dx(), img.Rect.Dy()
	var cols []chatColour
	for _, c := range cells {
		var s1, s0 [3]int
		var n1, n0 int
		m := cellRaster(c, quartered)
		for y := c.Y; y < min(h, c.Y+c.Side); y++ {
			for x := c.X; x < min(w, c.X+c.Side); x++ {
				i, yi := img.COffset(x, y), img.YOffset(x, y)
				v := [3]int{int(img.Y[yi]), int(img.Cb[i]), int(img.Cr[i])}
				if cellHas(c, m, x, y) {
					s1[0], s1[1], s1[2], n1 = s1[0]+v[0], s1[1]+v[1], s1[2]+v[2], n1+1
				} else {
					s0[0], s0[1], s0[2], n0 = s0[0]+v[0], s0[1]+v[1], s0[2]+v[2], n0+1
				}
			}
		}
		mean := func(s [3]int, n int) chatColour {
			if n == 0 {
				return chatColour{128, 16, 16}
			}
			// Y a multiple of the step (its differences then exact).
			y := ((s[0]+n/2)/n + step/2) / step * step
			if y > 255 {
				y -= step
			}
			return chatColour{byte(y), chatC5((s[1] + n/2) / n), chatC5((s[2] + n/2) / n)}
		}
		if c.Mask == 0 {
			cols = append(cols, mean(s0, n0))
			continue
		}
		f, b := mean(s1, n1), mean(s0, n0)
		if c.Side <= BlockChatShared {
			// One Cb, Cr for both tones: the whole block's.
			all := mean([3]int{s0[0] + s1[0], s0[1] + s1[1], s0[2] + s1[2]}, n0+n1)
			f.cb, f.cr, b.cb, b.cr = all.cb, all.cr, all.cb, all.cr
		}
		cols = append(cols, f, b)
	}
	return cols
}

// chatState is the chat mode's picture being decoded: its colour part, the
// palette, and what the decoding finds: the cells and their colours.
type chatState struct {
	part   []byte
	ap     *AdaptivePalette
	models *chatModels // the colours' models (the decoder's, carried)
	cells  []CellAt
	cols   []chatColour
}

// chatLuma reads the colour part before the luma is drawn: the colours by
// the layout (sizes, types), and the luma's values (cs.fg, cs.bg) from
// their Y.
func (st *chatState) chatLuma(cs *channelStreams, l palLayout) error {
	if len(st.part) < 1 {
		return fmt.Errorf("block video: no colour part")
	}
	step := st.part[0]
	n, k := binary.Uvarint(st.part[1:])
	if k <= 0 || n > uint64(len(st.part)-1-k) {
		return fmt.Errorf("block video: a bad colour part")
	}
	blocks, err := walkLayout(l, cs.size.data, cs.typ.data, nil)
	if err != nil {
		return err
	}
	roles := chatRoles(len(blocks), func(i int) (int, bool) { return int(blocks[i].side), blocks[i].two })
	var t *palTab
	if st.ap != nil {
		t = &st.ap.tab[0][pkColour]
	}
	cb := make([]chatBlock, len(blocks))
	for i, b := range blocks {
		cb[i] = chatBlock{int(b.x), int(b.y), int(b.side), b.two}
	}
	above, left := chatNear(cb)
	if st.cols, err = decodeChatColours(st.part[1+k:1+k+int(n)], roles, step, t, st.models, above, left); err != nil {
		return err
	}
	var fg, bg []byte
	i := 0
	for _, b := range blocks {
		fg = append(fg, st.cols[i].y)
		i++
		if b.two {
			bg = append(bg, st.cols[i].y)
			i++
		}
	}
	if cs.fg, err = newDeltaStream(palDeltas(fg), len(fg)); err != nil {
		return err
	}
	if cs.bg, err = newDeltaStream(palDeltas(bg), len(bg)); err != nil {
		return err
	}
	if st.ap != nil {
		for _, c := range st.cols {
			st.ap.learn[0][pkColour] = append(st.ap.learn[0][pkColour], c.key(step))
		}
	}
	return nil
}

// palDeltas is a value sequence as its first and differences.
func palDeltas(v []byte) []byte {
	d := make([]byte, len(v))
	for i, b := range v {
		if i == 0 {
			d[i] = b
		} else {
			d[i] = byte(encodeDelta8(v[i-1], b))
		}
	}
	return d
}

// drawChat draws the colours' Cb and Cr into cb, cr over the cells.
func (st *chatState) drawChat(cb, cr []byte, w, h int, quartered bool) {
	k := 0
	for _, c := range st.cells {
		f := st.cols[k]
		b := f
		k++
		if c.Mask != 0 {
			b = st.cols[k]
			k++
		}
		m := cellRaster(c, quartered)
		for y := c.Y; y < min(h, c.Y+c.Side); y++ {
			row := y * w
			for x := c.X; x < min(w, c.X+c.Side); x++ {
				v := b
				if cellHas(c, m, x, y) {
					v = f
				}
				cb[row+x], cr[row+x] = chatC8(v.cb), chatC8(v.cr)
			}
		}
	}
}

// chatColourSpan is the least span of a macroblock's Cb or Cr its blocks are
// laid out by.
const chatColourSpan = 20

// chatLayout puts into the luma's plane what the blocks are laid out by (their
// colours are the picture's own): the luma, but where a macroblock's Cb or Cr
// spans more than its luma (and chatColourSpan), that one's course about the
// luma's mean, stretched, so that an edge of colour alone makes a mask; and
// gives the merging each macroblock's Cb and Cr, so that two colours of one
// luma stay apart (an arm before a wall of its luma was merged with it).
func (e *Encoder) chatLayout(w, h, yStep int) {
	n := macroBlock
	gw, gh := w/n, h/n
	key := grow(e.ch[chY].mKeyBuf, gw*gh)
	for by := range gh {
		for bx := range gw {
			var lo, hi, sum [3]int
			for c, p := range [3][]byte{e.yPlane, e.cbPlane, e.crPlane} {
				lo[c] = 255
				for y := by * n; y < by*n+n; y++ {
					for _, v := range p[y*w+bx*n : y*w+bx*n+n] {
						lo[c], hi[c], sum[c] = min(lo[c], int(v)), max(hi[c], int(v)), sum[c]+int(v)
					}
				}
			}
			a := n * n
			key[by*gw+bx] = int32(chatC5((sum[1]+a/2)/a))<<5 | int32(chatC5((sum[2]+a/2)/a))
			c := 1
			if hi[2]-lo[2] > hi[1]-lo[1] {
				c = 2
			}
			span := hi[c] - lo[c]
			if span < chatColourSpan || span <= hi[0]-lo[0] {
				continue
			}
			// Past the luma's quantization and the least contrast of two tones.
			p := [3][]byte{nil, e.cbPlane, e.crPlane}[c]
			reach := max(96, min(160, 3*yStep))
			mid := min(255-reach/2, max(reach/2, (sum[0]+a/2)/a))
			for y := by * n; y < by*n+n; y++ {
				for x := bx * n; x < bx*n+n; x++ {
					e.yPlane[y*w+x] = byte(mid - reach/2 + (int(p[y*w+x])-lo[c])*reach/span)
				}
			}
		}
	}
	e.ch[chY].mKeyBuf, e.ch[chY].mKey = key, key
}

// encodeChat is a picture of the video in the chat mode: its luma payload
// (no values) and its colour part.
func (v *BlockVideoEncoder) encodeChat(img *image.YCbCr, q int) ([]byte, []byte, error) {
	e := v.Enc
	e.recordLuma, e.chatExt = true, true
	b, err := e.encodeOwn(img, q, true)
	e.recordLuma, e.chatExt = false, false
	if err != nil {
		return nil, nil, err
	}
	if len(b) < 5 || string(b[:4]) != blockMagic {
		return nil, nil, fmt.Errorf("block video: the chat mode needs a block picture")
	}
	quartered := b[4]>>4 == 4 && b[4]&15 == 8
	step := byte(e.ch[chY].quantStep) // the luma's as coded
	cols := chatColours(img, e.ch[chY].cells, quartered, int(step))
	var t *palTab
	if e.Palette != nil {
		t = &e.Palette.tab[0][pkColour]
	}
	cells := e.ch[chY].cells
	roles := chatRoles(len(cells), func(i int) (int, bool) { return cells[i].Side, cells[i].Mask != 0 })
	if v.chatModels == nil {
		v.chatModels = newChatModels()
	}
	cb := make([]chatBlock, len(e.ch[chY].cells))
	for i, c := range e.ch[chY].cells {
		cb[i] = chatBlock{c.X, c.Y, c.Side, c.Mask != 0}
	}
	above, left := chatNear(cb)
	coded := encodeChatColours(cols, roles, step, t, v.chatModels, above, left)
	part := binary.AppendUvarint([]byte{step}, uint64(len(coded)))
	if BlockPartStats != nil {
		BlockPartStats.ChatLuma += len(b)
		BlockPartStats.ChatColour += len(part) + len(coded)
	}
	return b, append(part, coded...), nil
}

// chatParts splits a chat picture: a uvarint of the luma's length, the
// luma, the colour part.
func chatParts(data []byte) ([]byte, []byte, error) {
	n, k := binary.Uvarint(data)
	if k <= 0 || n > uint64(len(data)-k) {
		return nil, nil, fmt.Errorf("block video: a bad chat picture")
	}
	return data[k : k+int(n)], data[k+int(n):], nil
}

// decodeChat decodes a chat picture's luma payload with its colour part.
func (d *Decoder) decodeChat(luma, colour []byte) (*image.RGBA, error) {
	if d.chatModels == nil {
		d.chatModels = newChatModels()
	}
	d.chat = &chatState{part: colour, ap: d.Palette, models: d.chatModels}
	defer func() { d.chat = nil }()
	return d.Decode(luma, false)
}
