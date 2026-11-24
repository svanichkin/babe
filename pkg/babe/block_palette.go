package babe

import (
	"bytes"
	_ "embed"
	"encoding/binary"
	"fmt"
	"math"
	"math/bits"
	"sort"
)

// Palettes of the block mode's masks (channel mask flag 128; the user's
// idea, 2026-11-21): of cells (a 4x4 or 8x8 two-tone block's mask) and of
// groups (four blocks, 2x2 of them, or nine, 3x3, all of one side 2, 4 or
// 8, aligned to the group's size, at least one two-tone: their masks, 0
// for a solid one). A cell or group in its palette is written as its
// index, any other as ever, a bit each telling which: nothing drawn
// changes. Single 2x2 masks (4 bits) stay as they are.
//
// Built in (Encoder.BlockPalette): cells only, learnt from recorded calls
// (block_cells.go), the first 256 of each quality, channel (luma, chroma)
// and side. Learnt from the stream (AdaptivePalette, block video): cells
// and groups, the decoder learning from what it decodes, the coder taking
// its own decoder's.
//
// The encoder writes the masks as ever and then, per channel, rewrites its
// pattern stream (palTransform); the decoder reads it back before drawing
// (usePalette). Both walk the channel's layout (the size and type streams)
// and find the same groups: nines first, then fours of the blocks left, in
// the blocks' order. The stream holds the quality (the built-in palette's),
// the groups' flags' count (a uvarint), the flags, the bits of their
// largest index (a byte), their indices (two bytes each), the cells' the
// same, then the masks of the blocks not given by an index, in the blocks'
// order. It is packed by methodPalette.
const channelFlagPalette = 1 << 7

// cellPaletteBin is the palette: for q 0-99, for luma and chroma, for
// sides 4 and 8, a uint16 count n then n masks (raster, the first pixel
// the highest bit; uint16 or uint64, little endian). Made by
// tests/tmp/celltrain.
//
//go:embed cell_palette.bin
var cellPaletteBin []byte

// CellPaletteEmpty (a test's: tests/tmp/celleval) leaves the palettes
// empty, the stream's coder alone on the masks as they are.
var CellPaletteEmpty bool

// cellPal is one palette: its masks, raster and in the order an 8x8 mask
// of 4x4 quarters is written (quarteredMasks), and the index of each.
type cellPal struct {
	m, mq     []uint64
	idx, idxq map[uint64]byte
}

// cellPalettes are the palettes by [q][luma, chroma][side 4, 8].
var cellPalettes = func() *[100][2][2]cellPal {
	p := new([100][2][2]cellPal)
	b := cellPaletteBin
	for q := range p {
		for c := range p[q] {
			for s := range p[q][c] {
				if len(b) < 2 {
					return p
				}
				n := int(binary.LittleEndian.Uint16(b))
				b = b[2:]
				pal := &p[q][c][s]
				pal.idx, pal.idxq = map[uint64]byte{}, map[uint64]byte{}
				for range n {
					var m, mq uint64
					if s == 0 {
						m, b = uint64(binary.LittleEndian.Uint16(b)), b[2:]
						mq = m
					} else {
						m, b = binary.LittleEndian.Uint64(b), b[8:]
						mq = rasterQuarters(m)
					}
					pal.idx[m], pal.idxq[mq] = byte(len(pal.m)), byte(len(pal.m))
					pal.m, pal.mq = append(pal.m, m), append(pal.mq, mq)
				}
			}
		}
	}
	return p
}()

// rasterQuarters is quartersRaster's inverse: an 8x8 raster mask by its 4x4
// quarters.
func rasterQuarters(m uint64) uint64 {
	var out uint64
	for q := range 4 {
		for y := range 4 {
			for x := range 4 {
				yy, xx := (q>>1)*4+y, (q&1)*4+x
				out = out<<1 | m>>(63-8*yy-xx)&1
			}
		}
	}
	return out
}

// writeMask writes squareCore's mask bits of an n x n block (in the
// stream's order).
func (s *encoderChannelScratch) writeMask(pw *bitWriter, m uint64, n int) {
	pw.writeBits(m, uint8(n*n))
}

// pkey is what a palette holds: a cell's mask (in [0]) or a group's masks
// (row by row, 0 for a solid block), each in the stream's order.
type pkey [9]uint64

// palTab is one palette: its keys and the index of each.
type palTab struct {
	keys []pkey
	idx  map[pkey]uint16
}

// The palettes' kinds: cells 4x4, 8x8; groups of four (pkGroup + side's
// index 0-2: blocks of 2, 4, 8), of nine (pkGroup + 3 + side's index).
const (
	pkCell4 = iota
	pkCell8
	pkGroup
	pkColour = pkGroup + 6 // the chat mode's colours (block_chat.go)
	pkKinds  = pkColour + 1
)

func sideIdx(s int) int {
	switch s {
	case 2:
		return 0
	case 4:
		return 1
	}
	return 2
}

func groupKind(g, s int) int { return pkGroup + 3*(g-2) + sideIdx(s) }

// staticTabs are the built-in cell palettes by [q][luma, chroma]: 4x4, 8x8
// raster, 8x8 by 4x4 quarters.
var staticTabs = func() *[100][2][3]palTab {
	t := new([100][2][3]palTab)
	for q := range t {
		for c := range t[q] {
			for k := range t[q][c] {
				p := &cellPalettes[q][c][min(k, 1)]
				tab := &t[q][c][k]
				tab.idx = map[pkey]uint16{}
				ms := p.m
				if k == 2 {
					ms = p.mq
				}
				for i, m := range ms {
					key := pkey{m}
					tab.keys = append(tab.keys, key)
					tab.idx[key] = uint16(i)
				}
			}
		}
	}
	return t
}()

// palTabs are the palettes of channel c: the adaptive one's, or the
// built-in cells' at q (nil for a kind without one).
func palTabs(q, c int, quartered bool, ap *AdaptivePalette) [pkKinds]*palTab {
	var t [pkKinds]*palTab
	if ap != nil {
		for k := range t {
			t[k] = &ap.tab[c][k]
		}
		return t
	}
	if CellPaletteEmpty || q < 0 || q > 99 {
		return t
	}
	st := &staticTabs[q][min(c, 1)]
	if len(st[0].keys) > 0 {
		t[pkCell4] = &st[0]
	}
	k8 := 1
	if quartered {
		k8 = 2
	}
	if len(st[k8].keys) > 0 {
		t[pkCell8] = &st[k8]
	}
	return t
}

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

// lgroup is a group found in a layout: its kind, size (4, 9) and blocks.
type lgroup struct {
	kind, n int
	mem     [9]int32
}

// walkLayout lists a channel's blocks in the stream's order from its size
// and type streams.
func walkLayout(l palLayout, sizes, types []byte, out []lblock) ([]lblock, error) {
	out = out[:0]
	sizeR, typeR := newBitReader(sizes), newBitReader(types)
	gw := l.fullW / l.macro
	var lead []int8
	if l.merged {
		var err error
		if lead, err = mergeLayout(&sizeR, gw, (l.fullH / l.macro), nil); err != nil {
			return nil, err
		}
	}
	one := func(x, y, s int) error {
		t, err := typeR.readBit()
		if err != nil {
			return err
		}
		out = append(out, lblock{int32(x), int32(y), int32(s), t})
		return nil
	}
	for my := 0; my < l.fullH; my += l.macro {
		for mx := 0; mx < l.fullW; mx += l.macro {
			if lead != nil {
				if g := lead[(my/l.macro)*gw+mx/l.macro]; g != 0 {
					if g > 0 {
						if err := one(mx, my, int(g)*l.macro); err != nil {
							return nil, err
						}
					}
					continue
				}
			}
			big, err := sizeR.readBit()
			if err != nil {
				return nil, err
			}
			if l.macro > l.small && big {
				if err := one(mx, my, l.macro); err != nil {
					return nil, err
				}
				continue
			}
			for by := 0; by < l.macro; by += l.small {
				for bx := 0; bx < l.macro; bx += l.small {
					if err := one(mx+bx, my+by, l.small); err != nil {
						return nil, err
					}
				}
			}
		}
	}
	for my := 0; my < l.fullH; my += l.small {
		for mx := l.fullW; mx < l.w4; mx += l.small {
			if err := one(mx, my, l.small); err != nil {
				return nil, err
			}
		}
	}
	for my := l.fullH; my < l.h4; my += l.small {
		for mx := 0; mx < l.w4; mx += l.small {
			if err := one(mx, my, l.small); err != nil {
				return nil, err
			}
		}
	}
	return out, nil
}

// palWork is the scratch of a channel's groups and masks.
type palWork struct {
	blocks  []lblock
	groups  []lgroup
	grid    []int32
	claimed []bool
	masks   []uint64 // by block (0: solid)
	covered []bool
	ord     []int32 // each block's two-tone ordinal (-1: solid)
}

// findGroups finds the layout's groups: nines first, then fours of the
// blocks left, each in the blocks' order of its first.
func (w *palWork) findGroups(l palLayout) {
	b := w.blocks
	gw2, gh2 := (l.w4+1)/2, (l.h4+1)/2
	w.grid = grow(w.grid, gw2*gh2)
	for i := range w.grid {
		w.grid[i] = -1
	}
	for i, k := range b {
		if s := k.side; (s == 2 || s == 4 || s == 8) && k.x%2 == 0 && k.y%2 == 0 {
			w.grid[int(k.y/2)*gw2+int(k.x/2)] = int32(i)
		}
	}
	w.claimed = grow(w.claimed, len(b))
	clear(w.claimed)
	w.groups = w.groups[:0]
	for _, g := range [2]int32{3, 2} {
		for i, k := range b {
			s := k.side
			if (s != 2 && s != 4 && s != 8) || w.claimed[i] || k.x%(g*s) != 0 || k.y%(g*s) != 0 ||
				int(k.x+g*s) > l.w4 || int(k.y+g*s) > l.h4 {
				continue
			}
			gr := lgroup{kind: groupKind(int(g), int(s)), n: int(g * g)}
			ok, two := true, false
			for dy := int32(0); dy < g && ok; dy++ {
				for dx := int32(0); dx < g; dx++ {
					j := w.grid[int((k.y+dy*s)/2)*gw2+int((k.x+dx*s)/2)]
					if j < 0 || b[j].side != s || w.claimed[j] {
						ok = false
						break
					}
					gr.mem[dy*g+dx] = j
					two = two || b[j].two
				}
			}
			if !ok || !two {
				continue
			}
			for _, j := range gr.mem[:gr.n] {
				w.claimed[j] = true
			}
			w.groups = append(w.groups, gr)
		}
	}
}

// key is group gr's key by the blocks' masks.
func (w *palWork) key(gr *lgroup) pkey {
	var k pkey
	for j, m := range gr.mem[:gr.n] {
		k[j] = w.masks[m]
	}
	return k
}

// readBitsN reads n bits (at most 64) as they were written.
func readBitsN(br *bitReader, n int) (uint64, error) {
	var m uint64
	for n > 0 {
		k := min(8, n)
		v, err := br.readBits(uint8(k))
		if err != nil {
			return 0, err
		}
		m = m<<k | uint64(v)
		n -= k
	}
	return m, nil
}

// palTransform rewrites a channel's pattern stream (pat, the masks as
// ever) by its palettes (the stream's layout: see the top).
func (s *encoderChannelScratch) palTransform(l palLayout, sizes, types, pat []byte, q int) ([]byte, error) {
	w := &s.palW
	var err error
	if w.blocks, err = walkLayout(l, sizes, types, w.blocks); err != nil {
		return nil, err
	}
	b := w.blocks
	w.masks = grow(w.masks, len(b))
	pr := newBitReader(pat)
	for i, k := range b {
		w.masks[i] = 0
		if k.two {
			if w.masks[i], err = readBitsN(&pr, int(k.side*k.side)); err != nil {
				return nil, err
			}
		}
	}
	w.findGroups(l)
	w.covered = grow(w.covered, len(b))
	clear(w.covered)
	var gf, cf bytes.Buffer
	gw, cw := newBitWriter(&gf), newBitWriter(&cf)
	var gi, ci []byte
	ng, nc := 0, 0
	for g := range w.groups {
		gr := &w.groups[g]
		t := s.pal[gr.kind]
		if t == nil {
			continue
		}
		i, ok := t.idx[w.key(gr)]
		gw.writeBit(ok)
		ng++
		if ok {
			gi = binary.BigEndian.AppendUint16(gi, i)
			for _, j := range gr.mem[:gr.n] {
				w.covered[j] = true
			}
		}
	}
	var rest bytes.Buffer
	rw := newBitWriter(&rest)
	for i, k := range b {
		if !k.two || w.covered[i] {
			continue
		}
		var t *palTab
		switch k.side {
		case 4:
			t = s.pal[pkCell4]
		case 8:
			t = s.pal[pkCell8]
		}
		if t != nil {
			idx, ok := t.idx[pkey{w.masks[i]}]
			if !ok && s.palAdaptive && PalNearBits > 0 {
				// Block video: the nearest entry within PalNearBits bits
				// stands for it (the picture drawn with its mask).
				best := PalNearBits + 1
				for j, k := range t.keys {
					if d := bits.OnesCount64(k[0] ^ w.masks[i]); d < best && k[1] == 0 {
						best, idx, ok = d, uint16(j), true
					}
				}
			}
			cw.writeBit(ok)
			nc++
			if ok {
				ci = binary.BigEndian.AppendUint16(ci, idx)
				continue
			}
		}
		rw.writeBits(w.masks[i], uint8(k.side*k.side))
	}
	gw.flush()
	cw.flush()
	rw.flush()
	if s.palAdaptive {
		q |= 0x80
	}
	out := append(s.palOut[:0], byte(q))
	out = binary.AppendUvarint(out, uint64(ng))
	out = append(out, gf.Bytes()...)
	out = append(out, idxWidth(gi))
	out = append(out, gi...)
	out = binary.AppendUvarint(out, uint64(nc))
	out = append(out, cf.Bytes()...)
	out = append(out, idxWidth(ci))
	out = append(out, ci...)
	out = append(out, rest.Bytes()...)
	s.palOut = out
	return out, nil
}

// idxWidth is the bits the largest of the indices ix (two bytes each)
// needs.
func idxWidth(ix []byte) byte {
	var m uint16
	for i := 0; i < len(ix); i += 2 {
		m = max(m, binary.BigEndian.Uint16(ix[i:]))
	}
	return byte(bits.Len16(m))
}

// palParts splits a rewritten pattern stream: the quality, the groups' and
// the cells' flags' counts, flags, index widths and indices, the rest.
func palParts(src []byte) (q byte, ng int, gf, gi []byte, nc int, cf, ci, rest []byte, ok bool) {
	q, ng, gf, _, gi, nc, cf, _, ci, rest, ok = palPartsW(src)
	return
}

// palPartsW is palParts with the index widths.
func palPartsW(src []byte) (q byte, ng int, gf []byte, gw byte, gi []byte, nc int, cf []byte, cw byte, ci, rest []byte, ok bool) {
	if len(src) < 1 {
		return
	}
	q, p := src[0], 1
	sec := func() (int, []byte, byte, []byte, bool) {
		v, k := binary.Uvarint(src[p:])
		if k <= 0 || v > uint64(len(src))*8 {
			return 0, nil, 0, nil, false
		}
		p += k
		n := int(v)
		nb := (n + 7) / 8
		if len(src) < p+nb {
			return 0, nil, 0, nil, false
		}
		f := src[p : p+nb]
		p += nb
		if len(src) < p+1 || src[p] > 16 {
			return 0, nil, 0, nil, false
		}
		w := src[p]
		p++
		hits := 0
		for _, x := range f {
			hits += bits.OnesCount8(x)
		}
		if len(src) < p+2*hits {
			return 0, nil, 0, nil, false
		}
		ix := src[p : p+2*hits]
		p += 2 * hits
		return n, f, w, ix, true
	}
	var ok1, ok2 bool
	if ng, gf, gw, gi, ok1 = sec(); !ok1 {
		return
	}
	if nc, cf, cw, ci, ok2 = sec(); !ok2 {
		return
	}
	return q, ng, gf, gw, gi, nc, cf, cw, ci, src[p:], true
}

// usePalette reads the channel's palette parts (palTransform's) before its
// drawing: the masks the indices give, by two-tone block, and the stream of
// the others for planeBlock.
func (cs *channelStreams) usePalette(c int, l palLayout, ap *AdaptivePalette) error {
	q, ng, gf, gi, nc, cf, ci, rest, ok := palParts(cs.pattern.data)
	if !ok {
		return fmt.Errorf("block: a bad palette stream")
	}
	if (q&0x80 != 0) != (ap != nil) {
		return fmt.Errorf("block: adaptive palette configuration mismatch")
	}
	q &= 0x7f
	if q > 99 {
		return fmt.Errorf("block: invalid palette quality")
	}
	tabs := palTabs(int(q), c, l.macro == 8 && l.small == 4, ap)
	w := &cs.palW
	var err error
	if w.blocks, err = walkLayout(l, cs.size.data, cs.typ.data, w.blocks); err != nil {
		return err
	}
	b := w.blocks
	w.ord = grow(w.ord, len(b))
	nTwo := 0
	for i, k := range b {
		w.ord[i] = -1
		if k.two {
			w.ord[i] = int32(nTwo)
			nTwo++
		}
	}
	cs.palPre = grow(cs.palPre, nTwo)
	cs.palOK = grow(cs.palOK, nTwo)
	clear(cs.palOK)
	cs.palMasks = grow(cs.palMasks, nTwo)
	w.findGroups(l)
	w.covered = grow(w.covered, len(b))
	clear(w.covered)
	fr := newBitReader(gf)
	k, used := 0, 0
	for g := range w.groups {
		gr := &w.groups[g]
		t := tabs[gr.kind]
		if t == nil {
			continue
		}
		if used >= ng {
			return fmt.Errorf("block: palette group flags short")
		}
		used++
		if !fr.readBitFast() {
			continue
		}
		i := int(binary.BigEndian.Uint16(gi[2*k:]))
		k++
		if i >= len(t.keys) {
			return fmt.Errorf("block: palette index out of range")
		}
		key := &t.keys[i]
		for j, m := range gr.mem[:gr.n] {
			if b[m].two != (key[j] != 0) {
				return fmt.Errorf("block: a palette group unlike its blocks")
			}
			if o := w.ord[m]; o >= 0 {
				cs.palPre[o], cs.palOK[o] = key[j], true
			}
			w.covered[m] = true
		}
	}
	if used != ng {
		return fmt.Errorf("block: palette group flags unused")
	}
	fr = newBitReader(cf)
	k, used = 0, 0
	for i, blk := range b {
		if !blk.two || w.covered[i] {
			continue
		}
		var t *palTab
		switch blk.side {
		case 4:
			t = tabs[pkCell4]
		case 8:
			t = tabs[pkCell8]
		}
		if t == nil {
			continue
		}
		if used >= nc {
			return fmt.Errorf("block: palette cell flags short")
		}
		used++
		if !fr.readBitFast() {
			continue
		}
		x := int(binary.BigEndian.Uint16(ci[2*k:]))
		k++
		if x >= len(t.keys) {
			return fmt.Errorf("block: palette index out of range")
		}
		cs.palPre[w.ord[i]], cs.palOK[w.ord[i]] = t.keys[x][0], true
	}
	if used != nc {
		return fmt.Errorf("block: palette cell flags unused")
	}
	cs.palOn, cs.palK = true, 0
	cs.pattern = newBitReader(rest)
	cs.palAP, cs.palC = ap, c
	return nil
}

// palMask is the mask of the next two-tone block of side s planeBlock
// draws: given by an index, or read as ever.
func (cs *channelStreams) palMask(s int) (uint64, error) {
	k := cs.palK
	if k >= len(cs.palPre) {
		return 0, fmt.Errorf("block: more two-tone blocks than the layout's")
	}
	cs.palK++
	m := cs.palPre[k]
	if !cs.palOK[k] {
		if cs.pattern.left() < s*s {
			return 0, fmt.Errorf("decodeChannel: pattern stream truncated")
		}
		var err error
		if m, err = readBitsN(&cs.pattern, s*s); err != nil {
			return 0, err
		}
	}
	cs.palMasks[k] = m
	return m, nil
}

// palNote notes the channel's cells and groups for the adaptive palette,
// once drawn.
func (cs *channelStreams) palNote() {
	ap := cs.palAP
	if ap == nil {
		return
	}
	w := &cs.palW
	w.masks = grow(w.masks, len(w.blocks))
	for i, k := range w.blocks {
		w.masks[i] = 0
		if o := w.ord[i]; o >= 0 {
			w.masks[i] = cs.palMasks[o]
			switch k.side {
			case 4:
				ap.learn[cs.palC][pkCell4] = append(ap.learn[cs.palC][pkCell4], pkey{w.masks[i]})
			case 8:
				ap.learn[cs.palC][pkCell8] = append(ap.learn[cs.palC][pkCell8], pkey{w.masks[i]})
			}
		}
	}
	for g := range w.groups {
		gr := &w.groups[g]
		ap.learn[cs.palC][gr.kind] = append(ap.learn[cs.palC][gr.kind], w.key(gr))
	}
}

// methodPalette packs a rewritten pattern stream (palTransform): the
// quality, the two flags' counts and the two index widths as they are (a
// byte, uvarints, bytes), the flags and indices by adaptive binary models
// (the flags by the two before, an index's bits above the low 8 and its
// low 8 by bit trees, the low in the context of the high's being 0; only
// the width's bits), apart for the groups and the cells; then a uvarint
// of that part's length, the part, a byte of the masks' method, the masks
// (methodByteRange, or raw when that is no smaller).
const methodPalette = 24

type palModels struct {
	flag   [2][4]bitModel
	hi, lo [2][256]bitModel
	lo0    [2][256]bitModel
}

func newPalModels() *palModels {
	m := &palModels{}
	for i := range 2 {
		resetBitModels(m.flag[i][:])
		resetBitModels(m.hi[i][:])
		resetBitModels(m.lo[i][:])
		resetBitModels(m.lo0[i][:])
	}
	return m
}

// palCarry is block video's palette streams' models carried from picture
// to picture, a channel each (anew at keyframes on both sides; none: new
// every picture, the masks left by bytes only, as for a still picture):
// the flags' and indices' models, and the masks left's bits by the
// palRestOrder bits before (a 4 x 4 mask's bit above is four back), their
// method methodCtxBits when smallest.
type palCarry struct {
	ch   [3]palCarryCh
	meta [3][2]metaCarry // each channel's sizes and types streams' models
}

// metaCarry is a sizes or types stream's models carried (its bits by the
// palRestOrder bits before, methodCtxBits on those streams when carried).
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

type palCarryCh struct {
	m    palModels
	rest [1 << palRestOrder]bitModel
	set  bool
	// The last stream's quality and index widths (palHeadCompact).
	q, gw, cw byte
	head      bool
}

// A carried palette stream's header (video): a byte of flags, then only
// what differs from the last stream's: the quality (palGivesQ), the counts
// always, the widths (palGivesGW, palGivesCW), the coded part's length only
// when the masks left follow it (palGivesRest).
const (
	palGivesQ    = 1
	palGivesGW   = 2
	palGivesCW   = 4
	palGivesRest = 8
)

const palRestOrder = 8

// ready makes c's models new when they are not yet.
func (c *palCarryCh) ready() {
	if !c.set {
		c.m = *newPalModels()
		resetBitModels(c.rest[:])
		c.set = true
	}
}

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

// encodeTree codes the low n bits of v (first the highest) by the bit tree t.
func encodeTree(e *ctxEncoder, t *[256]bitModel, v uint16, n int) {
	node := 1
	for i := n - 1; i >= 0; i-- {
		b := uint32(v>>i) & 1
		e.encode(&t[node], b)
		node = node<<1 | int(b)
	}
}

// treeCost is what encodeTree(v, n) costs, in 1/256 bits.
func treeCost(t *[256]bitModel, v uint16, n int) int {
	c, node := 0, 1
	for i := n - 1; i >= 0; i-- {
		b := uint32(v>>i) & 1
		c += bitCost(&t[node], b)
		node = node<<1 | int(b)
	}
	return c
}

func decodeTree(d *ctxDecoder, t *[256]bitModel, n int) uint16 {
	node := 1
	for range n {
		node = node<<1 | int(d.decode(&t[node]))
	}
	return uint16(node) & (1<<n - 1)
}

// encodeIdx codes an index of w bits: its bits above the low 8 by the tree
// hi, the low ones by lo0 when those are 0, else by lo.
func encodeIdx(e *ctxEncoder, m *palModels, s int, v uint16, w int) {
	low := min(w, 8)
	h := v >> 8
	if w > 8 {
		encodeTree(e, &m.hi[s], h, w-8)
	}
	if h == 0 {
		encodeTree(e, &m.lo0[s], v&255, low)
	} else {
		encodeTree(e, &m.lo[s], v&255, low)
	}
}

func decodeIdx(d *ctxDecoder, m *palModels, s int, w int) uint16 {
	low := min(w, 8)
	var h uint16
	if w > 8 {
		h = decodeTree(d, &m.hi[s], w-8)
	}
	if h == 0 {
		return decodeTree(d, &m.lo0[s], low)
	}
	return h<<8 | decodeTree(d, &m.lo[s], low)
}

// encodePalStream is src (a rewritten pattern stream) by methodPalette, or
// nil when it is no such stream.
// carry (video): the models carried, used on a copy returned (the caller
// keeps it when it takes the stream); nil: new models.
func encodePalStream(src []byte, carry *palCarryCh) ([]byte, *palCarryCh) {
	q, ng, gf, gw, gi, nc, cf, cw, ci, rest, ok := palPartsW(src)
	if !ok {
		return nil, nil
	}
	var next *palCarryCh
	var m *palModels
	if carry != nil {
		c := *carry
		c.ready()
		next, m = &c, &c.m
	} else {
		m = newPalModels()
	}
	e := newCtxEncoder(make([]byte, 0, (ng+nc)/8+len(gi)+len(ci)+16))
	for s, x := range [2]struct {
		n     int
		f, ix []byte
		w     byte
	}{{ng, gf, gi, gw}, {nc, cf, ci, cw}} {
		ctx := 0
		for i := range x.n {
			b := uint32(x.f[i/8]>>(7-i%8)) & 1
			e.encode(&m.flag[s][ctx], b)
			ctx = (ctx<<1 | int(b)) & 3
		}
		for i := 0; i < len(x.ix); i += 2 {
			encodeIdx(e, m, s, binary.BigEndian.Uint16(x.ix[i:]), int(x.w))
		}
	}
	part := e.finishShort()
	var out []byte
	if next != nil {
		// Video: only what differs from the last stream's.
		var flags byte
		if !next.head || next.q != q {
			flags |= palGivesQ
		}
		if !next.head || next.gw != gw {
			flags |= palGivesGW
		}
		if !next.head || next.cw != cw {
			flags |= palGivesCW
		}
		if len(rest) > 0 {
			flags |= palGivesRest
		}
		out = append(out, flags)
		if flags&palGivesQ != 0 {
			out = append(out, q)
		}
		out = binary.AppendUvarint(out, uint64(ng))
		out = binary.AppendUvarint(out, uint64(nc))
		if flags&palGivesGW != 0 {
			out = append(out, gw)
		}
		if flags&palGivesCW != 0 {
			out = append(out, cw)
		}
		if flags&palGivesRest != 0 {
			out = binary.AppendUvarint(out, uint64(len(part)))
		}
		next.q, next.gw, next.cw, next.head = q, gw, cw, true
	} else {
		out = append([]byte{q}, binary.AppendUvarint(nil, uint64(ng))...)
		out = binary.AppendUvarint(out, uint64(nc))
		out = append(out, gw, cw)
		out = binary.AppendUvarint(out, uint64(len(part)))
	}
	out = append(out, part...)
	if len(rest) == 0 {
		return out, next
	}
	best, method := rest, byte(methodRaw)
	if r := encodeByteRangeCounts(nil, rest, nil); len(r) < len(best) {
		best, method = r, methodByteRange
	}
	if next != nil {
		models := next.rest
		if r := encodeRestBits(rest, &models); len(r) < len(best) {
			best, method = r, methodCtxBits
			next.rest = models
		}
	}
	return append(append(out, method), best...), next
}

// palHeadLen is the length of a palette stream's fields before its coded
// part (the quality, the counts, the widths, the part's length; for tests).
func palHeadLen(b []byte, carried bool) int {
	if carried && len(b) > 0 {
		f, n := b[0], 1
		if f&palGivesQ != 0 {
			n++
		}
		for range 2 {
			_, k := binary.Uvarint(b[min(n, len(b)):])
			n += max(k, 0)
		}
		n += int(f>>1&1 + f>>2&1)
		if f&palGivesRest != 0 {
			_, k := binary.Uvarint(b[min(n, len(b)):])
			n += max(k, 0)
		}
		return n
	}
	n := 1
	for range 2 {
		_, k := binary.Uvarint(b[min(n, len(b)):])
		n += max(k, 0)
	}
	n += 2
	_, k := binary.Uvarint(b[min(n, len(b)):])
	return n + max(k, 0)
}

// decodePalStream decodes encodePalStream's src into dst (its length the
// stream's).
// carry (video): the models carried, updated as the coder's.
func decodePalStream(dst, src []byte, carry *palCarryCh) error {
	if len(src) < 1 || len(dst) < 1 {
		return errCtxStream
	}
	p := 1
	uv := func() (int, bool) {
		v, k := binary.Uvarint(src[p:])
		if k <= 0 || v > uint64(len(dst))*8 {
			return 0, false
		}
		p += k
		return int(v), true
	}
	byteAt := func() (byte, bool) {
		if p >= len(src) {
			return 0, false
		}
		p++
		return src[p-1], true
	}
	q := src[0]
	var ng, nc int
	var ws [2]byte
	var part, masks []byte
	if carry != nil {
		// Video: the header carried (encodePalStream).
		flags, ok := src[0], true
		p = 1
		if flags&^byte(palGivesQ|palGivesGW|palGivesCW|palGivesRest) != 0 || !carry.head && flags&(palGivesQ|palGivesGW|palGivesCW) != palGivesQ|palGivesGW|palGivesCW {
			return errCtxStream
		}
		q, ws = carry.q, [2]byte{carry.gw, carry.cw}
		if flags&palGivesQ != 0 {
			q, ok = byteAt()
		}
		var ok1, ok2 bool
		ng, ok1 = uv()
		nc, ok2 = uv()
		ok = ok && ok1 && ok2
		if flags&palGivesGW != 0 && ok {
			ws[0], ok = byteAt()
		}
		if flags&palGivesCW != 0 && ok {
			ws[1], ok = byteAt()
		}
		if !ok || ws[0] > 16 || ws[1] > 16 {
			return errCtxStream
		}
		part = src[p:]
		if flags&palGivesRest != 0 {
			l, ok3 := uv()
			if !ok3 || l > len(src)-p {
				return errCtxStream
			}
			part, masks = src[p:p+l], src[p+l:]
		}
		carry.q, carry.gw, carry.cw, carry.head = q, ws[0], ws[1], true
	} else {
		var ok1, ok2 bool
		ng, ok1 = uv()
		nc, ok2 = uv()
		if !ok1 || !ok2 || len(src) < p+2 || src[p] > 16 || src[p+1] > 16 {
			return errCtxStream
		}
		ws = [2]byte{src[p], src[p+1]}
		p += 2
		l, ok3 := uv()
		if !ok3 || l > len(src)-p {
			return errCtxStream
		}
		part, masks = src[p:p+l], src[p+l:]
	}
	var m *palModels
	if carry != nil {
		carry.ready()
		m = &carry.m
	} else {
		m = newPalModels()
	}
	d := newCtxDecoder(part)
	out := dst[:0]
	out = append(out, q)
	for s, n := range [2]int{ng, nc} {
		out = binary.AppendUvarint(out, uint64(n))
		f0 := len(out)
		nb := (n + 7) / 8
		if f0+nb+1 > len(dst) {
			return errCtxStream
		}
		out = out[:f0+nb]
		clear(out[f0:])
		ctx, hits := 0, 0
		for i := range n {
			b := d.decode(&m.flag[s][ctx])
			if b != 0 {
				out[f0+i/8] |= 1 << (7 - i%8)
				hits++
			}
			ctx = (ctx<<1 | int(b)) & 3
		}
		out = append(out, ws[s])
		if len(out)+2*hits > len(dst) {
			return errCtxStream
		}
		for range hits {
			out = binary.BigEndian.AppendUint16(out, decodeIdx(d, m, s, int(ws[s])))
		}
	}
	if err := d.err(); err != nil {
		return err
	}
	rest := dst[len(out):]
	if len(rest) == 0 {
		return nil
	}
	if len(masks) < 1 {
		return errCtxStream
	}
	switch masks[0] {
	case methodRaw:
		if len(masks)-1 != len(rest) {
			return errCtxStream
		}
		copy(rest, masks[1:])
		return nil
	case methodByteRange:
		return decodeByteRangeInto(rest, masks[1:])
	case methodCtxBits:
		if carry == nil {
			return errCtxStream
		}
		return decodeRestBits(rest, masks[1:], &carry.rest)
	}
	return errCtxStream
}

// AdaptivePalette is the palettes learnt from the stream itself (the
// user's idea, 2026-11-21): for each channel, cells (4x4, 8x8) and groups
// (fours and nines of 2x2, 4x4, 8x8 blocks), starting empty. The decoder
// owns it: after each payload it counts the cells and groups it drew that
// are not in their palettes (the counts halved every adaptHalve payloads)
// and puts up to adaptU met adaptT times or more, the most met first, into
// the slots used least lately. A palette holds adaptSlots at first and
// grows by adaptGrow slots (to 65536) when it is full, every slot was used
// within adaptHalve payloads and more are waiting. The coder takes the
// palette of its own decoder of what it sent (block video:
// BlockVideoEncoder.UseAdaptivePalette). Nothing about it is sent. Block
// video resets the palette on keyframes, allowing recovery after frame loss.
type AdaptivePalette struct {
	tab    [3][pkKinds]palTab
	cap    [3][pkKinds]int
	counts [3][pkKinds]map[pkey]uint32
	used   [3][pkKinds][]int
	hits   [3][pkKinds]uint32 // recent hits (halved with the counts)
	learn  [3][pkKinds][]pkey // noted of the payload being decoded
	frame  int
	sync   palSync // over a lossy path (block_palette_ack.go)
}

// PalNearBits: with the adaptive palette (block video), a cell not in its
// palette goes as the entry that differs from it in at most this many bits
// (0: exact only; lossy). Call1, 300 frames, at 2: q20 / q40 / q60 249 /
// 639 / 2001 -> 237 / 608 / 1920 B a frame (-4% to -5%), -0.02 to -0.21
// dB; call3 q40 -8%; no difference seen (the user, 2026-11-24).
var PalNearBits = 2

const (
	adaptSlots = 256
	adaptGrow  = 32
	adaptT     = 2
	adaptU     = 64
	adaptHalve = 16
)

// NewAdaptivePalette is an empty palette.
func NewAdaptivePalette() *AdaptivePalette {
	p := &AdaptivePalette{}
	p.Reset()
	return p
}

// Reset empties the palettes.
func (p *AdaptivePalette) Reset() {
	for c := range p.tab {
		for k := range p.tab[c] {
			p.tab[c][k] = palTab{idx: map[pkey]uint16{}}
			p.cap[c][k] = adaptSlots
			p.counts[c][k] = map[pkey]uint32{}
			p.used[c][k] = p.used[c][k][:0]
			p.hits[c][k] = 0
			p.learn[c][k] = p.learn[c][k][:0]
		}
	}
	p.frame = 0
}

// forget drops what was noted of a payload not decoded.
func (p *AdaptivePalette) forget() {
	for c := range p.learn {
		for k := range p.learn[c] {
			p.learn[c][k] = p.learn[c][k][:0]
		}
	}
}

func keyLess(a, b pkey) bool {
	for i := range a {
		if a[i] != b[i] {
			return a[i] < b[i]
		}
	}
	return false
}

// commit learns from what was noted of the payload decoded; over a lossy
// path it keeps it until the frame is taken (block_palette_ack.go).
func (p *AdaptivePalette) commit() {
	if p.sync.on {
		p.stash()
		return
	}
	p.learnCommit()
}

// palRawBits is about what a key of kind k costs as masks (packed, about a
// half of their bits), for the palette's growth.
func palRawBits(k int) float64 {
	switch k {
	case pkCell4:
		return 8
	case pkCell8:
		return 32
	case pkColour:
		return 12
	}
	n, s := 4, [3]int{2, 4, 8}[(k-pkGroup)%3]
	if k >= pkGroup+3 {
		n = 9
	}
	return float64(n*s*s) / 2
}

// learnCommit learns from what was noted (p.learn).
func (p *AdaptivePalette) learnCommit() {
	p.frame++
	halve := p.frame%adaptHalve == 0
	for c := range p.tab {
		for k := range p.tab[c] {
			t, cnt := &p.tab[c][k], p.counts[c][k]
			if halve {
				for m, n := range cnt {
					if n >>= 1; n == 0 {
						delete(cnt, m)
					} else {
						cnt[m] = n
					}
				}
				p.hits[c][k] >>= 1
			}
			for _, m := range p.learn[c][k] {
				if i, ok := t.idx[m]; ok {
					p.used[c][k][i] = p.frame
					p.hits[c][k]++
					continue
				}
				cnt[m]++
			}
			p.learn[c][k] = p.learn[c][k][:0]
			var cand []pkey
			for m, n := range cnt {
				if n >= adaptT {
					cand = append(cand, m)
				}
			}
			if len(cand) == 0 {
				continue
			}
			sort.Slice(cand, func(a, b int) bool {
				if cnt[cand[a]] != cnt[cand[b]] {
					return cnt[cand[a]] > cnt[cand[b]]
				}
				return keyLess(cand[a], cand[b])
			})
			// Full: grow by adaptGrow slots when the masks waiting beyond it
			// would save more than the longer index costs every hit.
			if free := p.cap[c][k] - len(t.keys); free < len(cand) && p.cap[c][k] < 65536 {
				waiting := 0.0
				for _, m := range cand[max(0, free):min(len(cand), max(0, free)+adaptGrow)] {
					waiting += float64(cnt[m])
				}
				capF := float64(p.cap[c][k])
				longer := math.Log2((capF+adaptGrow)/capF) * float64(p.hits[c][k])
				if waiting*(palRawBits(k)-math.Log2(capF+adaptGrow)) > longer {
					p.cap[c][k] = min(65536, p.cap[c][k]+adaptGrow)
				}
			}
			for _, m := range cand[:min(adaptU, len(cand))] {
				slot := len(t.keys)
				if slot < p.cap[c][k] {
					t.keys = append(t.keys, m)
					p.used[c][k] = append(p.used[c][k], p.frame)
				} else {
					slot = 0
					for i, u := range p.used[c][k] {
						if u < p.used[c][k][slot] {
							slot = i
						}
					}
					delete(t.idx, t.keys[slot])
					t.keys[slot] = m
					p.used[c][k][slot] = p.frame
				}
				t.idx[m] = uint16(slot)
				delete(cnt, m)
			}
		}
	}
}
