package babe

import (
	"bytes"
	"fmt"
	"math"
)

// Glyph tiles of the block payload (channel mask flag 32,
// Encoder.BlockGlyphs, -cglyph, experimental): the text's algorithm at the
// block mode's low end. A two-tone 8x8 block is drawn by two cells of
// 4x8, each a tile from a fixed set (the text's 64 glyph shapes and their
// inverses, textGlyphs): the file holds only the two tiles' numbers, the
// shapes live in the decoder. The encoder picks for each half the tile that
// leaves the least error with the block's two values, then refits the
// values to the tiles. On 4.jpg at q0 the files -15.5% at the same quality,
// Kodak -19.7% at +0.3 dB (an estimate on the block mode's own blocks,
// docs/BSM4_EXPERIMENTS.md); from q5, where 4x4 blocks come in, the shapes
// lose what the bytes save.
//
// As the predicted values, the encoder writes its payload as ever and then
// rewrites each channel's pattern stream in one pass over the blocks: an
// 8x8 mask becomes its two tile numbers (8 bits each), the other masks stay;
// the decoder undoes that pass before its decoding.
const channelFlagGlyph = 1 << 5

// glyphTiles are the text's glyphs and their inverses (no repeats), glyphTile
// the number of each.
var glyphTiles, glyphTile = func() ([]uint32, map[uint32]byte) {
	var t []uint32
	idx := map[uint32]byte{}
	for _, inv := range []uint32{0, ^uint32(0)} {
		for _, g := range textGlyphs {
			p := g ^ inv
			if _, ok := idx[p]; !ok {
				idx[p] = byte(len(t))
				t = append(t, p)
			}
		}
	}
	return t, idx
}()

// tileHalves splits an 8x8 mask (raster, first highest) into its left and
// right 4x8 halves as tiles (bit 31 the top left).
func tileHalves(bits uint64) (l, r uint32) {
	for y := 0; y < 8; y++ {
		row := uint32(bits>>(56-8*y)) & 0xff
		l = l<<4 | row>>4
		r = r<<4 | row&15
	}
	return l, r
}

// tileMask joins two 4x8 tiles into an 8x8 mask.
func tileMask(l, r uint32) uint64 {
	var bits uint64
	for y := 0; y < 8; y++ {
		row := uint64(l>>(28-4*y)&15)<<4 | uint64(r>>(28-4*y)&15)
		bits |= row << (56 - 8*y)
	}
	return bits
}

// fitGlyphBlock draws the two-tone 8x8 block at (x0, y0) with tiles: for
// each half the tile with the least error given the values fg (set) and
// bg, then the values refitted to the tiles and quantized by step. A
// block the tiles leave of one tone becomes solid.
func fitGlyphBlock(plane []uint8, stride, x0, y0 int, fg, bg uint8, step int) (uint8, uint8, bool, uint64) {
	hi, lo := float64(fg), float64(bg)
	var half [2]uint32
	for hx := 0; hx < 2; hx++ {
		var dh, dl [32]float64
		for y := 0; y < 8; y++ {
			row := plane[(y0+y)*stride+x0+4*hx:]
			for x := 0; x < 4; x++ {
				v := float64(row[x])
				dh[y*4+x], dl[y*4+x] = (v-hi)*(v-hi), (v-lo)*(v-lo)
			}
		}
		best := math.Inf(1)
		for _, t := range glyphTiles {
			e := 0.0
			for i := 0; i < 32; i++ {
				if t>>(31-i)&1 != 0 {
					e += dh[i]
				} else {
					e += dl[i]
				}
			}
			if e < best {
				best, half[hx] = e, t
			}
		}
	}
	bits := tileMask(half[0], half[1])
	var s1, s0, n1, n0 int
	for y := 0; y < 8; y++ {
		row := plane[(y0+y)*stride+x0:]
		for x := 0; x < 8; x++ {
			if bits>>(63-(y*8+x))&1 != 0 {
				s1, n1 = s1+int(row[x]), n1+1
			} else {
				s0, n0 = s0+int(row[x]), n0+1
			}
		}
	}
	if n1 == 0 || n0 == 0 {
		v := quantizeLevel(uint8((s1+s0+32)/64), step)
		return v, v, false, 0
	}
	f := quantizeLevel(uint8((s1+n1/2)/n1), step)
	b := quantizeLevel(uint8((s0+n0/2)/n0), step)
	if f == b {
		return f, f, false, 0
	}
	return f, b, true, bits
}

// glyphPayload rewrites the pattern streams of a raw block payload: 8x8
// masks to tile numbers (forward, setting the flag) or back (clearing it).
func glyphPayload(raw []byte, forward, parallel bool) ([]byte, error) {
	h, chans, err := splitPayload(raw, channelFlagGlyph, forward)
	if err != nil {
		return nil, err
	}
	smallBlock, macroBlock = h.small, h.macro // readPatternComposite's layouts
	errs := make([]error, len(chans))
	runParallel(len(chans), parallel, func(c int) {
		chans[c].st[2], errs[c] = glyphChannel(&h, chans[c].st[0], chans[c].st[1], chans[c].st[2], forward)
	})
	for _, err := range errs {
		if err != nil {
			return nil, err
		}
	}
	return joinPayload(raw, channelFlagGlyph, chans), nil
}

// glyphChannel rewrites one channel's pattern stream: an 8x8 mask as its
// two tile numbers (8 bits each) or back; the other masks as they are. The
// stream never grows (16 bits for 64), and at q0, where every mask is 8x8,
// the numbers fall on whole bytes for the byte coder.
func glyphChannel(h *payloadHeader, sizeB, typeB, patB []byte, forward bool) ([]byte, error) {
	var out bytes.Buffer
	patR := newBitReader(patB)
	pw := newBitWriter(&out)
	err := walkBlocks(h, sizeB, typeB, func(x, y, bs int, pat bool) error {
		if !pat || bs == 1 {
			return nil
		}
		if bs != 8 {
			bits, err := readPatternComposite(&patR, bs, bs)
			if err != nil {
				return err
			}
			writePatternComposite(&pw, bits, bs, bs)
			return nil
		}
		if forward {
			bits, err := readPatternComposite(&patR, 8, 8)
			if err != nil {
				return err
			}
			l, r := tileHalves(bits)
			li, okl := glyphTile[l]
			ri, okr := glyphTile[r]
			if !okl || !okr {
				return fmt.Errorf("block: an 8x8 mask at %d,%d is no pair of tiles", x, y)
			}
			pw.writeBits(uint64(li), 8)
			pw.writeBits(uint64(ri), 8)
			return nil
		}
		li, err := patR.readBits(8)
		if err != nil {
			return err
		}
		ri, err := patR.readBits(8)
		if err != nil {
			return err
		}
		if int(li) >= len(glyphTiles) || int(ri) >= len(glyphTiles) {
			return fmt.Errorf("block: tile number out of range")
		}
		writePatternComposite(&pw, tileMask(glyphTiles[li], glyphTiles[ri]), 8, 8)
		return nil
	})
	if err != nil {
		return nil, err
	}
	pw.flush()
	return out.Bytes(), nil
}
