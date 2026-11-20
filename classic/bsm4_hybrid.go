package classic

import (
	"bytes"
	"encoding/binary"
	"fmt"
	"math"
	"math/bits"
)

// Hybrid BSM4 (Encoder.Hybrid). Noisy 8x8 cells are coded by the classic
// mode itself, in a layer of their own ahead of the tree: every plane at
// full resolution in the classic macroblocks of the quality (8/4, 4/2 or
// 2/1 pixels, whole when their spread is small, else small blocks), each
// block solid or two-tone (two values and a mask), in plain bit and byte
// streams packed by the byte range coder. The tree is planned and coded
// around the cells without any symbols for them: a node holding cells
// always splits (no flag), one cutting a cell is impossible, and one equal
// to a cell pastes the classic pixels.
//
// The layer is drawn straight into the planes' reconstructions first (the
// planes in parallel), then the tree is coded; a pasted cell is drawn as
// decoded, with its mean as the level the neighbours' gradients meet.

const bsm4HybridSide = 8 // the side of a classic cell

// A cell is noisy from a share of its luma variance left after the 3x3
// smoothing of bsm4HybridHF0 at q0 down to bsm4HybridHF1 at q99.
var bsm4HybridHF0, bsm4HybridHF1 = 0.5, 0.0

// bsm4HybridAt is the noise threshold at quality q; hf (Encoder.HybridHF,
// experimental: A, B, P, QS) replaces the default when its curve P is set:
// no cells below QS, then from A to B at q99 as B + (A-B)(1-t^P), t the
// way from QS to 99.
func bsm4HybridAt(q int, hf [4]float64) float64 {
	t := float64(max(0, min(99, q))) / 99
	if hf[2] > 0 {
		if float64(q) < hf[3] {
			return math.Inf(1)
		}
		t = (float64(q) - hf[3]) / max(1, 99-hf[3])
		t = max(0, min(1, t))
		return hf[1] + (hf[0]-hf[1])*(1-math.Pow(t, hf[2]))
	}
	return bsm4HybridHF0 + (bsm4HybridHF1-bsm4HybridHF0)*t
}

// The relation of a block to the tile's classic cells.
const (
	cellNone    = iota // no classic cell in it
	cellCovers         // it holds whole classic cells
	cellExact          // it is a classic cell
	cellPartial        // it cuts a classic cell
)

// cellRel tells how the block (x, y, w, h) of the current tile relates to
// its classic cells.
func (c *bsm3Coder) cellRel(x, y, w, h int) int {
	if c.noisyCells == 0 {
		return cellNone
	}
	const s, n = bsm4HybridSide, bsm3Tile / bsm4HybridSide
	rx, ry := x-c.tileX, y-c.tileY
	i0, j0 := rx/s, ry/s
	i1, j1 := (rx+w-1)/s, (ry+h-1)/s
	whole := rx%s == 0 && ry%s == 0 && w%s == 0 && h%s == 0
	// The tile is an 8x8 bit grid. Expand the columns across rows in one
	// multiply, then intersect the row span instead of scanning cells.
	cols := (uint64(1)<<uint(min(i1, n-1)-i0+1) - 1) << uint(i0)
	rows := ^uint64(0) << uint(j0*n)
	if j1 < n-1 {
		rows &= uint64(1)<<uint((j1+1)*n) - 1
	}
	any := c.noisyCells&(cols*0x0101010101010101)&rows != 0
	switch {
	case !any:
		return cellNone
	case !whole:
		return cellPartial
	case w == s && h == s:
		return cellExact
	}
	return cellCovers
}

// feasibleDirs are the split directions of the block that cut no classic
// cell.
func (c *bsm3Coder) feasibleDirs(x, y, w, h int) []bool {
	dirs := c.dirs(w, h)
	if c.noisyCells == 0 || dirs == nil {
		return dirs
	}
	ok := func(dir bool) bool {
		if !dir {
			return c.cellRel(x, y, w/2, h) != cellPartial && c.cellRel(x+w/2, y, w/2, h) != cellPartial
		}
		return c.cellRel(x, y, w, h/2) != cellPartial && c.cellRel(x, y+h/2, w, h/2) != cellPartial
	}
	count, first := 0, false
	for _, d := range dirs {
		if ok(d) {
			first = d
			count++
		}
	}
	switch {
	case count == len(dirs):
		return dirs
	case count == 0:
		return nil
	}
	return splitDirChoices[b2i(first)]
}

// hybridMasks marks the classic cells of every tile: cells inside the image
// that the split test would split and whose luma is noisy (at least hf of
// its variance left after the 3x3 smoothing).
func hybridMasks(src, smooth []byte, w, h int, splitT, splitD, hf float64, parallel bool) []uint64 {
	const s, n = bsm4HybridSide, bsm3Tile / bsm4HybridSide
	tilesX, tilesY := (w+bsm3Tile-1)/bsm3Tile, (h+bsm3Tile-1)/bsm3Tile
	masks := make([]uint64, tilesX*tilesY)
	f := bsm4SplitFactor(s * s)
	runParallel(tilesY, parallel, func(ty int) {
		for tx := 0; tx < tilesX; tx++ {
			var m uint64
			for j := 0; j < n; j++ {
				for i := 0; i < n; i++ {
					x, y := tx*bsm3Tile+i*s, ty*bsm3Tile+j*s
					if x+s > w || y+s > h {
						continue
					}
					st := blockSplitStats(src, smooth, w, x, y, s, s)
					if st.exceeds(s*s, splitT*f, splitD*f) && noisyBlock(src, smooth, w, x, y, s, hf) {
						m |= 1 << (j*n + i)
					}
				}
			}
			masks[ty*tilesX+tx] = m
		}
	})
	return masks
}

// hybridMasksShare marks the share (0 to 1) of the cells hybridMasks can
// choose (those its split test passes), the noisiest first: the quality
// sets how many cells the classic layer takes instead of a noise threshold
// (Encoder.HybridShare, experimental).
func hybridMasksShare(src, smooth []byte, w, h int, splitT, splitD, share float64, calmFirst, parallel bool) []uint64 {
	const s, n = bsm4HybridSide, bsm3Tile / bsm4HybridSide
	tilesX, tilesY := (w+bsm3Tile-1)/bsm3Tile, (h+bsm3Tile-1)/bsm3Tile
	masks := make([]uint64, tilesX*tilesY)
	if share <= 0 {
		return masks
	}
	f := bsm4SplitFactor(s * s)
	ratio := make([]float64, tilesX*tilesY*n*n) // the noise share; -1: no candidate
	runParallel(tilesY, parallel, func(ty int) {
		for tx := 0; tx < tilesX; tx++ {
			for j := 0; j < n; j++ {
				for i := 0; i < n; i++ {
					k := (ty*tilesX+tx)*n*n + j*n + i
					ratio[k] = -1
					x, y := tx*bsm3Tile+i*s, ty*bsm3Tile+j*s
					if x+s > w || y+s > h {
						continue
					}
					if st := blockSplitStats(src, smooth, w, x, y, s, s); !st.exceeds(s*s, splitT*f, splitD*f) {
						continue
					}
					if rn, vr := noiseSums(src, smooth, w, x, y, s); vr > 0 {
						ratio[k] = float64(rn) / float64(vr)
					}
				}
			}
		}
	})
	var cand []float64
	for _, r := range ratio {
		if r >= 0 {
			cand = append(cand, r)
		}
	}
	take := int(math.Round(share * float64(len(cand))))
	if take <= 0 {
		return masks
	}
	lo, hi := 0.0, math.Inf(1)
	if take < len(cand) {
		if calmFirst {
			hi = nthFloat(cand, take-1)
		} else {
			lo = nthFloat(cand, len(cand)-take)
		}
	}
	for k, r := range ratio {
		if r >= 0 && r >= lo && r <= hi {
			masks[k/(n*n)] |= 1 << (k % (n * n))
		}
	}
	return masks
}

// nthFloat returns the k-th smallest of a (from 0), the value a sort would
// put at k; a is reordered (quickselect).
func nthFloat(a []float64, k int) float64 {
	lo, hi := 0, len(a)-1
	for lo < hi {
		// The median of three as the pivot; Hoare's partition.
		m := lo + (hi-lo)/2
		if a[m] < a[lo] {
			a[m], a[lo] = a[lo], a[m]
		}
		if a[hi] < a[lo] {
			a[hi], a[lo] = a[lo], a[hi]
		}
		if a[hi] < a[m] {
			a[hi], a[m] = a[m], a[hi]
		}
		p := a[m]
		i, j := lo, hi
		for i <= j {
			for a[i] < p {
				i++
			}
			for a[j] > p {
				j--
			}
			if i <= j {
				a[i], a[j] = a[j], a[i]
				i++
				j--
			}
		}
		switch {
		case k <= j:
			hi = j
		case k >= i:
			lo = i
		default:
			return a[k]
		}
	}
	return a[k]
}

// noiseSums returns, for the s x s luma block, n² times its variance left
// after the 3x3 smoothing (rn) and n² times its variance (vr).
func noiseSums(src, smooth []byte, W, x, y, s int) (rn, vr int64) {
	var sum, ss, r int64
	for py := y; py < y+s; py++ {
		row, sm := src[py*W+x:py*W+x+s], smooth[py*W+x:py*W+x+s]
		for i, v := range row {
			d := int64(v) - int64(sm[i])
			sum, ss, r = sum+int64(v), ss+int64(v)*int64(v), r+d*d
		}
	}
	n := int64(s * s)
	return r * n, ss*n - sum*sum
}

// noisyBlock reports whether the s x s luma block's variance left after the
// 3x3 smoothing is at least hf of its variance.
func noisyBlock(src, smooth []byte, W, x, y, s int, hf float64) bool {
	rn, vr := noiseSums(src, smooth, W, x, y, s)
	return vr > 0 && float64(rn) >= hf*float64(vr)
}

// hybridClassic is the classic mode's geometry and limits at a quality:
// macroblock and small block sides, the spread a macroblock stays whole
// below, and per plane the level step and the spread below which a chroma
// block is solid.
type hybridClassic struct {
	macro, small int
	spread       int32
	step, solid  [3]int
	lambda       float64 // luma: two-tone blocks must pay this per bit (Encoder.ClassicSolidLuma)
	halfMask     bool    // masks of blocks of 4 and 8 at half resolution (Encoder.HybridHalfMask)
	compact      bool    // implied flat chroma streams and within-block contrast
	flatChroma   bool    // chroma: one solid value per macroblock (Encoder.HybridFlatChroma)
	ctxMask      bool    // masks and first values context-coded (always, flag 16)
	ctxSecond    bool    // second values context-coded with the first (flag 32)
}

func b2u(b bool) uint32 {
	if b {
		return 1
	}
	return 0
}

// ValidHybridBlocks reports whether the classic layer's macroblock and
// small block sides can be coded: M of 2, 4, 8 with S dividing it.
func ValidHybridBlocks(macro, small int) bool { return validHybBlocks(macro, small) }

// validHybBlocks reports whether the layer's block sides can be coded.
func validHybBlocks(macro, small int) bool {
	return (macro == 2 || macro == 4 || macro == 8) && small >= 1 && small <= macro && macro%small == 0
}

func hybridClassicAt(q int) hybridClassic {
	fp := profileForQuality(q)
	var g hybridClassic
	switch {
	case fp >= 75*256:
		g.macro, g.small = 2, 1
	case fp >= 40*256:
		g.macro, g.small = 4, 2
	default:
		g.macro, g.small = 8, 4
	}
	g.spread = allowedMacroSpreadForQuality(q)
	if q == 0 {
		g.spread = 256 * 256
	}
	ys, cs := quantStepsForQuality(q)
	g.step = [3]int{ys, cs, cs}
	c := max(0, (40*256-fp)/40)
	g.solid = [3]int{0, c, c}
	return g
}

// The streams of a plane of the classic layer: macroblock sizes (bits),
// block types (bits, solid or two-tone), masks (bits), the first values
// and the second values of two-tone blocks (bytes, as deltas in the old
// layout or as f-b contrasts in the compact layout). Flat chroma in the
// new compact layout needs only stream 3; the other streams are empty.
const hybStreams = 6 // the sixth: context-coded first values of blocks of 4 and more

// hybridEncodePlane codes the classic cells of tiles t0 to t1 of plane k as
// the classic mode does into hybStreams streams and draws them into rec.
func hybridEncodePlane(plane, rec []byte, w, h int, masks []uint64, t0, t1 int, g *hybridClassic, k int) [hybStreams][]byte {
	M, S := g.macro, g.small
	if k > 0 && g.flatChroma && g.compact {
		return hybridEncodeFlat(plane, rec, w, masks, t0, t1, M, g.step[k])
	}
	// Room for the most the cells can take, so nothing grows.
	cells := 0
	for _, m := range masks[t0:t1] {
		cells += bits.OnesCount64(m)
	}
	macros, smalls := (8/M)*(8/M), (8/S)*(8/S)
	patBlocks := smalls // blocks that may be two-tone
	if S == 1 {
		patBlocks = macros
	}
	var sizeB, typeB, patB bytes.Buffer
	sizeB.Grow(cells*macros/8 + 1)
	typeB.Grow(cells*patBlocks/8 + 1)
	patB.Grow(cells*8 + 1)
	sizeW, typeW, patW := newBitWriter(&sizeB), newBitWriter(&typeB), newBitWriter(&patB)
	var maskE *ctxEncoder
	var maskM *glyphMaskModel
	var cellMap *glyphCellMap
	if g.ctxMask {
		maskE, maskM = newCtxEncoder(nil), newGlyphMaskModel()
		cellMap = newGlyphCellMap(w, t0, t1, (w+bsm3Tile-1)/bsm3Tile)
	}
	var vc *glyphValCoder
	if g.ctxMask {
		vc = newGlyphValCoder(nil, nil, g.step[k], rec, w, masks, t0, t1, (w+bsm3Tile-1)/bsm3Tile)
	}
	fg, bg := make([]byte, cells*smalls), make([]byte, cells*patBlocks)
	fi, bi := 0, 0
	step, solid := g.step[k], g.solid[k]
	if k > 0 && g.flatChroma {
		solid = 256 // every block solid
	}
	tilesX := (w + bsm3Tile - 1) / bsm3Tile
	for t := t0; t < t1; t++ {
		tx, ty := (t%tilesX)*bsm3Tile, (t/tilesX)*bsm3Tile
		for m := masks[t]; m != 0; m &= m - 1 {
			c := bits.TrailingZeros64(m)
			const n = bsm3Tile / bsm4HybridSide
			x, y := tx+(c%n)*bsm4HybridSide, ty+(c/n)*bsm4HybridSide
			for my := y; my < y+bsm4HybridSide; my += M {
				for mx := x; mx < x+bsm4HybridSide; mx += M {
					bs := M
					if M > S {
						lo, hi := byte(255), byte(0)
						for py := my; py < my+M; py++ {
							for _, v := range plane[py*w+mx : py*w+mx+M] {
								lo, hi = min(lo, v), max(hi, v)
							}
						}
						big := int32(hi)-int32(lo) < blockSpread(g.spread, mx, my) || k > 0 && g.flatChroma
						sizeW.writeBit(big)
						if !big {
							bs = S
						}
					}
					for by := my; by < my+M; by += bs {
						for bx := mx; bx < mx+M; bx += bs {
							var f, b byte
							var pat bool
							var mask uint64
							if bs == 2 && solid <= 0 {
								o := by*w + bx
								f, b, mask = quadLevels(plane[o], plane[o+1], plane[o+w], plane[o+w+1], step)
								pat = f != b
							} else if bs == 1 {
								f = quantizeLevel(plane[by*w+bx], step)
								b = f
							} else {
								f, b, pat, mask, _ = encodeChannelBlockBits(plane, w, h, bx, by, bs, bs, step, solid)
							}
							code, nbits := mask, bs*bs // the mask bits written
							if pat && g.halfMask && bs >= 4 {
								f, b, pat, code, mask = halfMaskBlock(plane, w, bx, by, bs, step)
								nbits = bs * bs / 4
								if pat && bs == 8 {
									f, b, pat, code, mask = snapGlyph(plane, w, bx, by, f, b, code, mask, step)
								}
							}
							if pat && k == 0 && g.lambda > 0 {
								if v, sol := rdSolid(plane, w, bx, by, bs, bs, f, b, mask, step, g.lambda); sol {
									f, b, pat = v, v, false
								}
							}
							if bs > 1 {
								typeW.writeBit(pat)
							}
							fg[fi] = f
							fi++
							if vc != nil {
								vc.code(f, bx, by, bs)
							}
							if pat {
								switch {
								case g.ctxSecond:
									b = vc.codeSecond(f, b, bs)
								case g.compact:
									bg[bi] = f - b
									bi++
								default:
									bg[bi] = b
									bi++
								}
								if maskE != nil {
									maskM.code(&symCoder{e: maskE}, code, nbits, cellMap.nb(bx, by))
									if bs == 8 && nbits == 16 {
										cellMap.set(bx/8, by/8, int32(code))
									}
								} else {
									patW.writeBits(code, uint8(nbits))
								}
							}
							drawHybBlock(rec, w, bx, by, bs, f, b, pat, mask)
						}
					}
				}
			}
		}
	}
	sizeW.flush()
	typeW.flush()
	patW.flush()
	second := bg[:bi]
	if !g.compact {
		deltaBytes(second)
	}
	pat := patB.Bytes()
	if maskE != nil {
		pat = maskE.finishShort()
	}
	first := deltaBytes(fg[:fi])
	if vc != nil {
		first = vc.buf
	}
	var ctxVals []byte
	if vc != nil {
		ctxVals = vc.ctxBytes()
	}
	return [hybStreams][]byte{sizeB.Bytes(), typeB.Bytes(), pat, first, second, ctxVals}
}

// halfMaskBlock fits the two-tone block of side bs at (x, y) with a mask of
// half resolution (a bit per 2x2 square, set where the square's mean is at
// least the block's): its two values from the pixels under each half, the
// mask (raster order, first highest) and the mask enlarged to the pixels.
// A mask of one kind of bits gives a solid block.
func halfMaskBlock(plane []byte, w, x, y, bs, step int) (f, b byte, pat bool, half, full uint64) {
	h := bs / 2
	var sq [16]int
	total := 0
	for j := 0; j < h; j++ {
		for i := 0; i < h; i++ {
			o := (y+2*j)*w + x + 2*i
			s := int(plane[o]) + int(plane[o+1]) + int(plane[o+w]) + int(plane[o+w+1])
			sq[j*h+i] = s
			total += s
		}
	}
	n := h * h
	hiS, hiN, loS := 0, 0, 0
	for i := 0; i < n; i++ {
		half <<= 1
		if sq[i]*n >= total {
			half |= 1
			hiS, hiN = hiS+sq[i], hiN+1
		} else {
			loS += sq[i]
		}
	}
	if hiN == 0 || hiN == n {
		v := quantizeLevel(byte(total/(bs*bs)), step)
		return v, v, false, 0, 0
	}
	f = quantizeLevel(byte((hiS+2*hiN)/(4*hiN)), step)
	b = quantizeLevel(byte((loS+2*(n-hiN))/(4*(n-hiN))), step)
	if f == b {
		return f, f, false, 0, 0
	}
	return f, b, true, half, expandHalfMask(half, bs)
}

// expandHalfMask enlarges a half resolution mask of a block of side bs to
// its pixels (both raster order, first highest).
func expandHalfMask(half uint64, bs int) uint64 {
	h := bs / 2
	var full uint64
	for py := 0; py < bs; py++ {
		for px := 0; px < bs; px++ {
			i := (py/2)*h + px/2
			full = full<<1 | half>>(h*h-1-i)&1
		}
	}
	return full
}

// drawHybBlock draws a classic block: f, or where the mask (raster order,
// first pixel highest) is set f and elsewhere b.
func drawHybBlock(rec []byte, w, x, y, bs int, f, b byte, pat bool, mask uint64) {
	if bs == 1 {
		rec[y*w+x] = f
		return
	}
	if bs == 2 {
		o := y*w + x
		if !pat {
			b = f
		}
		delta := f - b
		binary.LittleEndian.PutUint16(rec[o:o+2], uint16(b+delta*byte(mask>>3&1))|uint16(b+delta*byte(mask>>2&1))<<8)
		binary.LittleEndian.PutUint16(rec[o+w:o+w+2], uint16(b+delta*byte(mask>>1&1))|uint16(b+delta*byte(mask&1))<<8)
		return
	}
	sh := bs*bs - 1
	for py := y; py < y+bs; py++ {
		row := rec[py*w+x : py*w+x+bs]
		for i := range row {
			v := f
			if pat && mask>>sh&1 == 0 {
				v = b
			}
			row[i] = v
			sh--
		}
	}
}

// deltaBytes and undelta turn values into differences to the previous
// value (as the classic mode stores its levels) and back, in place.
func deltaBytes(v []byte) []byte {
	prev := byte(0)
	for i, x := range v {
		v[i] = x - prev
		prev = x
	}
	return v
}

func undelta(v []byte) {
	prev := byte(0)
	for i, d := range v {
		v[i] = decodeDelta8(prev, int8(d))
		prev = v[i]
	}
}

// hybBlock is a block of a classic cell as decoded (for -blockmap): its
// corner and side; two: of two tones.
type hybBlock struct {
	x, y, s int32
	two     bool
}

// hybridDecodePlane decodes the classic cells of tiles t0 to t1 of a plane
// from its streams into rec; blocks (nil: not kept) gets their blocks.
func hybridDecodePlane(st [hybStreams][]byte, rec []byte, w int, masks []uint64, t0, t1, macro, small int, halfMask, contrast, ctxMask, ctxSecond bool, blocks *[]hybBlock) error {
	sizeR, typeR, patR := newBitReader(st[0]), newBitReader(st[1]), newBitReader(st[2])
	var maskD *ctxDecoder
	var maskM *glyphMaskModel
	var cellMap *glyphCellMap
	if ctxMask {
		maskD, maskM = newCtxDecoder(st[2]), newGlyphMaskModel()
		cellMap = newGlyphCellMap(w, t0, t1, (w+bsm3Tile-1)/bsm3Tile)
	}
	var vc *glyphValCoder
	if ctxMask {
		vc = newGlyphValCoder(st[3], st[5], 0, rec, w, masks, t0, t1, (w+bsm3Tile-1)/bsm3Tile)
	}
	fg, bg := st[3], st[4]
	if !contrast {
		undelta(bg)
	}
	fi, bi := 0, 0
	prevF := byte(0)
	M, S := macro, small
	tilesX := (w + bsm3Tile - 1) / bsm3Tile
	for t := t0; t < t1; t++ {
		tx, ty := (t%tilesX)*bsm3Tile, (t/tilesX)*bsm3Tile
		for m := masks[t]; m != 0; m &= m - 1 {
			c := bits.TrailingZeros64(m)
			const n = bsm3Tile / bsm4HybridSide
			x, y := tx+(c%n)*bsm4HybridSide, ty+(c/n)*bsm4HybridSide
			for my := y; my < y+bsm4HybridSide; my += M {
				for mx := x; mx < x+bsm4HybridSide; mx += M {
					bs := M
					if M > S {
						big, err := sizeR.readBit()
						if err != nil {
							return err
						}
						if !big {
							bs = S
						}
					}
					for by := my; by < my+M; by += bs {
						for bx := mx; bx < mx+M; bx += bs {
							pat := false
							if bs > 1 {
								p, err := typeR.readBit()
								if err != nil {
									return err
								}
								pat = p
							}
							var f, b byte
							if vc != nil {
								f = vc.code(0, bx, by, bs)
							} else {
								if fi >= len(fg) {
									return errCtxStream
								}
								f = prevF + fg[fi]
								prevF = f
								fi++
							}
							var mask uint64
							if pat && ctxSecond {
								b = vc.codeSecond(f, 0, bs)
							} else if pat {
								if bi >= len(bg) {
									return errCtxStream
								}
								b = bg[bi]
								if contrast {
									b = f - b
								}
								bi++
							}
							if pat {
								half := halfMask && bs >= 4
								n := bs * bs
								if half {
									n /= 4
								}
								if maskD != nil {
									mask = maskM.code(&symCoder{d: maskD}, 0, n, cellMap.nb(bx, by))
									if bs == 8 && n == 16 {
										cellMap.set(bx/8, by/8, int32(mask))
									}
								}
								for k := n; maskD == nil && k > 0; {
									c := min(8, k)
									v, err := patR.readBits(uint8(c))
									if err != nil {
										return err
									}
									mask = mask<<c | uint64(v)
									k -= c
								}
								if half {
									mask = expandHalfMask(mask, bs)
								}
							}
							drawHybBlock(rec, w, bx, by, bs, f, b, pat, mask)
							if blocks != nil {
								*blocks = append(*blocks, hybBlock{int32(bx), int32(by), int32(bs), pat})
							}
						}
					}
				}
			}
		}
	}
	if vc != nil && (vc.bad || vc.pos != len(vc.buf) || vc.cd.err() != nil) {
		return errCtxStream
	}
	return nil
}

// hybridGroups splits the tiles into groups of whole tile rows that are
// coded apart (in parallel): about one per 8192 cells, at most 32. It
// returns the first tile of each group and the end.
func hybridGroups(masks []uint64, w, h int) []int {
	tilesX, tilesY := (w+bsm3Tile-1)/bsm3Tile, (h+bsm3Tile-1)/bsm3Tile
	cells := 0
	for _, m := range masks {
		cells += bits.OnesCount64(m)
	}
	g := max(1, min(tilesY, 32, cells/8192))
	out := make([]int, g+1)
	for i := range out {
		out[i] = i * tilesY / g * tilesX
	}
	return out
}

// encodeHybridLayer codes the classic layer of the cells in masks for the
// planes (luma, then the joint chroma planes), drawing them into recs, and
// returns it: the macroblock and small block sides, then the streams (the
// masks as 8 bytes a tile, then each plane's), each as its length, its
// packed length, its method (0 raw, 1 byte range) and its bytes.
// The third header byte has flags 1: half masks, 2: compact framing,
// 4: implied flat-chroma streams, 8: second levels stored as f-b.
// Flags 4 and 8 require compact framing; older layouts remain readable.
// 16: masks and first values context coded; 32: second levels too (as level
// steps below the first, with it in the first values' coder; requires 8).
func encodeHybridLayer(masks []uint64, planes, recs [][]byte, w, h, q int, solidLuma float64, halfMask, flatChroma, compact, ctxSecond bool, blocks [2]int, parallel bool) []byte {
	g := hybridClassicAt(q)
	if validHybBlocks(blocks[0], blocks[1]) {
		// Encoder.HybridBlocks: the blocks' sides set.
		g.macro, g.small = blocks[0], blocks[1]
	}
	g.lambda = solidLuma * float64(g.step[0]*g.step[0])
	g.halfMask, g.flatChroma, g.compact = halfMask, flatChroma, compact
	g.ctxMask = true
	g.ctxSecond = ctxSecond && compact
	groups := hybridGroups(masks, w, h)
	ng := len(groups) - 1
	streams := make([][]byte, 1+hybStreams*len(planes)*ng)
	if !compact {
		mb := make([]byte, 8*len(masks))
		for t, m := range masks {
			binary.LittleEndian.PutUint64(mb[8*t:], m)
		}
		streams[0] = mb
	}
	runParallel(len(planes)*ng, parallel, func(i int) {
		k, gi := i/ng, i%ng
		st := hybridEncodePlane(planes[k], recs[k], w, h, masks, groups[gi], groups[gi+1], &g, k)
		copy(streams[1+hybStreams*i:], st[:])
	})
	packed := make([][]byte, len(streams))
	runParallel(len(streams), parallel, func(i int) {
		if len(streams[i]) > 5 {
			if p := encodeByteRangeInto(make([]byte, 0, len(streams[i])+64), streams[i]); len(p) < len(streams[i]) {
				packed[i] = p
			}
		}
	})
	// Reserve the final size once; avoid copying a multi-megabyte layer
	// through successively larger append buffers.
	capacity := 3 + len(streams)*20 + len(masks)*8 + 16
	for i, st := range streams {
		if packed[i] != nil {
			capacity += len(packed[i])
		} else {
			capacity += len(st)
		}
	}
	out := make([]byte, 3, capacity)
	out[0], out[1] = byte(g.macro), byte(g.small)
	out[2] = byte(b2u(g.halfMask) | b2u(compact)<<1 | b2u(g.ctxMask)<<4 | b2u(g.ctxSecond)<<5)
	if compact {
		out[2] |= 8
		if flatChroma {
			out[2] |= 4
		}
	}
	if compact {
		// The cells by a bit each in contexts of their left and top
		// cells; each stream as its packed length and method in one
		// number, the unpacked length only when packed.
		cells := encodeCellFlags(masks, w, h)
		out = binary.AppendUvarint(out, uint64(len(cells)))
		out = append(out, cells...)
		statPart("cell map", len(cells))
		kinds := [hybStreams]string{"block sizes", "two-tone flags", "masks", "first values", "second values", "first values (context)"}
		for i, s := range streams[1:] {
			if p := packed[i+1]; p != nil {
				statPart(kinds[i%hybStreams], len(p))
			} else {
				statPart(kinds[i%hybStreams], len(s))
			}
			if p := packed[i+1]; p != nil {
				out = binary.AppendUvarint(out, uint64(len(p))<<1|1)
				out = binary.AppendUvarint(out, uint64(len(s)))
				out = append(out, p...)
			} else {
				out = binary.AppendUvarint(out, uint64(len(s))<<1)
				out = append(out, s...)
			}
		}
		return out
	}
	for i, s := range streams {
		out = binary.AppendUvarint(out, uint64(len(s)))
		if packed[i] != nil {
			out = binary.AppendUvarint(out, uint64(len(packed[i])))
			out = append(out, 1)
			out = append(out, packed[i]...)
		} else {
			out = binary.AppendUvarint(out, uint64(len(s)))
			out = append(out, 0)
			out = append(out, s...)
		}
	}
	return out
}

// decodeHybridLayer decodes the classic layer data of a w x h image with
// the given number of planes into recs and returns the tiles' cells.
func decodeHybridLayer(data []byte, recs [][]byte, w, h int, parallel bool) ([]uint64, error) {
	return decodeHybridLayerRGB(data, recs, w, h, parallel, nil, nil)
}

// decodeHybridLayerRGB is decodeHybridLayer; a layer of our cell colour
// coder in RGB also leaves its exact colours in rgb.
func decodeHybridLayerRGB(data []byte, recs [][]byte, w, h int, parallel bool, rgb *[3][]byte, blocks *[]hybBlock) ([]uint64, error) {
	if len(data) >= 3 && data[2] == 64 {
		return decodeCellColours(data, recs, w, h, parallel, rgb)
	}
	if len(data) < 3 || data[2] > 63 || data[2]&12 != 0 && data[2]&2 == 0 || data[2]&32 != 0 && data[2]&24 != 24 {
		return nil, fmt.Errorf("bsm4: truncated classic layer")
	}
	flatChroma, contrast, ctxMask, ctxSecond := data[2]&4 != 0, data[2]&8 != 0, data[2]&16 != 0, data[2]&32 != 0
	macro, small, halfMask, compact := int(data[0]), int(data[1]), data[2]&1 != 0, data[2]&2 != 0
	if !validHybBlocks(macro, small) {
		return nil, fmt.Errorf("bsm4: invalid classic layer")
	}
	tilesX, tilesY := (w+bsm3Tile-1)/bsm3Tile, (h+bsm3Tile-1)/bsm3Tile
	var masks []uint64
	var groups []int
	type stream struct {
		n      int
		method byte
		src    []byte
	}
	var streams []stream
	pos := 3
	if compact {
		n, k := binary.Uvarint(data[pos:])
		if k <= 0 || n > uint64(len(data)-pos-k) {
			return nil, fmt.Errorf("bsm4: truncated classic layer")
		}
		pos += k
		var err error
		if masks, err = decodeCellFlags(data[pos:pos+int(n)], w, h); err != nil {
			return nil, err
		}
		pos += int(n)
		groups = hybridGroups(masks, w, h)
		streams = make([]stream, 1+hybStreams*len(recs)*(len(groups)-1))
		for i := 1; i < len(streams); i++ {
			v, k := binary.Uvarint(data[pos:])
			if k <= 0 {
				return nil, fmt.Errorf("bsm4: truncated classic layer")
			}
			pos += k
			stored, method, raw := v>>1, byte(v&1), v>>1
			if method == 1 {
				if raw, k = binary.Uvarint(data[pos:]); k <= 0 || raw > uint64(2*w*h+16) {
					return nil, fmt.Errorf("bsm4: invalid classic layer")
				}
				pos += k
			}
			if stored > uint64(len(data)-pos) {
				return nil, fmt.Errorf("bsm4: truncated classic layer")
			}
			streams[i] = stream{int(raw), method, data[pos : pos+int(stored)]}
			pos += int(stored)
		}
	}
	for i := 0; !compact && (i == 0 || i < len(streams)); i++ {
		n, k := binary.Uvarint(data[pos:])
		if k <= 0 || n > uint64(2*w*h+16) {
			return nil, fmt.Errorf("bsm4: invalid classic layer")
		}
		pos += k
		stored, k := binary.Uvarint(data[pos:])
		if k <= 0 || stored > uint64(len(data)-pos-k) || pos+k >= len(data) {
			return nil, fmt.Errorf("bsm4: truncated classic layer")
		}
		pos += k
		method := data[pos]
		pos++
		if int(stored) > len(data)-pos || method > 1 || method == 0 && stored != n {
			return nil, fmt.Errorf("bsm4: invalid classic layer")
		}
		st := stream{int(n), method, data[pos : pos+int(stored)]}
		pos += int(stored)
		if i > 0 {
			streams[i] = st
			continue
		}
		// The masks first: they give the groups and so the streams.
		if st.n != 8*tilesX*tilesY {
			return nil, fmt.Errorf("bsm4: invalid classic layer")
		}
		var err error
		if masks, err = hybridMasksOf(st.src, st.method, st.n, w, h); err != nil {
			return nil, err
		}
		groups = hybridGroups(masks, w, h)
		streams = make([]stream, 1+hybStreams*len(recs)*(len(groups)-1))
	}
	if pos != len(data) {
		return nil, fmt.Errorf("bsm4: invalid classic layer")
	}
	raw := make([][]byte, len(streams))
	errs := make([]error, len(streams))
	runParallel(len(streams)-1, parallel, func(i int) {
		s := streams[i+1]
		if s.method == 0 {
			// Only legacy second levels are undelta'd in place.
			if i%hybStreams == 4 && !contrast {
				raw[i+1] = append([]byte(nil), s.src...)
			} else {
				raw[i+1] = s.src
			}
			return
		}
		raw[i+1] = make([]byte, s.n)
		errs[i+1] = decodeByteRangeInto(raw[i+1], s.src)
	})
	for _, err := range errs {
		if err != nil {
			return nil, err
		}
	}
	ng := len(groups) - 1
	if blocks != nil {
		parallel = false // the luma's blocks kept in order, one slice
	}
	runParallel(len(recs)*ng, parallel, func(i int) {
		k, gi := i/ng, i%ng
		var st [hybStreams][]byte
		copy(st[:], raw[1+hybStreams*i:])
		if flatChroma && k > 0 {
			errs[i] = hybridDecodeFlat(st, recs[k], w, masks, groups[gi], groups[gi+1], macro, ctxMask)
		} else {
			b := blocks
			if k > 0 {
				b = nil
			}
			errs[i] = hybridDecodePlane(st, recs[k], w, masks, groups[gi], groups[gi+1], macro, small, halfMask, contrast, ctxMask, ctxSecond, b)
		}
	})
	for _, err := range errs[:len(recs)*ng] {
		if err != nil {
			return nil, err
		}
	}
	return masks, nil
}

// encodeCellFlags codes the classic cells (8x8 cells inside the image, in
// raster order) a bit each in contexts of their left and top cells.
func encodeCellFlags(masks []uint64, w, h int) []byte {
	statsCat = statCells
	e := newCtxEncoder(nil)
	forCellGrid(masks, w, h, func(m *bitModel, v uint32) uint32 {
		e.encode(m, v)
		return v
	})
	return e.finish()
}

// decodeCellFlags decodes the tiles' classic cells.
func decodeCellFlags(src []byte, w, h int) ([]uint64, error) {
	d := newCtxDecoder(src)
	tilesX, tilesY := (w+bsm3Tile-1)/bsm3Tile, (h+bsm3Tile-1)/bsm3Tile
	masks := make([]uint64, tilesX*tilesY)
	forCellGrid(masks, w, h, func(m *bitModel, _ uint32) uint32 { return d.decode(m) })
	return masks, d.err()
}

// forCellGrid visits the cells inside the image in raster order: code gets
// the cell's model and its flag (encoder) and returns the flag, which is
// set in masks.
func forCellGrid(masks []uint64, w, h int, code func(m *bitModel, v uint32) uint32) {
	const s, n = bsm4HybridSide, bsm3Tile / bsm4HybridSide
	cw, chh := w/s, h/s
	tilesX := (w + bsm3Tile - 1) / bsm3Tile
	var models [4]bitModel
	resetBitModels(models[:])
	prev := make([]byte, cw) // the row above
	for cy := 0; cy < chh; cy++ {
		left := byte(0)
		for cx := 0; cx < cw; cx++ {
			t := (cy/n)*tilesX + cx/n
			b := uint(cy%n*n + cx%n)
			v := uint32(masks[t] >> b & 1)
			v = code(&models[left+2*prev[cx]], v)
			if v != 0 {
				masks[t] |= 1 << b
			} else {
				masks[t] &^= 1 << b
			}
			left, prev[cx] = byte(v), byte(v)
		}
	}
}

// hybridMasksOf unpacks the tiles' classic cells (8 bytes a tile, packed
// by method) and checks that they lie inside the w x h image.
func hybridMasksOf(src []byte, method byte, size, w, h int) ([]uint64, error) {
	tilesX := (w + bsm3Tile - 1) / bsm3Tile
	raw := src
	if method != 0 {
		raw = make([]byte, size)
		if err := decodeByteRangeInto(raw, src); err != nil {
			return nil, err
		}
	}
	masks := make([]uint64, size/8)
	const s, n = bsm4HybridSide, bsm3Tile / bsm4HybridSide
	for t := range masks {
		m := binary.LittleEndian.Uint64(raw[8*t:])
		tx, ty := (t%tilesX)*bsm3Tile, (t/tilesX)*bsm3Tile
		for r := m; r != 0; r &= r - 1 {
			b := bits.TrailingZeros64(r)
			if tx+(b%n+1)*s > w || ty+(b/n+1)*s > h {
				return nil, fmt.Errorf("bsm4: classic cell outside the image")
			}
		}
		masks[t] = m
	}
	return masks, nil
}

// classicCell pastes the classic cell at (x, y), a node at depth, from the
// classic layer into the tree's planes.
func (c *bsm3Coder) classicCell(x, y, depth int) error {
	c.lastIdx = pasteCell(c.ch, x, y, depth, &c.blocks, c.sc.d != nil)
	for _, j := range c.joint {
		j.lastIdx = pasteCell(j.ch, x, y, depth, &j.blocks, c.sc.d != nil)
	}
	return nil
}

// pasteCell takes the cell at (x, y), drawn into ch's reconstruction by the
// classic layer, as a leaf at depth and returns the level nearest its mean;
// the decoder also keeps it as a block drawn as decoded.
func pasteCell(ch *bsm3Channel, x, y, depth int, blocks *[]bsm4Block, dec bool) int {
	const s = bsm4HybridSide
	sz := uint8(depth + 1)
	sum := 0
	for py := y; py < y+s; py++ {
		o := py*ch.w + x
		for i, v := range ch.rec[o : o+s] {
			sum += int(v)
			ch.size[o+i] = sz
		}
	}
	mean := byte((sum + s*s/2) / (s * s))
	if dec {
		*blocks = append(*blocks, bsm4Block{x: int32(x), y: int32(y), w: s, h: s, v: mean, btc: true})
	}
	return int(ch.lv.near[mean])
}

// In the compact flat-chroma layout every macroblock is solid. Its size,
// type, mask and second value are implied, so only the first-value stream
// is built. The mean and quantization are identical to encodeChannelBlockBits.
func hybridEncodeFlat(plane, rec []byte, w int, masks []uint64, t0, t1, side, step int) [hybStreams][]byte {
	cells := 0
	for _, m := range masks[t0:t1] {
		cells += bits.OnesCount64(m)
	}
	values := make([]byte, 0, cells*64/(side*side))
	tilesX := (w + bsm3Tile - 1) / bsm3Tile
	prev := byte(0)
	vc := newGlyphValCoder(nil, nil, step, rec, w, masks, t0, t1, tilesX)
	for t := t0; t < t1; t++ {
		tx, ty := t%tilesX*bsm3Tile, t/tilesX*bsm3Tile
		for m := masks[t]; m != 0; m &= m - 1 {
			c := bits.TrailingZeros64(m)
			x, y := tx+c%8*8, ty+c/8*8
			for by := y; by < y+8; by += side {
				for bx := x; bx < x+8; bx += side {
					sum := 0
					for py := by; py < by+side; py++ {
						for _, v := range plane[py*w+bx : py*w+bx+side] {
							sum += int(v)
						}
					}
					v := quantizeLevel(byte(sum/(side*side)), step)
					values = append(values, v-prev)
					prev = v
					if vc != nil {
						vc.code(v, bx, by, side)
					}
					drawHybBlock(rec, w, bx, by, side, v, v, false, 0)
				}
			}
		}
	}
	var ctxVals []byte
	if vc != nil {
		values, ctxVals = vc.buf, vc.ctxBytes()
	}
	return [hybStreams][]byte{nil, nil, nil, values, nil, ctxVals}
}

func hybridDecodeFlat(st [hybStreams][]byte, rec []byte, w int, masks []uint64, t0, t1, side int, ctxValues bool) error {
	for _, i := range []int{0, 1, 2, 4} {
		if len(st[i]) != 0 {
			return errCtxStream
		}
	}
	if !ctxValues && len(st[5]) != 0 {
		return errCtxStream
	}
	values, i, prev := st[3], 0, byte(0)
	tilesX := (w + bsm3Tile - 1) / bsm3Tile
	var vc *glyphValCoder
	if ctxValues {
		vc = newGlyphValCoder(values, st[5], 0, rec, w, masks, t0, t1, tilesX)
	}
	for t := t0; t < t1; t++ {
		tx, ty := t%tilesX*bsm3Tile, t/tilesX*bsm3Tile
		for m := masks[t]; m != 0; m &= m - 1 {
			c := bits.TrailingZeros64(m)
			x, y := tx+c%8*8, ty+c/8*8
			for by := y; by < y+8; by += side {
				for bx := x; bx < x+8; bx += side {
					var v byte
					if vc != nil {
						v = vc.code(0, bx, by, side)
					} else {
						if i >= len(values) {
							return errCtxStream
						}
						v = prev + values[i]
						prev = v
						i++
					}
					drawHybBlock(rec, w, bx, by, side, v, v, false, 0)
				}
			}
		}
	}
	if vc == nil && i != len(values) || vc != nil && (vc.bad || vc.pos != len(vc.buf) || vc.cd.err() != nil) {
		return errCtxStream
	}
	return nil
}
