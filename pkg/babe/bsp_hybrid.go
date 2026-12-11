package babe

import (
	"bytes"
	"encoding/binary"
	"fmt"
	"math"
	"math/bits"
)

// hybrid BSP1 (Encoder.hybrid). Noisy 8x8 cells are coded by the block
// mode itself, in a layer of their own ahead of the tree: every plane at
// full resolution in the block macroblocks of the quality (8/4, 4/2 or
// 2/1 pixels, whole when their spread is small, else small blocks), each
// block solid or two-tone (two values and a mask), in plain bit and byte
// streams packed by the byte range coder. The tree is planned and coded
// around the cells without any symbols for them: a node holding cells
// always splits (no flag), one cutting a cell is impossible, and one equal
// to a cell pastes the block pixels.
//
// The layer is drawn straight into the planes' reconstructions first (the
// planes in parallel), then the tree is coded; a pasted cell is drawn as
// decoded, with its mean as the level the neighbours' gradients meet.

const bspHybridSide = 8 // the side of a block cell

// The relation of a block to the tile's block cells.
const (
	cellNone    = iota // no block cell in it
	cellCovers         // it holds whole block cells
	cellExact          // it is a block cell
	cellPartial        // it cuts a block cell
)

// cellRel tells how the block (x, y, w, h) of the current tile relates to
// its block cells.
func (c *bspCoder) cellRel(x, y, w, h int) int {
	if c.noisyCells == 0 {
		return cellNone
	}
	const s, n = bspHybridSide, bspTile / bspHybridSide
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

// feasibleDirs are the split directions of the block that cut no block
// cell.
func (c *bspCoder) feasibleDirs(x, y, w, h int) []bool {
	dirs := splitDirs(w, h)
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
	// At least one cut: a half of 16 or more lies on the 8 grid, and a
	// block within a block cell is that cell's (cellRel, before).
	if count == len(dirs) {
		return dirs
	}
	return splitDirChoices[b2i(first)]
}

// hybridMasksShare marks the share (0 to 1) of the cells hybridMasks can
// choose (those its split test passes), the noisiest first: the quality
// sets how many cells the block layer takes instead of a noise threshold
// (the blend's).
func hybridMasksShare(src, smooth []byte, w, h int, splitT, splitD, share float64, parallel bool) []uint64 {
	const s, n = bspHybridSide, bspTile / bspHybridSide
	tilesX, tilesY := (w+bspTile-1)/bspTile, (h+bspTile-1)/bspTile
	masks := make([]uint64, tilesX*tilesY) // share above 0 (the caller's)
	f := bspSplitFactor(s * s)
	ratio := make([]float64, tilesX*tilesY*n*n) // the noise share; -1: no candidate
	runParallel(tilesY, parallel, func(ty int) {
		for tx := 0; tx < tilesX; tx++ {
			for j := 0; j < n; j++ {
				for i := 0; i < n; i++ {
					k := (ty*tilesX+tx)*n*n + j*n + i
					ratio[k] = -1
					x, y := tx*bspTile+i*s, ty*bspTile+j*s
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
		lo = nthFloat(cand, len(cand)-take)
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

// hybridBlock is the block mode's geometry and limits at a quality:
// macroblock and small block sides, the spread a macroblock stays whole
// below, and per plane the level step and the spread below which a chroma
// block is solid.
type hybridBlock struct {
	macro, small int
	spread       int32
	step, solid  [3]int
}

func b2u(b bool) uint32 {
	if b {
		return 1
	}
	return 0
}

// validHybBlocks reports whether the layer's block sides can be coded.
func validHybBlocks(macro, small int) bool {
	return (macro == 2 || macro == 4 || macro == 8) && small >= 1 && small <= macro && macro%small == 0
}

func hybridBlockAt(q int) hybridBlock {
	fp := profileForQuality(q)
	var g hybridBlock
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

// The streams of a plane of the block layer: macroblock sizes (bits),
// block types (bits, solid or two-tone), masks (bits), the first values
// and the second values of two-tone blocks (bytes, as deltas in the old
// layout or as f-b contrasts in the compact layout). Flat chroma in the
// new compact layout needs only stream 3; the other streams are empty.
const hybStreams = 6 // the sixth: context-coded first values of blocks of 4 and more

// hybridEncodePlane codes the block cells of tiles t0 to t1 of plane k as
// the block mode does into hybStreams streams and draws them into rec.
func hybridEncodePlane(plane, rec []byte, w, h int, masks []uint64, t0, t1 int, g *hybridBlock, k int) [hybStreams][]byte {
	M, S := g.macro, g.small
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
	var sizeB, typeB bytes.Buffer
	sizeB.Grow(cells*macros/8 + 1)
	typeB.Grow(cells*patBlocks/8 + 1)
	sizeW, typeW := newBitWriter(&sizeB), newBitWriter(&typeB)
	maskE, maskM := newCtxEncoder(nil), newGlyphMaskModel()
	vc := newGlyphValCoder(nil, nil, g.step[k], rec, w, masks, t0, t1, (w+bspTile-1)/bspTile)
	bg := make([]byte, cells*patBlocks)
	bi := 0
	step, solid := g.step[k], g.solid[k]
	tilesX := (w + bspTile - 1) / bspTile
	for t := t0; t < t1; t++ {
		tx, ty := (t%tilesX)*bspTile, (t/tilesX)*bspTile
		for m := masks[t]; m != 0; m &= m - 1 {
			c := bits.TrailingZeros64(m)
			const n = bspTile / bspHybridSide
			x, y := tx+(c%n)*bspHybridSide, ty+(c/n)*bspHybridSide
			for my := y; my < y+bspHybridSide; my += M {
				for mx := x; mx < x+bspHybridSide; mx += M {
					bs := M
					if M > S {
						lo, hi := byte(255), byte(0)
						for py := my; py < my+M; py++ {
							for _, v := range plane[py*w+mx : py*w+mx+M] {
								lo, hi = min(lo, v), max(hi, v)
							}
						}
						big := int32(hi)-int32(lo) < blockSpread(g.spread, mx, my)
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
								f, b, pat, mask = encodeChannelBlockBits(plane, w, h, bx, by, bs, bs, step, solid)
							}
							if bs > 1 {
								typeW.writeBit(pat)
							}
							vc.code(f, bx, by, bs)
							if pat {
								bg[bi] = f - b
								bi++
								maskM.code(&symCoder{e: maskE}, mask, bs*bs)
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
	second := bg[:bi]
	return [hybStreams][]byte{sizeB.Bytes(), typeB.Bytes(), maskE.finishShort(), vc.buf, second, vc.ctxBytes()}
}

// drawHybBlock draws a block-mode block: f, or where the mask (raster order,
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

// hybridDecodePlane decodes the block cells of tiles t0 to t1 of a plane
// from its streams into rec.
func hybridDecodePlane(st [hybStreams][]byte, rec []byte, w int, masks []uint64, t0, t1, macro, small int) error {
	sizeR, typeR := newBitReader(st[0]), newBitReader(st[1])
	maskD, maskM := newCtxDecoder(st[2]), newGlyphMaskModel()
	vc := newGlyphValCoder(st[3], st[5], 0, rec, w, masks, t0, t1, (w+bspTile-1)/bspTile)
	bg := st[4]
	bi := 0
	M, S := macro, small
	tilesX := (w + bspTile - 1) / bspTile
	for t := t0; t < t1; t++ {
		tx, ty := (t%tilesX)*bspTile, (t/tilesX)*bspTile
		for m := masks[t]; m != 0; m &= m - 1 {
			c := bits.TrailingZeros64(m)
			const n = bspTile / bspHybridSide
			x, y := tx+(c%n)*bspHybridSide, ty+(c/n)*bspHybridSide
			for my := y; my < y+bspHybridSide; my += M {
				for mx := x; mx < x+bspHybridSide; mx += M {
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
							var b byte
							f := vc.code(0, bx, by, bs)
							var mask uint64
							if pat {
								if bi >= len(bg) {
									return errCtxStream
								}
								b = f - bg[bi]
								bi++
							}
							if pat {
								mask = maskM.code(&symCoder{d: maskD}, 0, bs*bs)
							}
							drawHybBlock(rec, w, bx, by, bs, f, b, pat, mask)
						}
					}
				}
			}
		}
	}
	if vc.bad || vc.pos != len(vc.buf) || vc.cd.err() != nil {
		return errCtxStream
	}
	return nil
}

// hybridGroups splits the tiles into groups of whole tile rows that are
// coded apart (in parallel): about one per 8192 cells, at most 32. It
// returns the first tile of each group and the end.
func hybridGroups(masks []uint64, w, h int) []int {
	tilesX, tilesY := (w+bspTile-1)/bspTile, (h+bspTile-1)/bspTile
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

// encodeHybridLayer codes the block cells (masks) of the planes into the
// layer: the block sides, a byte of flags (always 26: compact framing 2,
// second levels stored as f-b 8, masks and first values context coded 16),
// the cells by a bit each in contexts of their left and top cells, then
// each stream as its packed length and method in one number, the unpacked
// length only when packed.
func encodeHybridLayer(masks []uint64, planes, recs [][]byte, w, h, q int, parallel bool) []byte {
	g := hybridBlockAt(q)
	groups := hybridGroups(masks, w, h)
	ng := len(groups) - 1
	streams := make([][]byte, 1+hybStreams*len(planes)*ng)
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
	out[0], out[1], out[2] = byte(g.macro), byte(g.small), 2|8|16
	cells := encodeCellFlags(masks, w, h)
	out = binary.AppendUvarint(out, uint64(len(cells)))
	out = append(out, cells...)
	for i, s := range streams[1:] {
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

// decodeHybridLayerRGB is decodeHybridLayer; a layer of our cell colour
// coder in RGB also leaves its exact colours in rgb.
func decodeHybridLayerRGB(data []byte, recs [][]byte, w, h int, parallel bool, rgb *[3][]byte) ([]uint64, error) {
	if len(data) >= 3 && data[2] == 64 {
		return decodeCellColours(data, recs, w, h, parallel, rgb)
	}
	// The flags are always 26 (encodeHybridLayer); the older layouts (half
	// masks, flat chroma, the masks raw, second levels as they are or
	// context coded) are retired.
	if len(data) < 3 || data[2] != 2|8|16 {
		return nil, fmt.Errorf("bsp: truncated block layer")
	}
	macro, small := int(data[0]), int(data[1])
	if !validHybBlocks(macro, small) {
		return nil, fmt.Errorf("bsp: invalid block layer")
	}
	type stream struct {
		n      int
		method byte
		src    []byte
	}
	pos := 3
	n, k := binary.Uvarint(data[pos:])
	if k <= 0 || n > uint64(len(data)-pos-k) {
		return nil, fmt.Errorf("bsp: truncated block layer")
	}
	pos += k
	masks, err := decodeCellFlags(data[pos:pos+int(n)], w, h)
	if err != nil {
		return nil, err
	}
	pos += int(n)
	groups := hybridGroups(masks, w, h)
	streams := make([]stream, 1+hybStreams*len(recs)*(len(groups)-1))
	for i := 1; i < len(streams); i++ {
		v, k := binary.Uvarint(data[pos:])
		if k <= 0 {
			return nil, fmt.Errorf("bsp: truncated block layer")
		}
		pos += k
		stored, method, raw := v>>1, byte(v&1), v>>1
		if method == 1 {
			if raw, k = binary.Uvarint(data[pos:]); k <= 0 || raw > uint64(2*w*h+16) {
				return nil, fmt.Errorf("bsp: invalid block layer")
			}
			pos += k
		}
		if stored > uint64(len(data)-pos) {
			return nil, fmt.Errorf("bsp: truncated block layer")
		}
		streams[i] = stream{int(raw), method, data[pos : pos+int(stored)]}
		pos += int(stored)
	}
	if pos != len(data) {
		return nil, fmt.Errorf("bsp: invalid block layer")
	}
	raw := make([][]byte, len(streams))
	errs := make([]error, len(streams))
	runParallel(len(streams)-1, parallel, func(i int) {
		s := streams[i+1]
		if s.method == 0 {
			raw[i+1] = s.src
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
	runParallel(len(recs)*ng, parallel, func(i int) {
		k, gi := i/ng, i%ng
		var st [hybStreams][]byte
		copy(st[:], raw[1+hybStreams*i:])
		errs[i] = hybridDecodePlane(st, recs[k], w, masks, groups[gi], groups[gi+1], macro, small)
	})
	for _, err := range errs[:len(recs)*ng] {
		if err != nil {
			return nil, err
		}
	}
	return masks, nil
}

// encodeCellFlags codes the block cells (8x8 cells inside the image, in
// raster order) a bit each in contexts of their left and top cells.
func encodeCellFlags(masks []uint64, w, h int) []byte {
	e := newCtxEncoder(nil)
	forCellGrid(masks, w, h, func(m *bitModel, v uint32) uint32 {
		e.encode(m, v)
		return v
	})
	return e.finish()
}

// decodeCellFlags decodes the tiles' block cells.
func decodeCellFlags(src []byte, w, h int) ([]uint64, error) {
	d := newCtxDecoder(src)
	tilesX, tilesY := (w+bspTile-1)/bspTile, (h+bspTile-1)/bspTile
	masks := make([]uint64, tilesX*tilesY)
	forCellGrid(masks, w, h, func(m *bitModel, _ uint32) uint32 { return d.decode(m) })
	return masks, d.err()
}

// forCellGrid visits the cells inside the image in raster order: code gets
// the cell's model and its flag (encoder) and returns the flag, which is
// set in masks.
func forCellGrid(masks []uint64, w, h int, code func(m *bitModel, v uint32) uint32) {
	const s, n = bspHybridSide, bspTile / bspHybridSide
	cw, chh := w/s, h/s
	tilesX := (w + bspTile - 1) / bspTile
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

// blockCell pastes the block cell at (x, y), a node at depth, from the
// block layer into the tree's planes.
func (c *bspCoder) blockCell(x, y, depth int) error {
	c.lastIdx = pasteCell(c.ch, x, y, depth, &c.blocks, c.sc.d != nil || c.keepBlocks)
	for _, j := range c.joint {
		j.lastIdx = pasteCell(j.ch, x, y, depth, &j.blocks, c.sc.d != nil || c.keepBlocks)
	}
	return nil
}

// pasteCell takes the cell at (x, y), drawn into ch's reconstruction by the
// block layer, as a leaf at depth and returns the level nearest its mean;
// the decoder also keeps it as a block drawn as decoded.
func pasteCell(ch *bspChannel, x, y, depth int, blocks *[]bspBlock, dec bool) int {
	x, y, sw, sh := ch.own(x, y, bspHybridSide, bspHybridSide)
	sz := uint8(depth + 1)
	sum := 0
	for py := y; py < y+sh; py++ {
		o := py*ch.w + x
		for i, v := range ch.rec[o : o+sw] {
			sum += int(v)
			ch.size[o+i] = sz
		}
	}
	mean := byte((sum + sw*sh/2) / (sw * sh))
	if dec {
		*blocks = append(*blocks, bspBlock{x: int32(x), y: int32(y), w: uint8(sw), h: uint8(sh), v: mean, btc: true})
	}
	return int(ch.lv.near[mean])
}
