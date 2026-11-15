package classic

import (
	"bytes"
	"encoding/binary"
	"fmt"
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

// bsm4HybridAt is the noise threshold at quality q.
func bsm4HybridAt(q int) float64 {
	t := float64(max(0, min(99, q))) / 99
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
	any := false
	for j := j0; j <= min(j1, n-1); j++ {
		for i := i0; i <= min(i1, n-1); i++ {
			if c.noisyCells>>(j*n+i)&1 != 0 {
				any = true
			}
		}
	}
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
	var out []bool
	for _, d := range dirs {
		if ok(d) {
			out = append(out, d)
		}
	}
	switch {
	case len(out) == len(dirs):
		return dirs
	case len(out) == 0:
		return nil
	}
	return splitDirChoices[b2i(out[0])]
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

// noisyBlock reports whether the s x s luma block's variance left after the
// 3x3 smoothing is at least hf of its variance.
func noisyBlock(src, smooth []byte, W, x, y, s int, hf float64) bool {
	var sum, ss, r int64
	for py := y; py < y+s; py++ {
		row, sm := src[py*W+x:py*W+x+s], smooth[py*W+x:py*W+x+s]
		for i, v := range row {
			d := int64(v) - int64(sm[i])
			sum, ss, r = sum+int64(v), ss+int64(v)*int64(v), r+d*d
		}
	}
	n := int64(s * s)
	vr := ss*n - sum*sum // n² times the variance
	return vr > 0 && float64(r*n) >= hf*float64(vr)
}

// hybridClassic is the classic mode's geometry and limits at a quality:
// macroblock and small block sides, the spread a macroblock stays whole
// below, and per plane the level step and the spread below which a chroma
// block is solid.
type hybridClassic struct {
	macro, small int
	spread       int32
	step, solid  [3]int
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
// and the second values of two-tone blocks (bytes, as deltas).
const hybStreams = 5

// hybridEncodePlane codes the classic cells of tiles t0 to t1 of plane k as
// the classic mode does into hybStreams streams and draws them into rec.
func hybridEncodePlane(plane, rec []byte, w, h int, masks []uint64, t0, t1 int, g *hybridClassic, k int) [hybStreams][]byte {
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
	var sizeB, typeB, patB bytes.Buffer
	sizeB.Grow(cells*macros/8 + 1)
	typeB.Grow(cells*patBlocks/8 + 1)
	patB.Grow(cells*8 + 1)
	sizeW, typeW, patW := newBitWriter(&sizeB), newBitWriter(&typeB), newBitWriter(&patB)
	fg, bg := make([]byte, cells*smalls), make([]byte, cells*patBlocks)
	fi, bi := 0, 0
	step, solid := g.step[k], g.solid[k]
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
						big := int32(hi)-int32(lo) < blockSpread(g.spread, mx, my)
						sizeW.writeBit(big)
						if !big {
							bs = S
						}
					}
					for by := my; by < my+M; by += bs {
						for bx := mx; bx < mx+M; bx += bs {
							f, b, pat, mask, _ := encodeChannelBlockBits(plane, w, h, bx, by, bs, bs, step, solid)
							if bs > 1 {
								typeW.writeBit(pat)
							}
							fg[fi] = f
							fi++
							if pat {
								bg[bi] = b
								bi++
								patW.writeBits(mask, uint8(bs*bs))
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
	return [hybStreams][]byte{sizeB.Bytes(), typeB.Bytes(), patB.Bytes(), deltaBytes(fg[:fi]), deltaBytes(bg[:bi])}
}

// drawHybBlock draws a classic block: f, or where the mask (raster order,
// first pixel highest) is set f and elsewhere b.
func drawHybBlock(rec []byte, w, x, y, bs int, f, b byte, pat bool, mask uint64) {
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
		v[i] = byte(encodeDelta8(prev, x))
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

// hybridDecodePlane decodes the classic cells of tiles t0 to t1 of a plane
// from its streams into rec.
func hybridDecodePlane(st [hybStreams][]byte, rec []byte, w int, masks []uint64, t0, t1, macro, small int) error {
	sizeR, typeR, patR := newBitReader(st[0]), newBitReader(st[1]), newBitReader(st[2])
	fg, bg := st[3], st[4]
	undelta(fg)
	undelta(bg)
	fi, bi := 0, 0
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
							if fi >= len(fg) {
								return errCtxStream
							}
							f, b := fg[fi], byte(0)
							fi++
							var mask uint64
							if pat {
								if bi >= len(bg) {
									return errCtxStream
								}
								b = bg[bi]
								bi++
								for k := bs * bs; k > 0; {
									c := min(8, k)
									v, err := patR.readBits(uint8(c))
									if err != nil {
										return err
									}
									mask = mask<<c | uint64(v)
									k -= c
								}
							}
							drawHybBlock(rec, w, bx, by, bs, f, b, pat, mask)
						}
					}
				}
			}
		}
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
func encodeHybridLayer(masks []uint64, planes, recs [][]byte, w, h, q int, parallel bool) []byte {
	g := hybridClassicAt(q)
	groups := hybridGroups(masks, w, h)
	ng := len(groups) - 1
	streams := make([][]byte, 1+hybStreams*len(planes)*ng)
	mb := make([]byte, 8*len(masks))
	for t, m := range masks {
		binary.LittleEndian.PutUint64(mb[8*t:], m)
	}
	streams[0] = mb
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
	out := []byte{byte(g.macro), byte(g.small)}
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
	if len(data) < 2 {
		return nil, fmt.Errorf("bsm4: truncated classic layer")
	}
	macro, small := int(data[0]), int(data[1])
	if !(macro == 8 && small == 4 || macro == 4 && small == 2 || macro == 2 && small == 1) {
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
	pos := 2
	for i := 0; i == 0 || i < len(streams); i++ {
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
			raw[i+1] = append([]byte(nil), s.src...)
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
