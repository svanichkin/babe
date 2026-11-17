package classic

import (
	"encoding/binary"
	"sync"
)

// Context-coded masks of the classic payload (method 22, Encoder.ClassicMask):
// the mask stream of a channel coded bit by bit, each bit in the context of
// its place in the (sub)mask and of the four pixels left, above, above-left
// and above-right of it (one, zero or unknown: outside the band, not yet
// coded or in a block without a mask), from the glyph masks' learnt starting
// probabilities. A one is a pixel at least its block's mean, so the masks of
// neighbouring blocks agree along edges. The block layout comes from the
// channel's size and type streams, so the decoder unpacks this stream after
// those two. Bands of macroblock rows (about 64K pixels each, the stripes
// in the last) are coded independently, in parallel: the stream holds the
// coded length of every band but the last, then the bands.

const methodCtxMask = 22

// cmaskModels holds the models: [size class][position][left, top,
// top-left, top-right; three states each].
type cmaskModels [4][16][81]bitModel

var cmaskInit = func() *cmaskModels {
	m := &cmaskModels{}
	for g := range m {
		for p := range m[g] {
			for c := range m[g][p] {
				m[g][p][c] = bitModel{prob: 1 << 15}
				if g != 0 && g != 2 {
					continue
				}
				// The glyph masks' starting probabilities, unknown read as zero.
				k := 0
				for i, s := range [4]int{c % 3, c / 3 % 3, c / 9 % 3, c / 27} {
					if s == 2 {
						k |= 1 << i
					}
				}
				m[g][p][c] = bitModel{prob: glyphMaskInit[g/2][p%(4+12*(g/2))][k], n: glyphMaskTrust}
			}
		}
	}
	return m
}()

// cmaskBands is the number of bands and macroblock rows a band.
func cmaskBands(h payloadHeader) (int, int) {
	rows := h.fullH / h.macro
	if rows == 0 {
		return 1, 1
	}
	n := min(max(h.w4*h.h4>>16, 1), 64, rows)
	per := (rows + n - 1) / n
	return (rows + per - 1) / per, per
}

// cmaskWalk visits the blocks of macroblock rows r0..r1-1 (with stripes the
// right and bottom stripes after them) from block count and mask bit pos,
// calling fn for every block with a mask; it returns the count and pos after.
func cmaskWalk(h payloadHeader, sizes, types []byte, blocks, count, pos, r0, r1 int, stripes bool, fn func(x, y, side, pos int)) (int, int, bool) {
	bitAt := func(b []byte, i int) bool { return b[i/8]&(1<<(7-i%8)) != 0 }
	ok := true
	visit := func(x, y, side int) {
		if !ok || count >= blocks {
			ok = false
			return
		}
		typed := bitAt(types, count)
		count++
		if !typed {
			return
		}
		if side == 1 {
			ok = false
			return
		}
		if fn != nil {
			fn(x, y, side, pos)
		}
		pos += side * side
	}
	gx := h.fullW / h.macro
	for my := r0 * h.macro; my < r1*h.macro && ok; my += h.macro {
		for mx := 0; mx < h.fullW; mx += h.macro {
			if bitAt(sizes, my/h.macro*gx+mx/h.macro) {
				visit(mx, my, h.macro)
				continue
			}
			for by := 0; by < h.macro; by += h.small {
				for bx := 0; bx < h.macro; bx += h.small {
					visit(mx+bx, my+by, h.small)
				}
			}
		}
	}
	if stripes {
		for my := 0; my < h.fullH; my += h.small {
			for mx := h.fullW; mx < h.w4; mx += h.small {
				visit(mx, my, h.small)
			}
		}
		for my := h.fullH; my < h.h4; my += h.small {
			for mx := 0; mx < h.w4; mx += h.small {
				visit(mx, my, h.small)
			}
		}
	}
	return count, pos, ok
}

// cmaskBand codes (enc: the channel's mask stream pat) or decodes (into pat,
// holding the band's bits from bit 0) one band starting at block count and
// mask bit pos0.
func cmaskBand(sc *symCoder, h payloadHeader, sizes, types, pat []byte, blocks, count, pos0, r0, r1 int, stripes bool) bool {
	m := new(cmaskModels)
	*m = *cmaskInit
	// The coded mask bits (0 unknown, 1 zero, 2 one) of the band's rows and,
	// apart, of the right stripe, with a pixel of margin around.
	y0 := r0 * h.macro
	y1 := r1 * h.macro
	if stripes {
		y1 = h.h4
	}
	sw := h.w4 + 2
	st := make([]byte, (y1-y0+1)*sw)
	rw := h.w4 - h.fullW + 2
	var rs []byte
	if stripes {
		rs = make([]byte, (h.fullH+1)*rw)
	}
	enc := sc.e != nil
	off := pos0 // the decoder's pat holds the band's bits from bit 0
	if enc {
		off = 0
	}
	sub := 0 // composite masks: the side of their four submasks
	if (h.macro == 8 && h.small == 4) || (h.macro == 6 && h.small == 3) {
		sub = h.small
	}
	type mblock struct{ x, y, side, pos int32 }
	var list []mblock
	_, _, ok := cmaskWalk(h, sizes, types, blocks, count, pos0, r0, r1, stripes, func(bx, by, side, pos int) {
		list = append(list, mblock{int32(bx), int32(by), int32(side), int32(pos)})
	})
	if !ok {
		return false
	}
	e, d := sc.e, sc.d
	var rng, code uint32
	var src []byte
	var sp, over int
	if !enc {
		rng, code, src, sp, over = d.rng, d.code, d.src, d.pos, d.overrun
	}
	for _, blk := range list {
		bx, by, side := int(blk.x), int(blk.y), int(blk.side)
		plane, stride, ox, oy := st, sw, 0, y0
		if bx >= h.fullW && by < h.fullH {
			plane, stride, ox, oy = rs, rw, h.fullW, 0
		}
		g := side
		if side == h.macro && sub > 0 {
			g = sub
		}
		class := 3
		switch g {
		case 2:
			class = 0
		case 3:
			class = 1
		case 4:
			class = 2
		}
		ms := &m[class]
		p := int(blk.pos) - off
		for qy := 0; qy < side; qy += g {
			for qx := 0; qx < side; qx += g {
				for yy := 0; yy < g; yy++ {
					row := (by+qy+yy-oy+1)*stride + bx + qx - ox + 1
					up := row - stride
					for xx := 0; xx < g; xx++ {
						i := row + xx
						ctx := uint32(plane[i-1]) + 3*uint32(plane[up+xx]) + 9*uint32(plane[up+xx-1]) + 27*uint32(plane[up+xx+1])
						k := yy*g + xx
						if class == 3 {
							k = min(xx, 3) + 4*min(yy, 3)
						}
						mdl := &ms[k][ctx]
						var b uint32
						if enc {
							// ctxEncoder.encode, inline.
							b = uint32(pat[p>>3]>>(7-p&7)) & 1
							bound := (e.rng >> 16) * uint32(mdl.prob)
							if b != 0 {
								e.rng = bound
							} else {
								e.low += uint64(bound)
								e.rng -= bound
							}
							mdl.update(b)
							for e.rng < 1<<24 {
								e.rng <<= 8
								e.shift()
							}
						} else {
							// ctxDecoder.decode, inline.
							bound := (rng >> 16) * uint32(mdl.prob)
							if code < bound {
								rng, b = bound, 1
								pat[p>>3] |= 1 << (7 - p&7)
							} else {
								code -= bound
								rng -= bound
							}
							mdl.update(b)
							for rng < 1<<24 {
								rng <<= 8
								code <<= 8
								if sp < len(src) {
									code |= uint32(src[sp])
									sp++
								} else {
									over++
								}
							}
						}
						p++
						plane[i] = byte(b) + 1
					}
				}
			}
		}
	}
	if !enc {
		d.rng, d.code, d.pos, d.overrun = rng, code, sp, over
	}
	return true
}

// cmaskPlan walks the layout once and returns the block count and mask bit
// at the start of every band, and the total mask bits.
func cmaskPlan(h payloadHeader, sizes, types []byte, blocks int) ([]int, []int, int, bool) {
	n, per := cmaskBands(h)
	counts, poss := make([]int, n), make([]int, n)
	count, pos := 0, 0
	for b := 0; b < n; b++ {
		counts[b], poss[b] = count, pos
		var ok bool
		count, pos, ok = cmaskWalk(h, sizes, types, blocks, count, pos, b*per, min((b+1)*per, h.fullH/h.macro), b == n-1, nil)
		if !ok {
			return nil, nil, 0, false
		}
	}
	return counts, poss, pos, count == blocks
}

func encodeCtxMask(h payloadHeader, sizes, types, pat []byte, blocks int) []byte {
	if len(pat) == 0 {
		return nil
	}
	counts, poss, total, ok := cmaskPlan(h, sizes, types, blocks)
	if !ok || (total+7)/8 != len(pat) {
		return nil
	}
	n, per := cmaskBands(h)
	parts := make([][]byte, n)
	var wg sync.WaitGroup
	for b := 0; b < n; b++ {
		wg.Add(1)
		go func(b int) {
			defer wg.Done()
			end := total
			if b+1 < n {
				end = poss[b+1]
			}
			e := newCtxEncoder(make([]byte, 0, (end-poss[b])/12+16))
			if cmaskBand(&symCoder{e: e}, h, sizes, types, pat, blocks, counts[b], poss[b], b*per, min((b+1)*per, h.fullH/h.macro), b == n-1) {
				parts[b] = e.finish()
			}
		}(b)
	}
	wg.Wait()
	size := 4 * (n - 1)
	for _, p := range parts {
		if p == nil {
			return nil
		}
		size += len(p)
	}
	out := make([]byte, 0, size)
	for _, p := range parts[:n-1] {
		out = binary.BigEndian.AppendUint32(out, uint32(len(p)))
	}
	for _, p := range parts {
		out = append(out, p...)
	}
	return out
}

func decodeCtxMask(dst, src []byte, h payloadHeader, sizes, types []byte, blocks int) error {
	counts, poss, total, ok := cmaskPlan(h, sizes, types, blocks)
	if !ok || (total+7)/8 != len(dst) {
		return errCtxStream
	}
	n, per := cmaskBands(h)
	if len(src) < 4*(n-1) {
		return errCtxStream
	}
	parts := make([][]byte, n)
	rest := src[4*(n-1):]
	for b := 0; b < n-1; b++ {
		l := int(binary.BigEndian.Uint32(src[4*b:]))
		if l > len(rest) {
			return errCtxStream
		}
		parts[b], rest = rest[:l], rest[l:]
	}
	parts[n-1] = rest
	bufs := make([][]byte, n)
	errs := make([]error, n)
	var wg sync.WaitGroup
	for b := 0; b < n; b++ {
		end := total
		if b+1 < n {
			end = poss[b+1]
		}
		bufs[b] = make([]byte, (end-poss[b]+7)/8)
		wg.Add(1)
		go func(b int) {
			defer wg.Done()
			d := newCtxDecoder(parts[b])
			if !cmaskBand(&symCoder{d: d}, h, sizes, types, bufs[b], blocks, counts[b], poss[b], b*per, min((b+1)*per, h.fullH/h.macro), b == n-1) {
				errs[b] = errCtxStream
				return
			}
			errs[b] = d.err()
		}(b)
	}
	wg.Wait()
	clear(dst)
	for b := 0; b < n; b++ {
		if errs[b] != nil {
			return errs[b]
		}
		end := total
		if b+1 < n {
			end = poss[b+1]
		}
		spliceBits(dst, poss[b], bufs[b], end-poss[b])
	}
	return nil
}

// spliceBits ORs the first n bits of src (from bit 0) into dst from bit pos.
func spliceBits(dst []byte, pos int, src []byte, n int) {
	if n <= 0 {
		return
	}
	s := uint(pos & 7)
	d := dst[pos>>3:]
	if s == 0 {
		copy(d, src[:(n+7)/8])
		return
	}
	for i, v := range src[:(n+7)/8] {
		d[i] |= v >> s
		if i+1 < len(d) {
			d[i+1] |= v << (8 - s)
		}
	}
}

// cmaskGain: the context-coded masks are kept only when at least 1/cmaskGain
// smaller, as they decode slower than the byte range coder.
const cmaskGain = 50
