package classic

import "math/bits"

// Context-coded glyph masks (classic layer flag 16).
// A mask of g x g bits (g 2 or 4; others go as they are) is coded bit by bit
// in raster order, each in the context of its position and its left, top,
// top-left and top-right bits (0 outside), from starting probabilities
// learnt over a training set (glyphMaskInit; statistics only).

// glyphMaskTrust is how many observations the starting probabilities
// count as.
const glyphMaskTrust = 24

type glyphMaskModel struct {
	// [g 2 or 4][position][neighbours, plus 16 when some come from the
	// neighbouring cells' masks]
	m  [2][16][32]bitModel
	m8 [64][16]bitModel // full masks of 8x8 blocks: adaptive only
}

// glyphNb holds the half masks of the cells left of and above a cell's
// (-1: none, or not a two-tone 8x8 glyph).
type glyphNb struct{ left, top int32 }

// glyphCellMap keeps the half masks of the 8x8 glyphs of tile rows coded
// together, for their neighbours' contexts.
type glyphCellMap struct {
	cx, cy0, rows int
	m             []int32
}

func newGlyphCellMap(w, t0, t1, tilesX int) *glyphCellMap {
	r0, r1 := t0/tilesX, (t1-1)/tilesX
	g := &glyphCellMap{cx: (w + 7) / 8, cy0: r0 * bsm3Tile / 8, rows: (r1 - r0 + 1) * bsm3Tile / 8}
	g.m = make([]int32, g.cx*g.rows)
	for i := range g.m {
		g.m[i] = -1
	}
	return g
}

func (g *glyphCellMap) at(cx, cy int) int32 {
	if cx < 0 || cy < g.cy0 || cy >= g.cy0+g.rows || cx >= g.cx {
		return -1
	}
	return g.m[(cy-g.cy0)*g.cx+cx]
}

func (g *glyphCellMap) set(cx, cy int, v int32) { g.m[(cy-g.cy0)*g.cx+cx] = v }

// nb is the neighbours of the cell at pixel (x, y).
func (g *glyphCellMap) nb(x, y int) glyphNb {
	return glyphNb{g.at(x/8-1, y/8), g.at(x/8, y/8-1)}
}

func newGlyphMaskModel() *glyphMaskModel {
	gm := &glyphMaskModel{}
	for g := range gm.m {
		for p := range gm.m[g] {
			for c := range gm.m[g][p] {
				gm.m[g][p][c] = bitModel{prob: glyphMaskInit[g][p][c%16], n: glyphMaskTrust}
			}
		}
	}
	for p := range gm.m8 {
		resetBitModels(gm.m8[p][:])
	}
	return gm
}

// code codes (or decodes) the mask of nbits bits, raster order, first
// highest.
func (gm *glyphMaskModel) code(sc *symCoder, mask uint64, nbits int, nb glyphNb) uint64 {
	statsCat = statGlyphMask
	g, gi := 0, 0
	switch nbits {
	case 4:
		g, gi = 2, 0
	case 16:
		g, gi = 4, 1
	case 64:
		g, gi = 8, 2
	default:
		var v uint64
		for k := nbits; k > 0; {
			c := min(16, k)
			v = v<<c | uint64(sc.direct(uint32(mask>>(k-c)&(1<<c-1)), c))
			k -= c
		}
		return v
	}
	var bitsAt [64]uint32
	var out uint64
	for i := 0; i < g*g; i++ {
		x, y := i%g, i/g
		used := uint32(0)
		at := func(dx, dy int) uint32 {
			xx, yy := x+dx, y+dy
			switch {
			case g == 4 && xx < 0 && yy >= 0 && nb.left >= 0:
				used = 16
				return uint32(nb.left) >> (15 - (yy*4 + 3)) & 1
			case g == 4 && yy < 0 && xx >= 0 && xx < 4 && nb.top >= 0:
				used = 16
				return uint32(nb.top) >> (15 - (3*4 + xx)) & 1
			case xx < 0 || yy < 0 || xx >= g:
				return 0
			}
			return bitsAt[yy*g+xx]
		}
		ctx := at(-1, 0) | at(0, -1)<<1 | at(-1, -1)<<2 | at(1, -1)<<3
		ctx |= used
		m := &gm.m8[i][ctx&15]
		if gi < 2 {
			m = &gm.m[gi][i][ctx]
		}
		b := sc.bit(m, uint32(mask>>(nbits-1-i)&1))
		bitsAt[i] = b
		out = out<<1 | uint64(b)
	}
	return out
}

// glyphSnap is the most mask bits (of 16) a half mask of an 8x8 glyph may
// change to become one of the palette's.
const glyphSnap = 3

// snapGlyph replaces the half mask code of the 8x8 glyph at (x, y) by the
// nearest palette mask within glyphSnap bits, with its two values refitted.
func snapGlyph(plane []byte, w, x, y int, f, b byte, code, mask uint64, step int) (byte, byte, bool, uint64, uint64) {
	best, bd := -1, glyphSnap+1
	for i, p := range glyphMaskPalette {
		if d := bits.OnesCount16(uint16(code) ^ p); d < bd {
			best, bd = i, d
			if d == 0 {
				break
			}
		}
	}
	if best < 0 || bd == 0 {
		return f, b, true, code, mask
	}
	code = uint64(glyphMaskPalette[best])
	mask = expandHalfMask(code, 8)
	var s [2]int
	var n [2]int
	for j := 0; j < 8; j++ {
		for i, v := range plane[(y+j)*w+x : (y+j)*w+x+8] {
			k := int(mask >> (63 - (j*8 + i)) & 1)
			s[k], n[k] = s[k]+int(v), n[k]+1
		}
	}
	if n[0] == 0 || n[1] == 0 {
		v := quantizeLevel(byte((s[0]+s[1])/64), step)
		return v, v, false, 0, 0
	}
	f = quantizeLevel(byte((s[1]+n[1]/2)/n[1]), step)
	b = quantizeLevel(byte((s[0]+n[0]/2)/n[0]), step)
	if f == b {
		return f, f, false, 0, 0
	}
	return f, b, true, code, mask
}

// glyphValues codes the classic layer's first values (and flat chroma) as
// level steps from a prediction off the cell pixels already drawn left and
// above (the median predictor of JPEG-LS; the last value without them):
// one byte each, the steps modulo the number of levels zigzagged, after a
// byte of the level step; the layer packs the bytes as it does the others
// (the layer's flag 16, with the context-coded masks).

type glyphValCoder struct {
	enc    bool
	buf    []byte // encoder: the bytes; decoder: the stream
	pos    int
	lv     []byte
	idx    [256]int
	prev   byte
	w, y0  int
	tilesX int
	masks  []uint64 // the classic cells by tile
	rec    []byte
	bad    bool
	cx, cy int // the cell of the block being coded
	// The values of blocks of 4 and more, context-coded.
	sc   symCoder
	ce   *ctxEncoder
	cd   *ctxDecoder
	z, s [4]bitModel
	mag  [4]uintModel
	// The second values (flag 32): level steps below the first, by the
	// block's side and the last such step.
	z2, s2 [12]bitModel
	mag2   [12]uintModel
	prevD  int
}

// ctxBytes ends the context-coded values (encoder).
func (v *glyphValCoder) ctxBytes() []byte {
	if v.ce == nil {
		return nil
	}
	return v.ce.finishShort()
}

// newGlyphValCoder starts the values of the tile rows t0 to t1 of a w-wide
// plane drawn into rec: the encoder with the level step, the decoder with
// the stream (nil enc data).
func newGlyphValCoder(src, ctxSrc []byte, step int, rec []byte, w int, masks []uint64, t0, t1, tilesX int) *glyphValCoder {
	v := &glyphValCoder{rec: rec, w: w, enc: src == nil, masks: masks, tilesX: tilesX}
	resetBitModels(v.z[:])
	resetBitModels(v.s[:])
	for k := range v.mag {
		resetBitModels(v.mag[k][:])
	}
	resetBitModels(v.z2[:])
	resetBitModels(v.s2[:])
	for k := range v.mag2 {
		resetBitModels(v.mag2[k][:])
	}
	if v.enc {
		v.ce = newCtxEncoder(nil)
		v.sc = symCoder{e: v.ce}
	} else {
		v.cd = newCtxDecoder(ctxSrc)
		v.sc = symCoder{d: v.cd}
	}
	if v.enc {
		v.buf = append(v.buf, byte(step))
	} else {
		v.buf = src
		if len(src) == 0 {
			v.bad = true
			step = 1
		} else {
			step, v.pos = int(src[0]), 1
		}
	}
	seen := [256]bool{}
	for x := 0; x < 256; x++ {
		q := quantizeLevel(byte(x), max(step, 1))
		if !seen[q] {
			seen[q] = true
			v.lv = append(v.lv, q)
		}
	}
	for i, q := range v.lv {
		v.idx[q] = i
	}
	// Values between levels (soft edges) round to the nearest level.
	j := 0
	for x := 0; x < 256; x++ {
		for j+1 < len(v.lv) && absInt(int(v.lv[j+1])-x) <= absInt(int(v.lv[j])-x) {
			j++
		}
		if !seen[x] {
			v.idx[x] = j
		}
	}
	v.y0 = t0 / tilesX * bsm3Tile
	return v
}

// cellDrawn reports whether the cell (cx, cy), left of or above the block
// being coded, is drawn: its own always (blocks go in raster order), a
// neighbouring classic cell of these tile rows (coded before it).
func (v *glyphValCoder) cellDrawn(cx, cy int) bool {
	if cx < 0 || cy < v.y0>>3 {
		return false
	}
	if cx == v.cx && cy == v.cy {
		return true
	}
	t := (cy>>3)*v.tilesX + cx>>3
	return v.masks[t]>>((cy&7)*8+cx&7)&1 != 0
}

// code codes (or decodes) the value f of the block of side bs at (x, y).
func (v *glyphValCoder) code(f byte, x, y, bs int) byte {
	cx, cy := x>>3, y>>3
	v.cx, v.cy = cx, cy
	w, rec := v.w, v.rec
	// The cells of the left, top and top-left pixels.
	lc, tc := (x-1)>>3, (y-1)>>3
	lok := x > 0 && (lc == cx || v.cellDrawn(lc, cy))
	tok := y > v.y0 && (tc == cy || v.cellDrawn(cx, tc))
	dok := lok && tok && (lc == cx && tc == cy || v.cellDrawn(lc, tc))
	var l, t, d int
	if lok {
		l = int(rec[y*w+x-1])
	}
	if tok {
		t = int(rec[(y-1)*w+x])
	}
	if dok {
		d = int(rec[(y-1)*w+x-1])
	}
	var pred int
	switch {
	case lok && tok && dok:
		switch {
		case d >= max(l, t):
			pred = min(l, t)
		case d <= min(l, t):
			pred = max(l, t)
		default:
			pred = l + t - d
		}
	case lok && tok:
		pred = (l + t + 1) / 2
	case lok:
		pred = l
	case tok:
		pred = t
	default:
		pred = int(v.prev)
	}
	n := len(v.lv)
	kp := v.idx[max(0, min(255, pred))]
	var k int
	if bs >= 4 {
		// Context-coded, in contexts of how much the neighbours differ.
		statsCat = statGlyphVal
		ctx := 3
		if lok && tok {
			ctx = min(2, absInt(v.idx[l]-v.idx[t]))
		}
		k = kp + v.sc.signed(&v.z[ctx], &v.s[ctx], &v.mag[ctx], v.idx[f]-kp)
		k = max(0, min(n-1, k))
	} else if v.enc {
		r := v.idx[f] - kp // to [-n/2, n/2)
		if r < -n/2 {
			r += n
		} else if r >= n-n/2 {
			r -= n
		}
		z := 2 * r
		if r < 0 {
			z = -2*r - 1
		}
		v.buf = append(v.buf, byte(z))
		k = v.idx[f]
	} else {
		if v.pos >= len(v.buf) {
			v.bad = true
			return v.prev
		}
		z := int(v.buf[v.pos])
		v.pos++
		r := z >> 1
		if z&1 != 0 {
			r = -r - 1
		}
		k = kp + r
		if k < 0 {
			k += n
		} else if k >= n {
			k -= n
		}
	}
	v.prev = v.lv[k]
	return v.lv[k]
}

// codeSecond codes (or decodes) the second value b of the two-tone block of
// side bs whose first value is f: the level steps between them less one.
func (v *glyphValCoder) codeSecond(f, b byte, bs int) byte {
	statsCat = statGlyphVal
	kf := v.idx[f]
	ctx := 4*min(2, bits.Len(uint(bs))-2) + bucketOf(v.prevD)
	d := v.sc.signed(&v.z2[ctx], &v.s2[ctx], &v.mag2[ctx], kf-v.idx[b]-1) + 1
	v.prevD = absInt(d - 1)
	return v.lv[max(0, min(len(v.lv)-1, kf-d))]
}
