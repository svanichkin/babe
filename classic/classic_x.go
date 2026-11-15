package classic

import (
	"encoding/binary"
	"fmt"
	"image"
)

// The classic mode with context coding (Encoder.ClassicXMask and
// ClassicXPred, experimental). The blocks are the classic mode's: per plane
// at full resolution, macroblocks of the quality (8/4, 4/2, 2/1) whole when
// their spread is small, else small blocks, each solid or two-tone (two
// values and a mask). The symbols are coded with adaptive context models in
// the order the decoder reconstructs the blocks, so both see the pixels
// already drawn:
//
//   - with ClassicXMask, a mask bit's model is chosen by its left, top,
//     top-left and top-right neighbours: coded bits inside the block, and
//     outside it the drawn pixels taken as above or below the middle of the
//     block's two values (or unknown); without it one model per block size;
//   - with ClassicXPred, a block's value (a two-tone block's middle) is
//     coded against the mean of the drawn pixels above and left of it;
//     without it against the previous block's value (as the classic
//     streams store differences).
//
// The rows are cut into bands coded apart (in parallel).

const classicXMagic = "BCX1"

// cxCoder codes (or decodes) the symbols of one band of one plane.
type cxCoder struct {
	e          *ctxEncoder
	d          *ctxDecoder
	size       [4]bitModel
	typ        [4 * 4]bitModel
	zero, sign [4]bitModel
	mag        [4]uintModel
	con        [4]uintModel
	mask       [4 * 81]bitModel
}

func newCxCoder() *cxCoder {
	c := &cxCoder{}
	resetBitModels(c.size[:])
	resetBitModels(c.typ[:])
	resetBitModels(c.zero[:])
	resetBitModels(c.sign[:])
	resetBitModels(c.mask[:])
	for i := range c.mag {
		resetBitModels(c.mag[i][:])
		resetBitModels(c.con[i][:])
	}
	return c
}

func (c *cxCoder) bit(m *bitModel, v uint32) uint32 {
	if c.e != nil {
		c.e.encode(m, v)
		return v
	}
	return c.d.decode(m)
}

func (c *cxCoder) uint(m *uintModel, v uint32) uint32 {
	if c.e != nil {
		c.e.encodeUint(m, v)
		return v
	}
	return c.d.decodeUint(m)
}

func (c *cxCoder) signed(k int, v int) int {
	if c.bit(&c.zero[k], b2u(v == 0)) != 0 {
		return 0
	}
	neg := c.bit(&c.sign[k], b2u(v < 0)) != 0
	a := max(v, -v)
	m := int(c.uint(&c.mag[k], uint32(max(a, 1)-1))) + 1
	if neg {
		return -m
	}
	return m
}

// cxPlane is one padded plane: its source (encoder), reconstruction, and
// per pixel whether it is drawn and whether its block is two-tone.
type cxPlane struct {
	src, rec, done, pat []byte
	whole               []byte // per macroblock: coded whole
	W, H                int
	step, solid         int
	lambda              float64
}

type cxParams struct {
	macro, small int
	fullW, fullH int // the area of whole macroblocks (beyond: small blocks)
	spread       int32
	maskCtx      bool
	pred         bool
}

func cxIndex(v byte, step int) int { return (int(v) + step - 1) / step }
func cxLevel(i, step int) byte     { return byte(min(255, i*step)) }

func cxClass(bs int) int {
	switch bs {
	case 8:
		return 0
	case 4:
		return 1
	case 2:
		return 2
	}
	return 3
}

// band codes the rows y0 to y1 of the plane.
func (p *cxPlane) band(c *cxCoder, y0, y1 int, g *cxParams) error {
	M, S, W := g.macro, g.small, p.W
	mbW := W / M
	avail := func(x, y int) bool {
		return x >= 0 && y >= y0 && x < W && y < y1 && p.done[y*W+x] != 0
	}
	kmax := (255 + p.step - 1) / p.step
	prev := cxIndex(128, p.step)
	var bitsIn [64]byte
	for my := y0; my < y1; my += M {
		for mx := 0; mx < W; mx += M {
			bs := M
			if mx+M > g.fullW || my+M > g.fullH {
				// The classic mode's edge stripes: small blocks only.
				bs = S
			} else if M > S {
				big := false
				if c.e != nil {
					lo, hi := byte(255), byte(0)
					for py := my; py < my+M; py++ {
						for _, v := range p.src[py*W+mx : py*W+mx+M] {
							lo, hi = min(lo, v), max(hi, v)
						}
					}
					big = int32(hi)-int32(lo) < blockSpread(g.spread, mx, my)
				}
				ctx := 0
				mi := (my/M)*mbW + mx/M
				if mx > 0 && p.whole[mi-1] != 0 {
					ctx++
				}
				if my-M >= y0 && p.whole[mi-mbW] != 0 {
					ctx += 2
				}
				big = c.bit(&c.size[ctx], b2u(big)) != 0
				p.whole[mi] = byte(b2u(big))
				if !big {
					bs = S
				}
			}
			for by := my; by < my+M; by += bs {
				for bx := mx; bx < mx+M; bx += bs {
					cls := cxClass(bs)
					var f, b byte
					var pat bool
					var mask uint64
					if c.e != nil {
						f, b, pat, mask, _ = encodeChannelBlockBits(p.src, W, p.H, bx, by, bs, bs, p.step, p.solid)
						if pat && p.lambda > 0 {
							if v, solid := rdSolid(p.src, W, bx, by, bs, bs, f, b, mask, p.step, p.lambda); solid {
								f, b, pat = v, v, false
							}
						}
					}
					if bs > 1 {
						ctx := cls * 4
						if avail(bx-1, by) && p.pat[by*W+bx-1] != 0 {
							ctx++
						}
						if avail(bx, by-1) && p.pat[(by-1)*W+bx] != 0 {
							ctx += 2
						}
						pat = c.bit(&c.typ[ctx], b2u(pat)) != 0
					} else {
						pat = false
					}
					// The value: a solid block's, a two-tone block's middle
					// (the contrast first).
					base := prev
					if g.pred {
						sum, n := 0, 0
						if avail(bx, by-1) {
							for _, v := range p.rec[(by-1)*W+bx : (by-1)*W+bx+bs] {
								sum += int(v)
							}
							n += bs
						}
						if avail(bx-1, by) {
							for py := by; py < by+bs; py++ {
								sum += int(p.rec[py*W+bx-1])
							}
							n += bs
						}
						base = cxIndex(128, p.step)
						if n > 0 {
							base = cxIndex(quantizeLevel(byte((sum+n/2)/n), p.step), p.step)
						}
					}
					fi, bi, d := 0, 0, 0
					if c.e != nil {
						fi = cxIndex(f, p.step)
						if pat {
							bi = cxIndex(b, p.step)
						}
					}
					if pat {
						d = int(c.uint(&c.con[cls], uint32(max(0, fi-bi))))
					}
					mid := base + c.signed(cls, fi-d/2-base)
					fi, bi = mid+d/2, mid+d/2-d
					if bi < 0 || fi > kmax {
						return errCtxStream
					}
					prev = mid
					f, b = cxLevel(fi, p.step), cxLevel(bi, p.step)
					if !pat {
						for py := by; py < by+bs; py++ {
							row := p.rec[py*W+bx : py*W+bx+bs]
							for i := range row {
								row[i] = f
							}
						}
					} else {
						thr := (int(f) + int(b) + 1) / 2
						n := bs * bs
						// nb is a neighbour's class: 0, 1 (below or above
						// the middle) or 2 (unknown).
						nb := func(px, py, i int) int {
							if px >= 0 && py >= 0 && px < bs && py < bs {
								if j := py*bs + px; j < i {
									return int(bitsIn[j])
								}
								return 2
							}
							x, y := bx+px, by+py
							if !avail(x, y) {
								return 2
							}
							if int(p.rec[y*W+x]) >= thr {
								return 1
							}
							return 0
						}
						for i := 0; i < n; i++ {
							px, py := i%bs, i/bs
							var v uint32
							if c.e != nil {
								v = uint32(mask>>(n-1-i)) & 1
							}
							ctx := cls * 81
							if g.maskCtx {
								ctx += nb(px-1, py, i)*27 + nb(px, py-1, i)*9 + nb(px-1, py-1, i)*3 + nb(px+1, py-1, i)
							}
							v = c.bit(&c.mask[ctx], v)
							bitsIn[i] = byte(v)
							l := b
							if v != 0 {
								l = f
							}
							p.rec[(by+py)*W+bx+px] = l
						}
					}
					pv := byte(b2u(pat))
					for py := by; py < by+bs; py++ {
						o := py*W + bx
						for i := 0; i < bs; i++ {
							p.done[o+i], p.pat[o+i] = 1, pv
						}
					}
				}
			}
		}
	}
	return nil
}

// cxFull is the area of whole macroblocks, as the classic mode's.
func cxFull(w, h, macro, small int) (int, int) {
	return (w / small * small) / macro * macro, (h / small * small) / macro * macro
}

// cxBands cuts the padded height into bands of whole 8-pixel rows: about
// one per 256 K pixels, at most 32.
func cxBands(W, H int) []int {
	g := max(1, min(32, H/8, (W*H)>>18))
	out := make([]int, g+1)
	for i := range out {
		out[i] = i * (H / 8) / g * 8
	}
	return out
}

// pad copies a w x h plane into a W x H one, repeating the last column and
// row.
func cxPad(src []byte, w, h, W, H int) []byte {
	out := make([]byte, W*H)
	for y := 0; y < H; y++ {
		sy := min(y, h-1)
		row := out[y*W : y*W+W]
		copy(row, src[sy*w:sy*w+w])
		for x := w; x < W; x++ {
			row[x] = src[sy*w+w-1]
		}
	}
	return out
}

// encodeClassicX encodes the extracted planes.
func (e *Encoder) encodeClassicX(w, h int, color bool) ([]byte, error) {
	if qualityProfileFP < 35*256 {
		// As the classic mode: low qualities smooth the luma first.
		remaining := 35*256 - qualityProfileFP
		smoothLowQualityLuma(e.yPlane, w, h, int(int64(remaining)*int64(remaining)*255/(35*35*256*256)))
	}
	W, H := (w+7)&^7, (h+7)&^7
	gq := hybridClassicAt(encQuality)
	// The classic mode's geometry of this image (whole-pixel small blocks
	// when a side is not a multiple of 4) and its macroblock spread.
	gq.macro, gq.small = macroBlock, smallBlock
	gq.spread = channelMacroSpread(w, h)
	g := cxParams{macro: gq.macro, small: gq.small, spread: gq.spread, maskCtx: e.ClassicXMask, pred: e.ClassicXPred}
	g.fullW, g.fullH = cxFull(w, h, g.macro, g.small)
	srcs := [][]byte{e.yPlane[:w*h]}
	if color {
		srcs = append(srcs, e.cbPlane[:w*h], e.crPlane[:w*h])
	}
	bands := cxBands(W, H)
	nb := len(bands) - 1
	planes := make([]*cxPlane, len(srcs))
	for k, s := range srcs {
		p := &cxPlane{src: cxPad(s, w, h, W, H), rec: make([]byte, W*H), done: make([]byte, W*H), pat: make([]byte, W*H),
			whole: make([]byte, (W/g.macro)*(H/g.macro)), W: W, H: H, step: gq.step[k], solid: gq.solid[k]}
		if k == 0 && e.ClassicSolidLuma > 0 {
			p.lambda = e.ClassicSolidLuma * float64(gq.step[0]*gq.step[0])
		}
		planes[k] = p
	}
	streams := make([][]byte, len(planes)*nb)
	errs := make([]error, len(streams))
	runParallel(len(streams), e.Parallel, func(i int) {
		k, b := i/nb, i%nb
		c := newCxCoder()
		c.e = newCtxEncoder(nil)
		errs[i] = planes[k].band(c, bands[b], bands[b+1], &g)
		streams[i] = c.e.finish()
	})
	for _, err := range errs {
		if err != nil {
			return nil, err
		}
	}
	out := []byte(classicXMagic)
	out = binary.BigEndian.AppendUint32(out, uint32(w))
	out = binary.BigEndian.AppendUint32(out, uint32(h))
	flags := byte(0)
	if color {
		flags |= 1
	}
	if g.maskCtx {
		flags |= 2
	}
	if g.pred {
		flags |= 4
	}
	out = append(out, flags, byte(g.macro), byte(g.small), byte(gq.step[0]), byte(gq.step[1]), byte(nb))
	for _, s := range streams {
		out = binary.BigEndian.AppendUint32(out, uint32(len(s)))
	}
	for _, s := range streams {
		out = append(out, s...)
	}
	return out, nil
}

// decodeClassicX decodes a BCX1 image.
func (d *Decoder) decodeClassicX(data []byte) (*image.RGBA, error) {
	if len(data) < 18 {
		return nil, fmt.Errorf("bcx: truncated")
	}
	w, h := int(binary.BigEndian.Uint32(data[4:])), int(binary.BigEndian.Uint32(data[8:]))
	if err := checkImageSize(w, h); err != nil {
		return nil, err
	}
	flags, macro, small, ystep, cstep, nb := data[12], int(data[13]), int(data[14]), int(data[15]), int(data[16]), int(data[17])
	if !(macro == 8 && small == 4 || macro == 4 && small == 2 || macro == 2 && small == 1 || macro == 8 && small == 1) || ystep < 1 || cstep < 1 || ystep > 64 || cstep > 64 {
		return nil, fmt.Errorf("bcx: invalid header")
	}
	W, H := (w+7)&^7, (h+7)&^7
	bands := cxBands(W, H)
	if nb != len(bands)-1 {
		return nil, fmt.Errorf("bcx: invalid bands")
	}
	color := flags&1 != 0
	np := 1
	if color {
		np = 3
	}
	g := cxParams{macro: macro, small: small, maskCtx: flags&2 != 0, pred: flags&4 != 0}
	g.fullW, g.fullH = cxFull(w, h, macro, small)
	pos := 18
	if len(data) < pos+4*np*nb {
		return nil, fmt.Errorf("bcx: truncated")
	}
	streams := make([][]byte, np*nb)
	at := pos + 4*np*nb
	for i := range streams {
		n := int(binary.BigEndian.Uint32(data[pos+4*i:]))
		if n < 0 || n > len(data)-at {
			return nil, fmt.Errorf("bcx: truncated")
		}
		streams[i] = data[at : at+n]
		at += n
	}
	planes := make([]*cxPlane, np)
	for k := range planes {
		step := ystep
		if k > 0 {
			step = cstep
		}
		planes[k] = &cxPlane{rec: make([]byte, W*H), done: make([]byte, W*H), pat: make([]byte, W*H),
			whole: make([]byte, (W/macro)*(H/macro)), W: W, H: H, step: step}
	}
	errs := make([]error, len(streams))
	runParallel(len(streams), d.Parallel, func(i int) {
		k, b := i/nb, i%nb
		c := newCxCoder()
		c.d = newCtxDecoder(streams[i])
		errs[i] = planes[k].band(c, bands[b], bands[b+1], &g)
		if errs[i] == nil {
			errs[i] = c.d.err()
		}
	})
	for _, err := range errs {
		if err != nil {
			return nil, err
		}
	}
	if d.dst == nil || d.dst.Bounds().Dx() != w || d.dst.Bounds().Dy() != h {
		d.dst = image.NewRGBA(image.Rect(0, 0, w, h))
	}
	pix, stride := d.dst.Pix, d.dst.Stride
	parallelRows(d.Parallel, w, h, func(y0, y1 int) {
		for y := y0; y < y1; y++ {
			row := pix[y*stride : y*stride+w*4]
			ys := planes[0].rec[y*W : y*W+w]
			if !color {
				for x, v := range ys {
					p := row[x*4 : x*4+4 : x*4+4]
					p[0], p[1], p[2], p[3] = v, v, v, 255
				}
				continue
			}
			ycc2rgba(ys, planes[1].rec[y*W:y*W+w], planes[2].rec[y*W:y*W+w], row)
		}
	})
	return d.dst, nil
}

// b2u is 1 for true.
func b2u(b bool) uint32 {
	if b {
		return 1
	}
	return 0
}
