package babe

import (
	"encoding/binary"
	"fmt"
)

// Former production code kept as references and helpers for the tests.

// decodeHybridLayer decodes the block layer data of a w x h image with
// the given number of planes into recs and returns the tiles' cells.
func decodeHybridLayer(data []byte, recs [][]byte, w, h int, parallel bool) ([]uint64, error) {
	return decodeHybridLayerRGB(data, recs, w, h, parallel, nil)
}

// boxSmooth3 writes the mean over the 3x3 window of plane
// (clipped at the edges) into out.
func boxSmooth3(plane []byte, w, h int, out []byte) {
	boxSmoothRows(plane, w, h, out, 0, h)
}

func encodeBlockPlane(plane []uint8, stride, height, x0, y0, bw, bh, quantStep int, pw *bitWriter) (uint8, uint8, bool, error) {
	fg, bg, pattern, bits := encodeBlockBits(plane, stride, height, x0, y0, bw, bh, quantStep)
	var err error
	if pattern {
		writePatternComposite(pw, bits, bw, bh)
	}
	return fg, bg, pattern, err
}

// guidedChroma filters channels 1 and 2 of pix (Y, Cb, Cr per pixel) in place.
// Bands only read pix and write out, so they run independently, and the
// result does not depend on the number of workers.
//
// Every pixel's chroma may change, including those of 4x4 luma glyphs, whose
// luma split otherwise preserves: colour edges at detailed luma edges are
// exactly where single-colour chroma blocks bleed.
func (d *Decoder) guidedChroma(pix []byte, stride, w, h int) {
	out := d.guidedChromaOut(pix, stride, w, h)
	if out == nil {
		return
	}
	parallelRows(d.Parallel, w, h, func(y0, y1 int) {
		for y := y0; y < y1; y++ {
			row := pix[y*stride:]
			cb, cr := out[2*y*w:2*y*w+w], out[2*y*w+w:2*y*w+2*w]
			for x := 0; x < w; x++ {
				row[x*4+1], row[x*4+2] = cb[x], cr[x]
			}
		}
	})
}

// drawBlockPlane decodes a single block for one channel into a planar buffer.
func drawBlockPlane(plane []uint8, stride int, x0, y0, bw, bh int, br *bitReader, fg, bg uint8) error {
	pattern, err := readPatternComposite(br, bw, bh)
	if err != nil {
		return err
	}
	for yy := 0; yy < bh; yy++ {
		for xx := 0; xx < bw; xx++ {
			val := bg
			shift := bw*bh - 1 - (yy*bw + xx)
			if ((pattern >> shift) & 1) != 0 {
				val = fg
			}
			idx := (y0+yy)*stride + (x0 + xx)
			if idx >= len(plane) {
				return fmt.Errorf("drawBlockPlane: index out of range")
			}
			plane[idx] = val
		}
	}
	return nil
}

func drawBlockPix(pix []byte, strideBytes int, x0, y0, bw, bh int, br *bitReader, fg, bg uint8, channelOffset int) error {
	pattern, err := readPatternComposite(br, bw, bh)
	if err != nil {
		return err
	}
	if bw == 1 && bh == 1 {
		o := y0*strideBytes + x0*4 + channelOffset
		if o < 0 || o >= len(pix) {
			return fmt.Errorf("drawBlockPix: index out of range")
		}
		if pattern != 0 {
			pix[o] = fg
		} else {
			pix[o] = bg
		}
		return nil
	}

	if bw == 2 && bh == 2 {
		bits := uint8(pattern)

		row0 := y0*strideBytes + x0*4 + channelOffset
		row1 := row0 + strideBytes
		o00 := row0
		o01 := row0 + 4
		o10 := row1
		o11 := row1 + 4

		if o00 < 0 || o11 >= len(pix) {
			return fmt.Errorf("drawBlockPix: index out of range")
		}

		if (bits & 0b1000) != 0 {
			pix[o00] = fg
		} else {
			pix[o00] = bg
		}
		if (bits & 0b0100) != 0 {
			pix[o01] = fg
		} else {
			pix[o01] = bg
		}
		if (bits & 0b0010) != 0 {
			pix[o10] = fg
		} else {
			pix[o10] = bg
		}
		if (bits & 0b0001) != 0 {
			pix[o11] = fg
		} else {
			pix[o11] = bg
		}
		return nil
	}

	for yy := 0; yy < bh; yy++ {
		row := (y0+yy)*strideBytes + x0*4 + channelOffset
		for xx := 0; xx < bw; xx++ {
			val := bg
			shift := bw*bh - 1 - (yy*bw + xx)
			if ((pattern >> shift) & 1) != 0 {
				val = fg
			}
			o := row + xx*4
			if o < 0 || o >= len(pix) {
				return fmt.Errorf("drawBlockPix: index out of range")
			}
			pix[o] = val
		}
	}
	return nil
}

func fillBlockPix(pix []byte, strideBytes int, x0, y0, bw, bh int, val uint8, channelOffset int) error {
	if bw == 1 && bh == 1 {
		o := y0*strideBytes + x0*4 + channelOffset
		if o < 0 || o >= len(pix) {
			return fmt.Errorf("fillBlockPix: index out of range")
		}
		pix[o] = val
		return nil
	}

	if bw == 2 && bh == 2 {
		row0 := y0*strideBytes + x0*4 + channelOffset
		row1 := row0 + strideBytes
		o00 := row0
		o01 := row0 + 4
		o10 := row1
		o11 := row1 + 4

		if o00 < 0 || o11 >= len(pix) {
			return fmt.Errorf("fillBlockPix: index out of range")
		}
		pix[o00] = val
		pix[o01] = val
		pix[o10] = val
		pix[o11] = val
		return nil
	}

	for yy := 0; yy < bh; yy++ {
		row := (y0+yy)*strideBytes + x0*4 + channelOffset
		for xx := 0; xx < bw; xx++ {
			o := row + xx*4
			if o < 0 || o >= len(pix) {
				return fmt.Errorf("fillBlockPix: index out of range")
			}
			pix[o] = val
		}
	}
	return nil
}

func decodeChannelToPix(data []byte, imgW, imgH int, pix []byte, strideBytes int, channelOffset int) error {
	pos := 0

	readU32 := func(label string) (uint32, error) {
		if len(data)-pos < 4 {
			return 0, fmt.Errorf("decodeChannel: truncated while reading %s", label)
		}
		v := binary.BigEndian.Uint32(data[pos : pos+4])
		pos += 4
		return v, nil
	}

	readSlice := func(n uint32, label string) ([]byte, error) {
		if n > uint32(len(data)-pos) {
			return nil, fmt.Errorf("decodeChannel: truncated while reading %s", label)
		}
		end := pos + int(n)
		s := data[pos:end]
		pos = end
		return s, nil
	}

	blockCount, err := readU32("blockCount")
	if err != nil {
		return err
	}

	sizeStreamLen, err := readU32("sizeStreamLen")
	if err != nil {
		return err
	}
	sizeBytes, err := readSlice(sizeStreamLen, "sizeStream")
	if err != nil {
		return err
	}
	sizeBR := newBitReader(sizeBytes)

	typeStreamLen, err := readU32("typeStreamLen")
	if err != nil {
		return err
	}
	typeBytes, err := readSlice(typeStreamLen, "typeStream")
	if err != nil {
		return err
	}
	typeBR := newBitReader(typeBytes)

	patternLen, err := readU32("patternLen")
	if err != nil {
		return err
	}
	patternBytes, err := readSlice(patternLen, "patternStream")
	if err != nil {
		return err
	}
	patternBR := newBitReader(patternBytes)

	// FG: delta-coded bytes, one value per block.
	fgPackedLen, err := readU32("FG packedLen")
	if err != nil {
		return err
	}
	fgPacked, err := readSlice(fgPackedLen, "FG packed data")
	if err != nil {
		return err
	}
	if blockCount > 0 && fgPackedLen < blockCount {
		return fmt.Errorf("decodeChannel: FG packed data too short")
	}
	fgStream := newDeltaStream(fgPacked, int(blockCount))
	if err != nil {
		return err
	}

	// BG: delta-coded bytes, one value per pattern block (type bit = 1).
	bgPerPattern := true
	bgPackedLen, err := readU32("BG packedLen")
	if err != nil {
		return err
	}
	bgPacked, err := readSlice(bgPackedLen, "BG packed data")
	if err != nil {
		return err
	}
	if bgPackedLen > blockCount {
		return fmt.Errorf("decodeChannel: BG packed data too long")
	}
	bgStream := newDeltaStream(bgPacked, int(bgPackedLen))
	if err != nil {
		return err
	}

	w4 := (imgW / smallBlock) * smallBlock
	h4 := (imgH / smallBlock) * smallBlock
	fullW := (w4 / macroBlock) * macroBlock
	fullH := (h4 / macroBlock) * macroBlock
	useMacro := macroBlock > smallBlock

	blockIndex := 0

	// Hot path for the most common benchmark setting (quality >= 80):
	// - macro blocks are 2x2
	// - small blocks are 1x1 (always solid)
	// BG is stored only for pattern blocks (type bit = 1), otherwise BG == FG.
	if useMacro && smallBlock == 1 && macroBlock == 2 {
		macroGroupsX := fullW / 2
		macroGroupsY := fullH / 2
		macroGroupCount := macroGroupsX * macroGroupsY

		if macroGroupCount > 0 && len(sizeBytes)*8 < macroGroupCount {
			return fmt.Errorf("decodeChannel: size stream too short")
		}
		if int(blockCount) > 0 && len(typeBytes)*8 < int(blockCount) {
			return fmt.Errorf("decodeChannel: type stream too short")
		}

		for my := 0; my < fullH; my += 2 {
			row0 := my*strideBytes + channelOffset
			row1 := row0 + strideBytes
			for mx := 0; mx < fullW; mx += 2 {
				if blockIndex >= int(blockCount) {
					return fmt.Errorf("unexpected end of blocks in main area")
				}

				macroIsBig := sizeBR.readBitFast()
				if macroIsBig {
					bitType := typeBR.readBitFast()
					fg := fgStream.nextFast()

					o00 := row0 + mx*4
					o01 := o00 + 4
					o10 := row1 + mx*4
					o11 := o10 + 4
					if o00 < 0 || o11 >= len(pix) {
						return fmt.Errorf("decodeChannel: index out of range")
					}

					if bitType {
						if bgStream.i >= bgStream.n {
							return fmt.Errorf("decodeChannel: BG stream truncated")
						}
						bg := bgStream.nextFast()

						bits, err := patternBR.readBits(4)
						if err != nil {
							return err
						}

						if (bits & 0b1000) != 0 {
							pix[o00] = fg
						} else {
							pix[o00] = bg
						}
						if (bits & 0b0100) != 0 {
							pix[o01] = fg
						} else {
							pix[o01] = bg
						}
						if (bits & 0b0010) != 0 {
							pix[o10] = fg
						} else {
							pix[o10] = bg
						}
						if (bits & 0b0001) != 0 {
							pix[o11] = fg
						} else {
							pix[o11] = bg
						}
					} else {
						pix[o00] = fg
						pix[o01] = fg
						pix[o10] = fg
						pix[o11] = fg
					}

					blockIndex++
					continue
				}

				_ = typeBR.readBitsFast(4) // four 1x1 blocks; type bits are all 0

				v0 := fgStream.nextFast()
				v1 := fgStream.nextFast()
				v2 := fgStream.nextFast()
				v3 := fgStream.nextFast()

				o00 := row0 + mx*4
				o01 := o00 + 4
				o10 := row1 + mx*4
				o11 := o10 + 4
				if o00 < 0 || o11 >= len(pix) {
					return fmt.Errorf("decodeChannel: index out of range")
				}
				pix[o00] = v0
				pix[o01] = v1
				pix[o10] = v2
				pix[o11] = v3

				blockIndex += 4
			}
		}

		// right stripe: 1x1 blocks only
		for my := 0; my < fullH; my++ {
			row := my*strideBytes + channelOffset
			for mx := fullW; mx < w4; mx++ {
				_ = typeBR.readBitFast()
				v := fgStream.nextFast()

				o := row + mx*4
				if o < 0 || o >= len(pix) {
					return fmt.Errorf("decodeChannel: index out of range")
				}
				pix[o] = v
				blockIndex++
			}
		}

		// bottom stripe: 1x1 blocks only (including bottom-right corner)
		for my := fullH; my < h4; my++ {
			row := my*strideBytes + channelOffset
			for mx := 0; mx < w4; mx++ {
				_ = typeBR.readBitFast()
				v := fgStream.nextFast()

				o := row + mx*4
				if o < 0 || o >= len(pix) {
					return fmt.Errorf("decodeChannel: index out of range")
				}
				pix[o] = v
				blockIndex++
			}
		}

		if blockIndex != int(blockCount) {
			return fmt.Errorf("block count mismatch: used %d of %d", blockIndex, blockCount)
		}
		if fgStream.i != fgStream.n {
			return fmt.Errorf("color stream mismatch: fg used=%d expected=%d", fgStream.i, fgStream.n)
		}
		if bgStream.i != bgStream.n {
			return fmt.Errorf("color stream mismatch: bg used=%d expected=%d", bgStream.i, bgStream.n)
		}
		return nil
	}

	for my := 0; my < fullH; my += macroBlock {
		for mx := 0; mx < fullW; mx += macroBlock {
			if blockIndex >= int(blockCount) {
				return fmt.Errorf("unexpected end of blocks in main area")
			}

			macroIsBig, err := sizeBR.readBit()
			if err != nil {
				return err
			}

			if useMacro && macroIsBig {
				bitType, err := typeBR.readBit()
				if err != nil {
					return err
				}
				fg := fgStream.nextFast()
				if bitType {
					var bg uint8
					if bgPerPattern {
						if bgStream.i >= bgStream.n {
							return fmt.Errorf("decodeChannel: BG stream truncated")
						}
						bg = bgStream.nextFast()
					} else {
						bg = bgStream.nextFast()
					}
					if err := drawBlockPix(pix, strideBytes, mx, my, macroBlock, macroBlock, &patternBR, fg, bg, channelOffset); err != nil {
						return err
					}
				} else {
					if !bgPerPattern {
						_ = bgStream.nextFast()
					}
					if err := fillBlockPix(pix, strideBytes, mx, my, macroBlock, macroBlock, fg, channelOffset); err != nil {
						return err
					}
				}
				blockIndex++
				continue
			}

			for by := 0; by < macroBlock; by += smallBlock {
				for bx := 0; bx < macroBlock; bx += smallBlock {
					if blockIndex >= int(blockCount) {
						return fmt.Errorf("unexpected end of blocks in macro grid")
					}
					bitType, err := typeBR.readBit()
					if err != nil {
						return err
					}
					fg := fgStream.nextFast()
					if bitType {
						var bg uint8
						if bgPerPattern {
							if bgStream.i >= bgStream.n {
								return fmt.Errorf("decodeChannel: BG stream truncated")
							}
							bg = bgStream.nextFast()
						} else {
							bg = bgStream.nextFast()
						}
						if err := drawBlockPix(pix, strideBytes, mx+bx, my+by, smallBlock, smallBlock, &patternBR, fg, bg, channelOffset); err != nil {
							return err
						}
					} else {
						if !bgPerPattern {
							_ = bgStream.nextFast()
						}
						if err := fillBlockPix(pix, strideBytes, mx+bx, my+by, smallBlock, smallBlock, fg, channelOffset); err != nil {
							return err
						}
					}
					blockIndex++
				}
			}
		}
	}

	// right stripe: small blocks only
	for my := 0; my < fullH; my += smallBlock {
		for mx := fullW; mx < w4; mx += smallBlock {
			if blockIndex >= int(blockCount) {
				return fmt.Errorf("unexpected end of blocks in right stripe")
			}
			bitType, err := typeBR.readBit()
			if err != nil {
				return err
			}
			fg := fgStream.nextFast()
			if bitType {
				var bg uint8
				if bgPerPattern {
					if bgStream.i >= bgStream.n {
						return fmt.Errorf("decodeChannel: BG stream truncated")
					}
					bg = bgStream.nextFast()
				} else {
					bg = bgStream.nextFast()
				}
				if err := drawBlockPix(pix, strideBytes, mx, my, smallBlock, smallBlock, &patternBR, fg, bg, channelOffset); err != nil {
					return err
				}
			} else {
				if !bgPerPattern {
					_ = bgStream.nextFast()
				}
				if err := fillBlockPix(pix, strideBytes, mx, my, smallBlock, smallBlock, fg, channelOffset); err != nil {
					return err
				}
			}
			blockIndex++
		}
	}

	// bottom stripe: small blocks only (including bottom-right corner)
	for my := fullH; my < h4; my += smallBlock {
		for mx := 0; mx < w4; mx += smallBlock {
			if blockIndex >= int(blockCount) {
				return fmt.Errorf("unexpected end of blocks in bottom stripe")
			}
			bitType, err := typeBR.readBit()
			if err != nil {
				return err
			}
			fg := fgStream.nextFast()
			if bitType {
				var bg uint8
				if bgPerPattern {
					if bgStream.i >= bgStream.n {
						return fmt.Errorf("decodeChannel: BG stream truncated")
					}
					bg = bgStream.nextFast()
				} else {
					bg = bgStream.nextFast()
				}
				if err := drawBlockPix(pix, strideBytes, mx, my, smallBlock, smallBlock, &patternBR, fg, bg, channelOffset); err != nil {
					return err
				}
			} else {
				if !bgPerPattern {
					_ = bgStream.nextFast()
				}
				if err := fillBlockPix(pix, strideBytes, mx, my, smallBlock, smallBlock, fg, channelOffset); err != nil {
					return err
				}
			}
			blockIndex++
		}
	}

	if blockIndex != int(blockCount) {
		return fmt.Errorf("block count mismatch: used %d of %d", blockIndex, blockCount)
	}
	if fgStream.i != fgStream.n {
		return fmt.Errorf("color stream mismatch: fg used=%d expected=%d", fgStream.i, fgStream.n)
	}
	if bgStream.i != bgStream.n {
		return fmt.Errorf("color stream mismatch: bg used=%d expected=%d", bgStream.i, bgStream.n)
	}
	return nil
}

// ycbcrToRGB converts rows yStart-yEnd of pix in place: Y, Cb, Cr to RGB,
// or without colour Y to grey.
func ycbcrToRGB(pix []byte, stride, imgW int, yStart, yEnd int, color bool) {
	for y := yStart; y < yEnd; y++ {
		row := pix[y*stride : y*stride+imgW*4]
		for x := 0; x < imgW; x++ {
			p := row[x*4 : x*4+4 : x*4+4]
			if color {
				p[0], p[1], p[2], p[3] = ycbcrPixel(p[0], p[1], p[2])
			} else {
				p[1], p[2], p[3] = p[0], p[0], 255
			}
		}
	}
}
