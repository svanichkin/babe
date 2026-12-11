package babe

import (
	"bufio"
	"bytes"
	"encoding/binary"
	"fmt"
	"image"
	"io"
	"sync"
)

// Mode is the codec an Encoder codes with.
type Mode int

const (
	ModeBlock Mode = iota // Babe block: blocks on a grid, solid or two-tone (BBL1; the command line's -b)
	ModeSplit             // Babe split: the error-split tree drawn smoothly (BSP1; -s)
	ModeText              // Babe text: text cells, a glyph and two colours each (BTX1; -t)
)

type Encoder struct {
	// Mode is the codec (ModeBlock, the zero value; ModeSplit; ModeText).
	Mode Mode

	// Ref is the reference frame's Y, Cb and Cr planes for a frame of video
	// (SplitVideoEncoder, error-split split only): a block may copy them. Nil:
	// a picture alone.
	Ref     [3][]byte
	refHalf bool // the shifts of Ref by quarter pixels (bsp_halfpel.go)
	// CopyOnly (video, with Ref; nil: none) marks the 64 x 64 tiles, by
	// rows, copied from the reference whole (SplitVideoEncoder's refresh:
	// the other tiles stay as they are).
	CopyOnly []bool

	// Parallel enables plane extraction, per-channel encoding and entropy workers.
	// Set to false to reduce goroutine overhead and allocations.
	Parallel bool

	// BTCLeaves lets textured BSP1 luma leaves carry a two-tone texture: a
	// mask of 2 x 2 pixel cells, enlarged smoothly by the decoder, around the
	// leaf's value.
	BTCLeaves bool
	// BTCFine also allows one-pixel cells: more detail, sharper and noisier.
	BTCFine bool
	// recordLuma keeps the luma's blocks and masks (the chat mode:
	// block_chat.go) in e.ch[chY].cells; chatExt leaves the luma's values
	// out of the payload (given apart).
	recordLuma, chatExt bool
	// photo: a picture, or block video's (encodeOwn), not a layer of another's.
	photo bool
	// blockPredict (block video, from blockVideoPredictFrom) stores the block mode's block
	// values as differences from the median of the decoded pixels at each
	// block's corner, the second value of a two-tone block from its first
	// (block_predict.go).
	blockPredict bool

	// Blend (split) fades the means in and out along the
	// quality scale (bsp_blend.go).
	Blend bool
	// Fast plans BSP1 without ternary (1:2:1) splits: about 1.5x faster
	// encoding for about 3-8% more bytes.
	Fast bool
	// hybrid codes noisy 8x8 BSP1 cells by the block mode itself, in a
	// layer of their own ahead of the tree (more cells at higher
	// qualities); the search plans and codes only the rest.
	hybrid bool
	// palCarry: block video's palette streams' models carried from picture
	// to picture (BlockVideoEncoder's; nil: none).
	palCarry *palCarry
	// NoScreen keeps the blend from turning the hybrid's screen layer (text
	// cells, no copies of the reference in them) on: a camera's video.
	NoScreen bool
	// splitVideo: the encoder of a SplitVideoEncoder (its frames stay
	// split's at q100: the next frame copies their planes).
	splitVideo bool

	yPlane      []uint8
	cbPlane     []uint8
	crPlane     []uint8
	losslessRGB *image.RGBA

	raw  bytes.Buffer
	bw   *bufio.Writer
	comp []byte

	ch [3]encoderChannelScratch

	packer payloadPacker

	bspRec    []*bspChannel  // last BSP1 reconstruction, for tests
	bspChans  [3]*bspChannel // reusable BSP1 channels
	bspSmooth [3][]byte      // smoothed planes of split layers
	bspLuma   *bspChannel    // the luma channel being coded
	hybridQ   int            // the blend's quality for the hybrid layer (0: the tree's)
	lossless  bool           // split q100: every cell ours, exact in RGB
	srcImg    image.Image    // the image being encoded (our cell colour coder codes its RGB)
	screen    int8           // screen content: 0 not yet told, 1 no, 2 yes
	cellMap   *cellMap       // the luma cells' features (Encoder.cells)
	text      textScratch    // the text's buffers (ModeText)
	bspHyb    []byte         // the hybrid's block layer of the current encode
}

func NewEncoder() *Encoder {
	e := &Encoder{}
	e.Parallel = true
	e.bw = bufio.NewWriter(&e.raw)
	return e
}

func (e *Encoder) ensurePlanes(w, h int) {
	n := w * h
	if cap(e.yPlane) < n {
		e.yPlane = make([]uint8, n)
		e.cbPlane = make([]uint8, n)
		e.crPlane = make([]uint8, n)
		return
	}
	e.yPlane = e.yPlane[:n]
	e.cbPlane = e.cbPlane[:n]
	e.crPlane = e.crPlane[:n]
}

func (e *Encoder) encodeChannelReuse(plane []uint8, stride, w4, h4, fullW, fullH int, useMacro bool, scratch *encoderChannelScratch) (uint32, []byte, []byte, []byte, []uint8, []uint8, error) {
	if !scratch.recordCells {
		return e.encodeChannelBody(plane, stride, w4, h4, fullW, fullH, useMacro, scratch)
	}
	n, sz, ty, pat, fg, bg, err := e.encodeChannelBody(plane, stride, w4, h4, fullW, fullH, useMacro, scratch)
	l := palLayout{w4, h4, fullW, fullH, macroBlock, smallBlock, scratch.merge}
	if err == nil && scratch.recordCells {
		// The blocks and masks kept (the chat mode: block_chat.go).
		scratch.cells, err = layoutCells(l, sz, ty, pat, nil)
	}
	return n, sz, ty, pat, fg, bg, err
}

func (e *Encoder) encodeChannelBody(plane []uint8, stride, w4, h4, fullW, fullH int, useMacro bool, scratch *encoderChannelScratch) (uint32, []byte, []byte, []byte, []uint8, []uint8, error) {
	step := scratch.quantStep
	// macro-block decision bits (only for main fullW x fullH area)
	// Precompute an upper bound on the total block count so we can
	// preallocate FG/BG slices and avoid repeated growth.
	macroGroupsX := 0
	macroGroupsY := 0
	if macroBlock > 0 {
		macroGroupsX = fullW / macroBlock
		macroGroupsY = fullH / macroBlock
	}
	macroGroupCount := macroGroupsX * macroGroupsY

	// worst-case: every macro-block is split into a full grid of small blocks
	mbs := 1
	if smallBlock > 0 {
		mbs = macroBlock / smallBlock
		if mbs < 1 {
			mbs = 1
		}
	}
	worstMainBlocks := macroGroupCount * mbs * mbs

	// right stripe: only small blocks
	rightWidth := w4 - fullW
	rightBlocks := 0
	if rightWidth > 0 && smallBlock > 0 {
		rightBlocks = (fullH / smallBlock) * (rightWidth / smallBlock)
	}

	// bottom stripe (including bottom-right corner): only small blocks
	bottomHeight := h4 - fullH
	bottomBlocks := 0
	if bottomHeight > 0 && smallBlock > 0 {
		bottomBlocks = (bottomHeight / smallBlock) * (w4 / smallBlock)
	}

	worstBlockCount := worstMainBlocks + rightBlocks + bottomBlocks
	if worstBlockCount < 0 {
		worstBlockCount = 0
	}

	scratch.sizeBuf.Reset()
	scratch.typeBuf.Reset()
	scratch.patternBuf.Reset()

	if macroGroupCount > 0 {
		scratch.sizeBuf.Grow((macroGroupCount + 7) / 8)
	}
	if worstBlockCount > 0 {
		scratch.typeBuf.Grow((worstBlockCount + 7) / 8)
	}
	// At most one pattern bit per pixel in the encoded area.
	// For smallBlock==1, patterns are only emitted for macro-blocks, so fullW*fullH is a safe bound.
	patternBits := w4 * h4
	if smallBlock == 1 {
		patternBits = fullW * fullH
	}
	if patternBits > 0 {
		scratch.patternBuf.Grow((patternBits + 7) / 8)
	}

	sizeW := newBitWriter(&scratch.sizeBuf)
	typeW := newBitWriter(&scratch.typeBuf)
	patternW := newBitWriter(&scratch.patternBuf)

	if worstBlockCount > 0 {
		if cap(scratch.fgVals) < worstBlockCount {
			scratch.fgVals = make([]uint8, 0, worstBlockCount)
			scratch.bgVals = make([]uint8, 0, worstBlockCount)
		} else {
			scratch.fgVals = scratch.fgVals[:0]
			scratch.bgVals = scratch.bgVals[:0]
		}
	} else {
		scratch.fgVals = scratch.fgVals[:0]
		scratch.bgVals = scratch.bgVals[:0]
	}

	var blockCount uint32
	height := h4
	spread := channelMacroSpread(stride, height)

	if useMacro && smallBlock == 1 && macroBlock == 2 {
		if scratch.merge {
			sizeW.writeBit(false) // never merged at 2x2 macroblocks
		}
		// Specialized hot path for the most common setting (quality >= 80):
		// - macro blocks are 2x2
		// - small blocks are 1x1 (always solid, no pattern bits)
		// This avoids canUseBigBlockChannel/encodeBlockPlane calls for the 1x1 case
		// and encodes 2x2 blocks with direct 4-byte loads.
		for my := 0; my < fullH; my += 2 {
			row0 := my * stride
			row1 := (my + 1) * stride
			for mx := 0; mx < fullW; mx += 2 {
				idx0 := row0 + mx
				idx2 := row1 + mx

				v0 := plane[idx0]
				v1 := plane[idx0+1]
				v2 := plane[idx2]
				v3 := plane[idx2+1]

				if encQuality == 100 {
					fg, bg, bits, exact := exactQuad(v0, v1, v2, v3)
					sizeW.writeBit(exact)
					if exact {
						pattern := fg != bg
						scratch.fgVals = append(scratch.fgVals, fg)
						if pattern {
							patternW.writeBits(bits, 4)
							scratch.bgVals = append(scratch.bgVals, bg)
						}
						typeW.writeBit(pattern)
						blockCount++
					} else {
						scratch.fgVals = append(scratch.fgVals, v0, v1, v2, v3)
						typeW.writeBits(0, 4)
						blockCount += 4
					}
					continue
				}

				minV := min(v0, v1, v2, v3)
				maxV := max(v0, v1, v2, v3)

				useBig := int32(maxV)-int32(minV) < blockSpread(spread, mx, my)
				sizeW.writeBit(useBig)

				if useBig {
					fg, bg, bits := quadLevels(v0, v1, v2, v3, step)
					isPattern := fg != bg

					scratch.fgVals = append(scratch.fgVals, fg)
					if isPattern {
						patternW.writeBits(bits, 4)
						scratch.bgVals = append(scratch.bgVals, bg)
					}
					typeW.writeBit(isPattern)
					blockCount++
				} else {
					// 4 solid 1x1 blocks, no pattern bits, type bits are all 0.
					scratch.fgVals = append(scratch.fgVals, quantizeLevel(v0, step), quantizeLevel(v1, step), quantizeLevel(v2, step), quantizeLevel(v3, step))
					typeW.writeBits(0, 4)
					blockCount += 4
				}
			}
		}

		// right stripe: 1x1 solid blocks only
		for my := 0; my < fullH; my++ {
			for mx := fullW; mx < w4; mx++ {
				v := plane[my*stride+mx]
				scratch.fgVals = append(scratch.fgVals, quantizeLevel(v, step))
				typeW.writeBit(false)
				blockCount++
			}
		}

		// bottom stripe: 1x1 solid blocks only (including bottom-right corner)
		for my := fullH; my < h4; my++ {
			row := my * stride
			for mx := 0; mx < w4; mx++ {
				v := plane[row+mx]
				scratch.fgVals = append(scratch.fgVals, quantizeLevel(v, step))
				typeW.writeBit(false)
				blockCount++
			}
		}

		sizeW.flush()
		typeW.flush()
		patternW.flush()

		return blockCount, scratch.sizeBuf.Bytes(), scratch.typeBuf.Bytes(), scratch.patternBuf.Bytes(), scratch.fgVals, scratch.bgVals, nil
	}

	// 2x2 small blocks without a lambda take the quick path (scratch.quad).
	quads := smallBlock == 2
	// 4x4 and 8x8 blocks the same way (scratch.square), when nothing
	// reshapes their masks.
	// The 4x4 and 8x8 blocks' sums and extremes, once (scratch.pyramid).
	pyr := macroBlock == 4 || macroBlock == 8
	if pyr {
		scratch.pyramid(plane, stride, w4, h4, macroBlock)
		if scratch.levels != nil {
			b := &scratch.pyr[macroBlock/4]
			blockLevels(b.sum, macroBlock*macroBlock, step, scratch.levels)
			step = quantTabBase
			if scratch.levels == &quantTabs[1] {
				step++
			}
			scratch.quantStep = step
		}
	}
	// Merging (block_merge.go): the macroblocks planned first, then coded
	// from the plan, the merged ones skipped.
	planned := scratch.merge && pyr && useMacro
	if scratch.merge && !planned {
		sizeW.writeBit(false)
	}
	if planned {
		scratch.planMerge(plane, stride, fullW, fullH, macroBlock, spread, &sizeW)
	}
	gw := fullW / max(1, macroBlock)
	// main macroBlock x macroBlock area
	for my := 0; my < fullH; my += macroBlock {
		for mx := 0; mx < fullW; mx += macroBlock {
			if planned {
				i := (my/macroBlock)*gw + mx/macroBlock
				r := &scratch.mRes[i]
				switch scratch.mState[i] {
				case 2:
					continue // covered by its group's leader
				case 1:
					typeW.writeBit(false) // a merged group: one solid value
					scratch.fgVals = append(scratch.fgVals, r.fg)
					blockCount++
					continue
				}
				sizeW.writeBit(r.big)
				if r.big {
					scratch.fgVals = append(scratch.fgVals, r.fg)
					if r.pat {
						patternW.writeBits(r.bits, uint8(macroBlock*macroBlock))
						scratch.bgVals = append(scratch.bgVals, r.bg)
					}
					typeW.writeBit(r.pat)
					blockCount++
					continue
				}
				// Split: as below.
			}
			var useBig bool
			switch {
			case planned:
			case !useMacro:
			case pyr:
				// canUseBigBlockChannel from the pyramid
				sp := blockSpread(spread, mx, my)
				_, lo, hi := scratch.pyr[macroBlock/4].at(mx, my, macroBlock)
				useBig = sp > 255 || sp > 0 && int32(hi)-int32(lo) < sp
			default:
				useBig = canUseBigBlockChannel(plane, stride, height, mx, my, blockSpread(spread, mx, my))
			}
			if !planned {
				sizeW.writeBit(useBig)
			}
			if useBig {
				var fg, bg uint8
				var isPattern bool
				var err error
				if macroBlock == 4 || macroBlock == 8 {
					fg, bg, isPattern = scratch.square(plane, stride, mx, my, macroBlock, &patternW)
				} else {
					fg, bg, isPattern, err = scratch.block(plane, stride, height, mx, my, macroBlock, macroBlock, &patternW)
				}
				if err != nil {
					return 0, nil, nil, nil, nil, nil, err
				}
				scratch.fgVals = append(scratch.fgVals, fg)
				if isPattern {
					scratch.bgVals = append(scratch.bgVals, bg)
				}
				typeW.writeBit(isPattern)
				blockCount++
			} else {
				// grid of smallBlock x smallBlock blocks covering the macroBlock area
				if quads {
					for by := 0; by < macroBlock; by += 2 {
						for bx := 0; bx < macroBlock; bx += 2 {
							fg, bg, isPattern := scratch.quad(plane, stride, mx+bx, my+by, &patternW)
							scratch.fgVals = append(scratch.fgVals, fg)
							if isPattern {
								scratch.bgVals = append(scratch.bgVals, bg)
							}
							typeW.writeBit(isPattern)
							blockCount++
						}
					}
					continue
				}
				for by := 0; by < macroBlock; by += smallBlock {
					for bx := 0; bx < macroBlock; bx += smallBlock {
						xx, yy := mx+bx, my+by
						// for smallBlock > 1 we also emit pattern bits; for smallBlock == 1 we skip pattern bits
						var pw *bitWriter
						if smallBlock > 1 {
							pw = &patternW
						}
						var fg, bg uint8
						var isPattern bool
						var err error
						if smallBlock == 4 {
							fg, bg, isPattern = scratch.square(plane, stride, xx, yy, 4, pw)
						} else {
							fg, bg, isPattern, err = scratch.block(plane, stride, height, xx, yy, smallBlock, smallBlock, pw)
						}
						if err != nil {
							return 0, nil, nil, nil, nil, nil, err
						}
						scratch.fgVals = append(scratch.fgVals, fg)
						if isPattern {
							scratch.bgVals = append(scratch.bgVals, bg)
						}
						typeW.writeBit(isPattern)
						blockCount++
					}
				}
			}
		}
	}

	// right stripe: small blocks only
	for my := 0; my < fullH; my += smallBlock {
		for mx := fullW; mx < w4; mx += smallBlock {
			if quads {
				fg, bg, isPattern := scratch.quad(plane, stride, mx, my, &patternW)
				scratch.fgVals = append(scratch.fgVals, fg)
				if isPattern {
					scratch.bgVals = append(scratch.bgVals, bg)
				}
				typeW.writeBit(isPattern)
				blockCount++
				continue
			}
			var pw *bitWriter
			if smallBlock > 1 {
				pw = &patternW
			}
			var fg, bg uint8
			var isPattern bool
			var err error
			if smallBlock == 4 {
				fg, bg, isPattern = scratch.square(plane, stride, mx, my, 4, pw)
			} else {
				fg, bg, isPattern, err = scratch.block(plane, stride, height, mx, my, smallBlock, smallBlock, pw)
			}
			if err != nil {
				return 0, nil, nil, nil, nil, nil, err
			}
			scratch.fgVals = append(scratch.fgVals, fg)
			if isPattern {
				scratch.bgVals = append(scratch.bgVals, bg)
			}
			typeW.writeBit(isPattern)
			blockCount++
		}
	}
	// bottom stripe: small blocks only (including bottom-right corner)
	for my := fullH; my < h4; my += smallBlock {
		for mx := 0; mx < w4; mx += smallBlock {
			if quads {
				fg, bg, isPattern := scratch.quad(plane, stride, mx, my, &patternW)
				scratch.fgVals = append(scratch.fgVals, fg)
				if isPattern {
					scratch.bgVals = append(scratch.bgVals, bg)
				}
				typeW.writeBit(isPattern)
				blockCount++
				continue
			}
			var pw *bitWriter
			if smallBlock > 1 {
				pw = &patternW
			}
			var fg, bg uint8
			var isPattern bool
			var err error
			if smallBlock == 4 {
				fg, bg, isPattern = scratch.square(plane, stride, mx, my, 4, pw)
			} else {
				fg, bg, isPattern, err = scratch.block(plane, stride, height, mx, my, smallBlock, smallBlock, pw)
			}
			if err != nil {
				return 0, nil, nil, nil, nil, nil, err
			}
			scratch.fgVals = append(scratch.fgVals, fg)
			if isPattern {
				scratch.bgVals = append(scratch.bgVals, bg)
			}
			typeW.writeBit(isPattern)
			blockCount++
		}
	}

	sizeW.flush()
	typeW.flush()
	patternW.flush()

	return blockCount, scratch.sizeBuf.Bytes(), scratch.typeBuf.Bytes(), scratch.patternBuf.Bytes(), scratch.fgVals, scratch.bgVals, nil
}

// channelMacroSpread is the level spread below which a macroblock is coded whole.
func channelMacroSpread(stride, height int) int32 {
	fallback := encQuality != 100 && smallBlock == 1 && macroBlock == 8 && (stride%4 != 0 || height%4 != 0)
	if scaleSpread >= 0 && !fallback {
		return scaleSpread
	}
	spread := allowedMacroSpreadForQuality(encQuality)
	if fallback {
		// The fallback geometry is constant across qualities, so its threshold
		// must vary continuously rather than reset at the usual block bands.
		rem := 100*256 - qualityProfileFP
		spread = 256 + int32(int64(rem)*int64(rem)*255/(100*100*256))
	}
	if encQuality == 0 {
		// Every possible 8-bit spread fits; q0 uses the existing 8x8 blocks.
		spread = 256 * 256
	}
	return spread
}

// Encode codes img at quality (0-100). The block mode's file is the
// Encoder's own buffer, valid only until its next Encode (a camera's frames
// coded without an allocation each): copy it to keep it longer.
func (e *Encoder) Encode(img image.Image, quality int, bwmode bool) ([]byte, error) {
	b := img.Bounds()
	switch {
	case e.Mode == ModeText:
		// text cells, the quality over their scales (TextScale).
		return e.text.encode(img, TextScale(quality, b.Dx(), b.Dy()))
	}
	if e.Mode == ModeSplit && quality >= 100 && !bwmode && !e.splitVideo {
		// A photograph without transparency: the lossless photo coder (not
		// split video's frames: their references are split's planes).
		if im := photoLosslessRGBA(img); im != nil {
			return encodePhotoLossless(im), nil
		}
	}
	if e.padded(b.Dx(), b.Dy(), quality) {
		return e.encodePadded(img, quality, bwmode)
	}
	return e.encodeOwn(img, quality, bwmode)
}

// encodeOwn is encode with the low qualities' ways (block_levels.go): a
// picture, or a keyframe or an atlas of block video.
func (e *Encoder) encodeOwn(img image.Image, quality int, bwmode bool) ([]byte, error) {
	e.photo = true
	defer func() { e.photo = false }()
	return e.encode(img, quality, bwmode)
}

// encode is Encode at the block mode's own quality.
func (e *Encoder) encode(img image.Image, quality int, bwmode bool) ([]byte, error) {
	codecStateMu.Lock()
	defer codecStateMu.Unlock()

	// The cell map is made again for each picture: it is keyed by the plane,
	// and the planes are reused (an Encoder coding a camera's frames).
	e.cellMap = nil
	encodeBW = bwmode

	if err := setBlocksForQuality(quality); err != nil {
		return nil, err
	}
	b := img.Bounds()
	w, h := b.Dx(), b.Dy()
	if err := checkImageSize(w, h); err != nil {
		return nil, err
	}
	// The block mode's own scale (blockScale, or blockKnobs by
	// hand); the split and hybrid modes keep the first curve.
	scaled := e.Mode != ModeSplit && !e.hybrid && encQuality != 100
	var knobs blockKnobs
	photoTone := 0
	scaleSpread = -1
	if scaled {
		knobs = blockScale(encQuality)
		if e.photo {
			knobs, photoTone = photoKnobs(encQuality, knobs)
		}
		smallBlock, macroBlock = knobs.Macro/2, knobs.Macro
		scaleSpread = knobs.Spread
		defer func() { scaleSpread = -1 }()
	}
	if encQuality != 100 && (w%4 != 0 || h%4 != 0) {
		// Whole-pixel edge blocks prevent black strips at image dimensions that
		// are not divisible by the coarser block sizes.
		smallBlock, macroBlock = 1, 8
	}

	yStep, cStep := quantStepsForQuality(encQuality)
	chromaFP := qualityProfileFP
	chromaSolid := max(0, (40*256-chromaFP)/40)
	if scaled {
		yStep, cStep, chromaSolid = knobs.YStep, knobs.CStep, knobs.ChromaSolid
	}
	e.ch[chY].quantStep = yStep
	e.ch[chCb].quantStep = cStep
	e.ch[chCr].quantStep = cStep
	e.ch[chY].solidThreshold = 0
	e.ch[chY].toneMin = photoTone
	e.ch[chCb].solidThreshold = chromaSolid
	e.ch[chCr].solidThreshold = e.ch[chCb].solidThreshold

	// split q100 is lossless by its own means: the tree with every cell
	// (the part cells along the border too) coded by our cell colour coder
	// exact in RGB, pasted over the picture last (encodeBSP).
	splitLossless := encQuality == 100 && e.Blend && e.Mode == ModeSplit && !bwmode

	e.ensurePlanes(w, h)
	if encQuality == 100 && !splitLossless {
		if err := e.extractLosslessPlanes(img, bwmode); err != nil {
			return nil, err
		}
	} else if e.Parallel {
		e.srcImg = img
		defer func() { e.srcImg = nil }()
		extractYCbCrPlanesInto(img, e.yPlane, e.cbPlane, e.crPlane)
	} else {
		e.srcImg = img
		defer func() { e.srcImg = nil }()
		extractYCbCrPlanesIntoSerial(img, e.yPlane, e.cbPlane, e.crPlane)
	}
	// Split: BSP1 (bsp_encode.go); q100 stays lossless.
	if e.Mode == ModeSplit && (encQuality != 100 || splitLossless) {
		return e.encodeBSP(w, h, encQuality, !encodeBW)
	}
	if scaled {
		if knobs.LumaSmooth > 0 {
			smoothLowQualityLuma(e.yPlane, w, h, knobs.LumaSmooth)
		}
	} else if qualityProfileFP < 35*256 {
		remaining := 35*256 - qualityProfileFP
		threshold := int(int64(remaining) * int64(remaining) * 255 / (35 * 35 * 256 * 256))
		smoothLowQualityLuma(e.yPlane, w, h, threshold)
	}

	e.ch[chY].mKey = nil
	if e.chatExt && macroBlock >= 4 {
		e.chatLayout(w, h, yStep)
	}
	for c := range e.ch {
		// The chroma's levels from the picture (block_levels.go).
		e.ch[c].levels = nil
		if c != chY && scaled && e.photo && cStep >= blockLevelsFrom {
			e.ch[c].levels = &quantTabs[c-chCb]
		}
	}

	// Decide which channels will be stored. Y is always present; Cb/Cr
	// may be omitted in grayscale mode.
	channelsMask := byte(channelFlagY)
	if encQuality == 100 {
		channelsMask |= channelFlagLossless
	}
	// Flat macroblocks merged (block_merge.go): the plain block mode's.
	merge := encQuality != 100 && !e.blockPredict && macroBlock > smallBlock &&
		e.Mode != ModeSplit && !e.hybrid
	if merge {
		channelsMask |= channelFlagMerge
	}
	for c := range e.ch {
		e.ch[c].recordCells = e.recordLuma && c == chY
	}
	for c := range e.ch {
		e.ch[c].merge = merge
		e.ch[c].mergeMin = blockMergeMin
	}
	if !encodeBW {
		channelsMask |= channelFlagCb | channelFlagCr
	}

	e.raw.Reset()
	e.bw.Reset(&e.raw)

	w4 := (w / smallBlock) * smallBlock
	h4 := (h / smallBlock) * smallBlock
	if w4 == 0 || h4 == 0 {
		return nil, fmt.Errorf("image too small for %dx%d blocks: %dx%d", smallBlock, smallBlock, w, h)
	}
	fullW := (w4 / macroBlock) * macroBlock
	fullH := (h4 / macroBlock) * macroBlock

	if macroBlock < smallBlock || macroBlock%smallBlock != 0 {
		return nil, fmt.Errorf("macroBlock (%d) must be >= smallBlock (%d) and a multiple of it",
			macroBlock, smallBlock)
	}
	useMacro := macroBlock > smallBlock

	// --- Write header ---
	if _, err := e.bw.WriteString(codec); err != nil {
		return nil, err
	}
	if err := writeU16BE(e.bw, uint16(smallBlock)); err != nil {
		return nil, err
	}
	if err := writeU16BE(e.bw, uint16(macroBlock)); err != nil {
		return nil, err
	}
	// channels mask: which Y/Cb/Cr planes are stored.
	if err := e.bw.WriteByte(channelsMask); err != nil {
		return nil, err
	}
	if err := writeU32BE(e.bw, uint32(w)); err != nil {
		return nil, err
	}
	if err := writeU32BE(e.bw, uint32(h)); err != nil {
		return nil, err
	}

	var channels [3]encodeChannelSpec
	chCount := 1
	channels[0] = encodeChannelSpec{id: chY, plane: e.yPlane}
	if !encodeBW {
		channels[1] = encodeChannelSpec{id: chCb, plane: e.cbPlane}
		channels[2] = encodeChannelSpec{id: chCr, plane: e.crPlane}
		chCount = 3
	}

	if e.Parallel {
		// Encode channels in parallel; scratch is per-channel so it's safe to reuse.
		var results [3]encodeChannelResult
		var wg sync.WaitGroup
		for i := 0; i < chCount; i++ {
			wg.Add(1)
			ch := channels[i]
			go encodeChannelWorker(e, &results[i], ch.plane, w, w4, h4, fullW, fullH, useMacro, &e.ch[ch.id], &wg)
		}
		wg.Wait()

		for i := 0; i < chCount; i++ {
			res := results[i]
			if res.err != nil {
				return nil, res.err
			}

			// number of blocks for this channel
			if err := writeU32BE(e.bw, res.blockCount); err != nil {
				return nil, err
			}
			// write size stream for this channel
			if err := writeU32BE(e.bw, uint32(len(res.sizeBytes))); err != nil {
				return nil, err
			}
			if _, err := e.bw.Write(res.sizeBytes); err != nil {
				return nil, err
			}
			// write type stream for this channel
			if err := writeU32BE(e.bw, uint32(len(res.typeBytes))); err != nil {
				return nil, err
			}
			if _, err := e.bw.Write(res.typeBytes); err != nil {
				return nil, err
			}
			// write pattern stream for this channel
			if err := writeU32BE(e.bw, uint32(len(res.patternBytes))); err != nil {
				return nil, err
			}
			if _, err := e.bw.Write(res.patternBytes); err != nil {
				return nil, err
			}

			if e.chatExt && channels[i].id == chY {
				res.fgVals, res.bgVals = nil, nil // the chat mode's: given apart
			}
			if err := writeU32BE(e.bw, uint32(len(res.fgVals))); err != nil {
				return nil, err
			}
			if err := writeDeltaPackedBytes(e.bw, res.fgVals); err != nil {
				return nil, err
			}

			if err := writeU32BE(e.bw, uint32(len(res.bgVals))); err != nil {
				return nil, err
			}
			if err := writeDeltaPackedBytes(e.bw, res.bgVals); err != nil {
				return nil, err
			}
		}
	} else {
		// Encode channels sequentially (no additional goroutines).
		for i := 0; i < chCount; i++ {
			ch := channels[i]
			scratch := &e.ch[ch.id]
			blockCount, sizeBytes, typeBytes, patternBytes, fgVals, bgVals, err := e.encodeChannelReuse(ch.plane, w, w4, h4, fullW, fullH, useMacro, scratch)
			if err != nil {
				return nil, err
			}

			if err := writeU32BE(e.bw, blockCount); err != nil {
				return nil, err
			}
			if err := writeU32BE(e.bw, uint32(len(sizeBytes))); err != nil {
				return nil, err
			}
			if _, err := e.bw.Write(sizeBytes); err != nil {
				return nil, err
			}
			if err := writeU32BE(e.bw, uint32(len(typeBytes))); err != nil {
				return nil, err
			}
			if _, err := e.bw.Write(typeBytes); err != nil {
				return nil, err
			}
			if err := writeU32BE(e.bw, uint32(len(patternBytes))); err != nil {
				return nil, err
			}
			if _, err := e.bw.Write(patternBytes); err != nil {
				return nil, err
			}

			if e.chatExt && ch.id == chY {
				fgVals, bgVals = nil, nil // the chat mode's: given apart
			}
			if err := writeU32BE(e.bw, uint32(len(fgVals))); err != nil {
				return nil, err
			}
			if err := writeDeltaPackedBytes(e.bw, fgVals); err != nil {
				return nil, err
			}

			if err := writeU32BE(e.bw, uint32(len(bgVals))); err != nil {
				return nil, err
			}
			if err := writeDeltaPackedBytes(e.bw, bgVals); err != nil {
				return nil, err
			}
		}
	}

	if err := e.bw.Flush(); err != nil {
		return nil, err
	}

	raw := e.raw.Bytes()
	if e.blockPredict {
		// Predicted values (block_predict.go).
		var err error
		if raw, err = predictPayload(raw, true, e.Parallel); err != nil {
			return nil, err
		}
	}
	e.packer.carry = e.palCarry
	comp, err := e.packer.compress(raw, e.comp[:0], e.Parallel)
	if err != nil {
		return nil, err
	}
	e.comp = comp
	return e.comp, nil
}

func (e *Encoder) EncodeTo(w io.Writer, img image.Image, quality int, bwmode bool) error {
	comp, err := e.Encode(img, quality, bwmode)
	if err != nil {
		return err
	}
	_, err = w.Write(comp)
	return err
}

// Encode runs the BABE encoder with three fully independent channel streams (Y, Cb, Cr).
// Each channel has its own block list, size stream, pattern stream, and FG/BG levels.
func Encode(img image.Image, quality int, bwmode bool) ([]byte, error) {
	e := NewEncoder()
	return e.Encode(img, quality, bwmode)
}

func readPatternComposite(br *bitReader, bw, bh int) (uint64, error) {
	if bw == 6 && bh == 6 && smallBlock == 3 && macroBlock == 6 {
		var out uint64
		for qy := 0; qy < 2; qy++ {
			for qx := 0; qx < 2; qx++ {
				hi, err := br.readBits(8)
				if err != nil {
					return 0, err
				}
				lo, err := br.readBits(1)
				if err != nil {
					return 0, err
				}
				subBits := (uint16(hi) << 1) | uint16(lo)
				for yy := 0; yy < 3; yy++ {
					for xx := 0; xx < 3; xx++ {
						srcShift := 8 - (yy*3 + xx)
						dstY := qy*3 + yy
						dstX := qx*3 + xx
						dstShift := 35 - (dstY*6 + dstX)
						if ((subBits >> srcShift) & 1) != 0 {
							out |= uint64(1) << dstShift
						}
					}
				}
			}
		}
		return out, nil
	}
	if bw == 8 && bh == 8 && smallBlock == 4 && macroBlock == 8 {
		var out uint64
		for qy := 0; qy < 2; qy++ {
			for qx := 0; qx < 2; qx++ {
				sub, err := br.readBits(8)
				if err != nil {
					return 0, err
				}
				sub2, err := br.readBits(8)
				if err != nil {
					return 0, err
				}
				subBits := (uint16(sub) << 8) | uint16(sub2)
				for yy := 0; yy < 4; yy++ {
					for xx := 0; xx < 4; xx++ {
						srcShift := 15 - (yy*4 + xx)
						dstY := qy*4 + yy
						dstX := qx*4 + xx
						dstShift := 63 - (dstY*8 + dstX)
						if ((subBits >> srcShift) & 1) != 0 {
							out |= uint64(1) << dstShift
						}
					}
				}
			}
		}
		return out, nil
	}
	if bw*bh <= 8 {
		v, err := br.readBits(uint8(bw * bh))
		return uint64(v), err
	}
	var out uint64
	remaining := bw * bh
	for remaining > 0 {
		chunk := 8
		if remaining < chunk {
			chunk = remaining
		}
		part, err := br.readBits(uint8(chunk))
		if err != nil {
			return 0, err
		}
		out = (out << chunk) | uint64(part)
		remaining -= chunk
	}
	return out, nil
}

// readChannelSegment returns a zero-copy slice of the next channel stream
// (as written by Encode) from the decompressed payload. It advances *pos
// to the byte immediately after this segment.
func readChannelSegment(data []byte, pos *int) ([]byte, error) {
	start := *pos

	readU32 := func(label string) (uint32, error) {
		if len(data)-*pos < 4 {
			return 0, fmt.Errorf("readChannelSegment: truncated while reading %s", label)
		}
		v := binary.BigEndian.Uint32(data[*pos : *pos+4])
		*pos += 4
		return v, nil
	}

	// blockCount (4 bytes) – we don't need the value here, just skip it.
	if _, err := readU32("blockCount"); err != nil {
		return nil, err
	}

	// sizeStreamLen (4 bytes) + payload
	sizeStreamLen, err := readU32("sizeStreamLen")
	if err != nil {
		return nil, err
	}
	if uint32(len(data)-*pos) < sizeStreamLen {
		return nil, fmt.Errorf("readChannelSegment: truncated size stream")
	}
	*pos += int(sizeStreamLen)

	// typeStreamLen (4 bytes) + payload
	typeStreamLen, err := readU32("typeStreamLen")
	if err != nil {
		return nil, err
	}
	if uint32(len(data)-*pos) < typeStreamLen {
		return nil, fmt.Errorf("readChannelSegment: truncated type stream")
	}
	*pos += int(typeStreamLen)

	// patternLen (4 bytes) + payload
	patternLen, err := readU32("patternLen")
	if err != nil {
		return nil, err
	}
	if uint32(len(data)-*pos) < patternLen {
		return nil, fmt.Errorf("readChannelSegment: truncated pattern stream")
	}
	*pos += int(patternLen)

	// FG packed length (4 bytes) + payload
	fgPackedLen, err := readU32("FG packedLen")
	if err != nil {
		return nil, err
	}
	if uint32(len(data)-*pos) < fgPackedLen {
		return nil, fmt.Errorf("readChannelSegment: truncated FG packed data")
	}
	*pos += int(fgPackedLen)

	// BG packed length (4 bytes) + payload
	bgPackedLen, err := readU32("BG packedLen")
	if err != nil {
		return nil, err
	}
	if uint32(len(data)-*pos) < bgPackedLen {
		return nil, fmt.Errorf("readChannelSegment: truncated BG packed data")
	}
	*pos += int(bgPackedLen)

	end := *pos
	if end < start || end > len(data) {
		return nil, fmt.Errorf("readChannelSegment: invalid segment bounds")
	}

	return data[start:end], nil
}
