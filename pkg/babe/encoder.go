package babe

import (
	"bufio"
	"bytes"
	"encoding/binary"
	"fmt"
	"github.com/svanichkin/Babe/internal/textmap"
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

	// LumaGlyphsOnly experimentally codes BSP1 luma with glyph leaves only
	// (flat, mask or line), without smooth leaves.
	LumaGlyphsOnly bool

	// LumaLayers experimentally codes BSP1 luma as a smooth layer of
	// gradients plus a separate detail layer of glyphs.
	LumaLayers bool

	// LumaSplit experimentally codes BSP1 luma as an error-split binary
	// tree of filled blocks (bsp_split.go).
	LumaSplit bool

	// ChromaSplit experimentally codes BSP1 Cb and Cr the same way.
	ChromaSplit bool
	// JointSplit codes split chroma in the luma tree: one split structure,
	// three values per leaf (needs LumaSplit, ChromaSplit and colour).
	JointSplit bool
	// TernaryThin also searches ternary splits across sides of 4 on thin
	// blocks (lines one pixel wide, as in charts and screenshots). By
	// default only sides of 8 and more are searched: faster, the same format.
	TernaryThin bool
	// BTCLeaves lets textured BSP1 luma leaves carry a two-tone texture: a
	// mask of 2 x 2 pixel cells, enlarged smoothly by the decoder, around the
	// leaf's value.
	BTCLeaves bool
	// BTCFine also allows one-pixel cells: more detail, sharper and noisier.
	BTCFine bool
	// Curves (experimental, -curves=N, 1 to 4) codes the edges as curves
	// with their side colours, drawn over the decoded image (bsp_curves.go).
	Curves int
	// CurveCells (experimental, -curvecells=N) codes the cells the edge
	// curves of level N pass through by the hybrid's block layer (glyphs);
	// the curves are not stored.
	CurveCells int
	// CurveWeight (experimental, -curvew=W[:L]) weighs the tree's errors W times
	// in the cells the edge curves (of level 4) pass through, so the tree
	// splits finer along edges; the curves are not stored.
	CurveWeight float64
	// CurveWeightLevel is the level (1 to 4) of those curves (0: 4).
	CurveWeightLevel int
	// CurveOuter (-curveout) keeps the outer edge curves alone, those seen
	// from the image's border, for Curves, CurveCells and CurveWeight.
	CurveOuter bool
	// CurveLost (experimental, -curvelost=T) keeps the edge curves only
	// where the decoded image lost at least T levels of the luma step
	// across the edge (0: all edges).
	CurveLost float64
	// CurveLuma (experimental, -curveluma) codes and draws the edge curves
	// in luma alone, without chroma.
	CurveLuma bool
	// curveMin and curveCalm (the blend sets them by quality) keep the edge
	// curves at least L pixels long turning at most D degrees per 10 pixels
	// (0: any); curveBudget keeps the most valuable edge curves (the luma
	// step the tree lost along them) within B bytes.
	curveMin, curveCalm float64
	curveBudget         int
	// BlendCurves and BlendGrain (-curves, -grain with split): the blend
	// adds its edge curves (below q15) and its film grain (fading out by
	// q66); by default neither.
	BlendCurves, BlendGrain bool
	// HybridBlocks (-hblock=M[:S]) sets the block layer's macroblock and
	// small block sides (zero: by quality; see ValidHybridBlocks).
	HybridBlocks [2]int
	// BlockChroma (experimental) codes the block mode's chroma as one
	// solid value per macroblock: no two-tone chroma blocks.
	BlockChroma bool
	// BlockSolidLuma (experimental, 0: off; block mode and the block
	// cells of Hybrid) keeps a block luma block
	// two-tone only when its squared error saving exceeds c·step² per bit
	// of its second value and mask.
	BlockSolidLuma float64
	// BlockCtx (experimental) also packs the block streams with
	// adaptive context models: bits by the bits before them, values by the
	// magnitude of the one before (each stream keeps its smallest packing).
	BlockCtx bool
	// BlockMask (-cmask) also tries the masks of 4x4 and larger blocks
	// context coded (method 22: the place in the mask and the neighbouring
	// pixels' mask bits), keeping the smaller packing.
	BlockMask bool
	// Cells, when set, counts the masks of the block pictures coded
	// (block_cells.go); the files are not changed.
	Cells *CellStats
	// Palette, when set, codes the masks by this palette learnt from the
	// stream (block_palette.go; its decoder's: BlockVideoEncoder), not the
	// built-in one.
	Palette *AdaptivePalette
	// recordLuma keeps the luma's blocks and masks (the chat mode:
	// block_chat.go) in e.ch[chY].cells; chatExt leaves the luma's values
	// out of the payload (given apart).
	recordLuma, chatExt bool
	// photo: a picture, or block video's (encodeOwn), not a layer of another's.
	photo bool
	// BlockPalette (experimental) writes 4x4 and 8x8 masks as indices
	// into the palette of cells learnt from calls (block_palette.go).
	BlockPalette bool
	// BlockPredict (-cpred, experimental) stores the block mode's block
	// values as differences from the median of the decoded pixels at each
	// block's corner, the second value of a two-tone block from its first
	// (block_predict.go).
	BlockPredict bool
	// BlockGlyphs (-cglyph, experimental) draws the block mode's
	// two-tone 8x8 blocks with two tiles of the text's glyphs, the file holding
	// only their numbers (block_glyphs.go).
	BlockGlyphs bool

	// TextCellScale (-ctext=s, experimental, s > 0): the picture as one frame
	// of text cells of about 4s x 8s pixels, never finer than 4x8 (s
	// below 1 is 1; text.go).
	TextCellScale float64
	// TextDirect (-ctextdirect, experimental): with TextCellScale, the
	// picture not resampled to the cells' pixels: the text coder reads each from the
	// picture's pixel under it.
	TextDirect bool
	// BlockStepMax (experimental, 0: none) caps the block mode's
	// luma and chroma quantization steps (the steps are the encoder's
	// alone: the values go into the file as they are).
	BlockStepMax [2]int
	// BlockChromaQ (experimental, 0: none) holds the chroma back: below
	// the quality, the chroma's quantization step and its solid blocks'
	// threshold are this quality's (the encoder's alone, as the steps). From
	// the block q15 to q21 the bytes go to the chroma alone while the
	// luma stays at the 4x4 blocks' (docs/BSP1_EXPERIMENTS.md).
	BlockChromaQ int
	// BlockKnobs (measurements, cmd/blockscale): the block mode's
	// parameters by hand instead of its scale's at the quality.
	BlockKnobs *BlockKnobs
	// HybridHalfMask stores the masks of the hybrid's block mode's blocks of 4
	// and 8 pixels at half resolution (a bit per 2x2 square). The command
	// line's -hybrid turns it on, with HybridFlatChroma and HybridCompact.
	HybridHalfMask bool
	// HybridFlatChroma codes the chroma of the hybrid's
	// block cells as one solid value per macroblock.
	HybridFlatChroma bool
	// HybridCompact codes the hybrid's cell map a bit per
	// cell in contexts and its stream lengths shorter. It also stores the
	// second level as within-block contrast and omits implied flat-chroma
	// streams. These flags require an updated hybrid decoder.
	HybridCompact bool
	// HybridCtxSecond (-h2ctx, experimental) codes the second values of the
	// hybrid's two-tone blocks context coded with the first values.
	HybridCtxSecond bool
	// hybridHF (the blend sets it) is the hybrid's noise threshold from A at
	// q0 to B at q99 as B + (A-B)(1-t^P), t = q/99: P > 1 keeps it near A
	// longer (1: straight; 0: the default); QS its quality from.
	hybridHF [4]float64
	// HybridShare (experimental, -hybshare=P), with hybridHF's QS: the
	// hybrid takes the share t^P of its candidate cells, the noisiest first,
	// t the way from QS to q99, instead of a noise threshold.
	HybridShare float64
	// PalTest (-paltest, measurements): prints the block cells' pixels
	// coded three more ways beside the layer (bsp_paltest.go).
	PalTest bool
	// ScreenTol (experimental, -screen=TY,TC): on screen content every
	// cell is coded by our cell colour coder; ScreenTol-1 packs the luma
	// and chroma tolerances (bytes 0 and 1); 0: off.
	ScreenTol int
	// Segment (experimental, -segment): on screen content our cell colour
	// coder takes blocks from 256 down to 16 labelled by their cells
	// (bsp_segment.go) instead of whole 64x64 tiles.
	Segment bool
	// CellMapOut (-cellmap=FILE): a PNG of the luma cells' kinds and
	// which coder takes them (bsp_cellmapimg.go).
	CellMapOut string

	// TextNN routes learned text/graphics cells through the exact colour coder.
	// Experimental; the photo tree handles the remaining cells.
	TextNN bool
	// TextNNThreshold is the score threshold (1..255); zero uses 160.
	TextNNThreshold int
	textDetector    textmap.Detector
	// Blend (split unless -noblend) fades the means in and out along the
	// quality scale (bsp_blend.go).
	Blend bool
	// Fast plans BSP1 without ternary (1:2:1) splits: about 1.5x faster
	// encoding for about 3-8% more bytes.
	Fast bool
	// FilmGrain measures the source's grain and codes a model of it, which
	// the decoder synthesizes on large BSP1 leaves (off: none; the noise
	// does not match the source's, so it costs PSNR and SSIM).
	FilmGrain bool
	// Denoise (experimental, -denoise[=k], with FilmGrain) takes the source's
	// noise out before coding (a bilateral filter of range k times the
	// measured noise) and lays the grain over every leaf.
	Denoise float64
	// Hybrid codes noisy 8x8 BSP1 cells by the block mode itself, in a
	// layer of their own ahead of the tree (more cells at higher
	// qualities); the search plans and codes only the rest.
	Hybrid bool
	// palCarry: block video's palette streams' models carried from picture
	// to picture (BlockVideoEncoder's; nil: none).
	palCarry *palCarry
	// NoScreen keeps the blend from turning the hybrid's screen layer (text
	// cells, no copies of the reference in them) on: a camera's video.
	NoScreen bool
	// MinSide (2, 4, 8, 16 or 32) keeps BSP1 luma blocks from splitting into a
	// side below it: the smallest blocks are leaves, textured where that
	// pays (experimental; 0: down to single pixels).
	MinSide int

	// LegacySplit keeps the earlier BSP1 split decisions and reconstruction.
	LegacySplit bool

	yPlane      []uint8
	cbPlane     []uint8
	crPlane     []uint8
	losslessRGB *image.RGBA

	raw  bytes.Buffer
	bw   *bufio.Writer
	comp []byte

	ch [3]encoderChannelScratch

	packer payloadPacker

	bspRec       []*bspChannel  // last BSP1 reconstruction, for tests
	bspChans     [4]*bspChannel // reusable BSP1 channels
	bspSmooth    [3][]byte      // smoothed planes of split layers
	bspLuma      *bspChannel    // the luma channel being coded (grain)
	grainScale   float64        // the blend's grain strength (0: full)
	hybridQ      int            // the blend's quality for the hybrid threshold (0: the tree's)
	lossless     bool           // split q100: every cell ours, exact in RGB
	blendScreen  bool           // the blend's hybrid starts at blendScreenQS on screen content
	srcImg       image.Image    // the image being encoded (our cell colour coder codes its RGB)
	blendCurves  bool           // the blend set the curves (none on screen content)
	blendGrain   bool           // the blend set the grain (none on screen content)
	screen       int8           // screen content: 0 not yet told, 1 no, 2 yes
	cellMap      *cellMap       // the luma cells' features (Encoder.cells)
	text         textScratch    // the text's buffers (-ctext)
	curveDecoder *Decoder       // reusable base reconstruction for curve colour prediction
	bspDetail    []byte
	bspHyb       []byte    // the hybrid's block layer of the current encode
	fgOrig       [3][]byte // Denoise: the planes before the filter, for the grain
	eqLuma       bool      // this picture's planes are equal luma (colour_eq.go)
	eqPre        bool      // the planes were made in equal luma (encode)
	eqInput      bool      // the pictures given hold equal-luma planes already (split video)
	detY         []byte    // a picture's equal luma, the detectors' (detLuma)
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
	if !scratch.palOn && !scratch.recordCells {
		return e.encodeChannelBody(plane, stride, w4, h4, fullW, fullH, useMacro, scratch)
	}
	n, sz, ty, pat, fg, bg, err := e.encodeChannelBody(plane, stride, w4, h4, fullW, fullH, useMacro, scratch)
	l := palLayout{w4, h4, fullW, fullH, macroBlock, smallBlock, scratch.merge}
	if err == nil && scratch.recordCells {
		// The blocks and masks kept (the chat mode: block_chat.go).
		scratch.cells, err = layoutCells(l, sz, ty, pat, nil)
	}
	if err == nil && scratch.palOn {
		// The palettes (block_palette.go): the masks as ever, then the
		// stream rewritten by the channel's layout.
		pat, err = scratch.palTransform(l, sz, ty, pat, encQuality)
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

				useBig := scratch.wholeMacro || int32(maxV)-int32(minV) < blockSpread(spread, mx, my)
				sizeW.writeBit(useBig)

				if useBig && scratch.wholeMacro {
					// One solid value for the 2x2 block.
					scratch.fgVals = append(scratch.fgVals, quantizeLevel(byte((uint32(v0)+uint32(v1)+uint32(v2)+uint32(v3))/4), step))
					typeW.writeBit(false)
					blockCount++
				} else if useBig {
					fg, bg, bits := quadLevels(v0, v1, v2, v3, step)
					isPattern := fg != bg
					if isPattern && scratch.lambda > 0 {
						if v, solid := rdSolid(plane, stride, mx, my, 2, 2, fg, bg, bits, step, scratch.lambda); solid {
							fg, bg, isPattern = v, v, false
						}
					}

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
	quads := smallBlock == 2 && scratch.lambda == 0
	// 4x4 and 8x8 blocks the same way (scratch.square), when nothing
	// reshapes their masks.
	squares := !encodeDither && !encodePattern2 && !scratch.glyph && scratch.lambda == 0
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
	planned := scratch.merge && pyr && squares && useMacro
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
						scratch.writeMask(&patternW, r.bits, macroBlock)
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
			case scratch.wholeMacro:
				useBig = true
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
				if squares && (macroBlock == 4 || macroBlock == 8) {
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
						if squares && smallBlock == 4 {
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
			if squares && smallBlock == 4 {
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
			if squares && smallBlock == 4 {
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
		return e.text.encode(img, TextScale(quality, b.Dx(), b.Dy()), e.TextDirect)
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
	return e.encode(img, quality, bwmode, e.BlockChromaQ)
}

// encode is Encode at the block mode's own quality, the chroma held at
// chromaQ (Encoder.BlockChromaQ).
func (e *Encoder) encode(img image.Image, quality int, bwmode bool, chromaQ int) ([]byte, error) {
	if e.TextCellScale > 0 && e.Mode == ModeBlock && quality < 100 {
		return e.text.encode(img, e.TextCellScale, e.TextDirect)
	}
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
	// The block mode's own scale (blockScale, or BlockKnobs by
	// hand); the split and hybrid modes keep the first curve.
	scaled := e.Mode != ModeSplit && !e.Hybrid && encQuality != 100
	var knobs BlockKnobs
	photoTone := 0
	scaleSpread = -1
	if scaled {
		knobs = blockScale(encQuality)
		if e.BlockKnobs != nil {
			knobs = *e.BlockKnobs
		}
		if e.photo && e.BlockKnobs == nil {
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
	if cq := chromaQ; cq > 0 && cq < encQuality && encQuality != 100 {
		if scaled {
			kc := blockScale(cq)
			cStep, chromaSolid = kc.CStep, kc.ChromaSolid
		} else {
			_, cStep = quantStepsForQuality(cq)
			chromaSolid = max(0, (40*256-profileForQuality(cq))/40)
		}
	}
	if m := e.BlockStepMax[0]; m > 0 {
		yStep = min(yStep, m)
	}
	if m := e.BlockStepMax[1]; m > 0 {
		cStep = min(cStep, m)
	}
	e.ch[chY].quantStep = yStep
	e.ch[chCb].quantStep = cStep
	e.ch[chCr].quantStep = cStep
	e.ch[chY].solidThreshold = 0
	e.ch[chY].toneMin = photoTone
	for c := range e.ch {
		e.ch[c].glyph = e.BlockGlyphs && encQuality != 100
	}
	e.ch[chCb].solidThreshold = chromaSolid
	e.ch[chCr].solidThreshold = e.ch[chCb].solidThreshold
	// BlockSolidLuma: two-tone luma blocks must pay c·step² per bit.
	e.ch[chY].lambda = 0
	if encQuality != 100 {
		e.ch[chY].lambda = e.BlockSolidLuma * float64(yStep*yStep)
	}
	for _, c := range []int{chCb, chCr} {
		// BlockChroma: one solid value per chroma macroblock.
		e.ch[c].wholeMacro = e.BlockChroma && encQuality != 100
		if e.ch[c].wholeMacro {
			e.ch[c].solidThreshold = 256
		}
	}

	// split q100 is lossless by its own means: the tree with every cell
	// (the part cells along the border too) coded by our cell colour coder
	// exact in RGB, pasted over the picture last (encodeBSP).
	splitLossless := encQuality == 100 && e.Blend && e.Mode == ModeSplit && !bwmode

	e.ensurePlanes(w, h)
	// A split picture (RGB in, not video): the equal luma, the detectors',
	// says whether it is a screen; a photograph's planes are made in equal
	// luma at once, without Y, Cb, Cr (colour_eq.go).
	e.eqPre = false
	e.detY = e.detY[:0]
	split := e.Mode == ModeSplit && !bwmode && (encQuality != 100 || splitLossless)
	switch {
	case split && e.eqInput:
		// A video frame, its planes equal luma already (SplitVideoEncoder).
		e.eqPre = true
	case split && eqSource(img):
		e.detY = grow(e.detY, w*h)
		eqLumaOf(img, e.detY, w, h, e.Parallel)
		e.eqPre = !e.cells(e.detY, w, h).screen()
	}
	if e.eqPre && !e.eqInput {
		e.srcImg = img
		defer func() { e.srcImg = nil }()
		eqPlanesOf(img, e.yPlane[:w*h], e.cbPlane[:w*h], e.crPlane[:w*h], w, h, e.Parallel)
	} else if encQuality == 100 && !splitLossless {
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
	merge := encQuality != 100 && !e.BlockPredict && !e.BlockGlyphs && macroBlock > smallBlock &&
		e.Mode != ModeSplit && !e.Hybrid
	if merge {
		channelsMask |= channelFlagMerge
	}
	// The cells' palette (block_palette.go).
	palOn := (e.BlockPalette || e.Palette != nil) && encQuality != 100 && smallBlock >= 2 && e.Mode != ModeSplit && !e.Hybrid && !e.BlockPredict && !e.BlockGlyphs
	if palOn {
		channelsMask |= channelFlagPalette
	}
	for c := range e.ch {
		e.ch[c].recordCells = e.recordLuma && c == chY
		e.ch[c].palOn = palOn
		e.ch[c].palAdaptive = e.Palette != nil
		if palOn {
			e.ch[c].pal = palTabs(encQuality, c, smallBlock == 4 && macroBlock == 8, e.Palette)
		}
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

	e.packer.ctx = e.BlockCtx
	e.packer.mask = e.BlockMask
	raw := e.raw.Bytes()
	if e.Cells != nil && encQuality != 100 && !e.Hybrid {
		e.Cells.hand(raw, encQuality)
	}
	if e.BlockPredict {
		// Predicted values (block_predict.go).
		var err error
		if raw, err = predictPayload(raw, true, e.Parallel); err != nil {
			return nil, err
		}
	}
	if e.BlockGlyphs && encQuality != 100 {
		// Glyph tiles (block_glyphs.go), after the values' pass: that
		// one reads the masks as they are.
		var err error
		if raw, err = glyphPayload(raw, true, e.Parallel); err != nil {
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

// fillBlockPlane fills a block with a single value (no pattern bits).
func fillBlockPlane(plane []uint8, stride int, x0, y0, bw, bh int, val uint8) error {
	for yy := 0; yy < bh; yy++ {
		for xx := 0; xx < bw; xx++ {
			idx := (y0+yy)*stride + (x0 + xx)
			if idx >= len(plane) {
				return fmt.Errorf("fillBlockPlane: index out of range")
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

// decodeChannel decodes one channel stream into a planar buffer of size imgW x imgH.
func decodeChannel(data []byte, imgW, imgH int) ([]uint8, error) {
	pos := 0

	// helpers to read from the raw byte slice without extra allocations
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

	// blockCount
	blockCount, err := readU32("blockCount")
	if err != nil {
		return nil, err
	}

	// size stream (bit flags for macro vs small in the main area)
	sizeStreamLen, err := readU32("sizeStreamLen")
	if err != nil {
		return nil, err
	}
	sizeBytes, err := readSlice(sizeStreamLen, "sizeStream")
	if err != nil {
		return nil, err
	}
	sizeBR := newBitReader(sizeBytes)

	// type stream (pattern vs solid blocks)
	typeStreamLen, err := readU32("typeStreamLen")
	if err != nil {
		return nil, err
	}
	typeBytes, err := readSlice(typeStreamLen, "typeStream")
	if err != nil {
		return nil, err
	}
	typeBR := newBitReader(typeBytes)

	// pattern stream (actual bi-level patterns)
	patternLen, err := readU32("patternLen")
	if err != nil {
		return nil, err
	}
	patternBytes, err := readSlice(patternLen, "patternStream")
	if err != nil {
		return nil, err
	}
	patternBR := newBitReader(patternBytes)

	// FG: read mode and decode as a delta stream
	fgPackedLen, err := readU32("FG packedLen")
	if err != nil {
		return nil, err
	}
	fgPacked, err := readSlice(fgPackedLen, "FG packed data")
	if err != nil {
		return nil, err
	}
	if blockCount > 0 && fgPackedLen < blockCount {
		return nil, fmt.Errorf("decodeChannel: FG packed data too short")
	}
	fgStream, err := newDeltaStream(fgPacked, int(blockCount))
	if err != nil {
		return nil, err
	}

	// BG: read mode and decode as a delta stream
	bgPackedLen, err := readU32("BG packedLen")
	if err != nil {
		return nil, err
	}
	bgPacked, err := readSlice(bgPackedLen, "BG packed data")
	if err != nil {
		return nil, err
	}
	if bgPackedLen > blockCount {
		return nil, fmt.Errorf("decodeChannel: BG packed data too long")
	}
	bgStream, err := newDeltaStream(bgPacked, int(bgPackedLen))
	if err != nil {
		return nil, err
	}
	bgPerPattern := true

	// reconstruct the block geometry and fill the plane
	plane := make([]uint8, imgW*imgH)

	w4 := (imgW / smallBlock) * smallBlock
	h4 := (imgH / smallBlock) * smallBlock
	fullW := (w4 / macroBlock) * macroBlock
	fullH := (h4 / macroBlock) * macroBlock
	macroGroupCount := (fullW / macroBlock) * (fullH / macroBlock)
	useMacro := macroBlock > smallBlock

	// rebuild macro-block size decisions from the size stream
	macroBig := make([]bool, macroGroupCount)
	for i := range macroGroupCount {
		bit, err := sizeBR.readBit()
		if err != nil {
			return nil, err
		}
		macroBig[i] = bit
	}

	blockIndex := 0
	macroIndex := 0

	// main macroBlock x macroBlock area
	for my := 0; my < fullH; my += macroBlock {
		for mx := 0; mx < fullW; mx += macroBlock {
			if blockIndex >= int(blockCount) {
				return nil, fmt.Errorf("unexpected end of blocks in main area")
			}
			if useMacro && macroBig[macroIndex] {
				// macroBlock: read one type bit, FG and BG from the delta streams, use full pattern
				bitType, err := typeBR.readBit()
				if err != nil {
					return nil, err
				}

				fg, err := fgStream.next()
				if err != nil {
					return nil, err
				}
				if bitType {
					bg := fg
					if bgPerPattern {
						bg, err = bgStream.next()
						if err != nil {
							return nil, err
						}
					} else {
						bg, err = bgStream.next()
						if err != nil {
							return nil, err
						}
					}
					if err := drawBlockPlane(plane, imgW, mx, my, macroBlock, macroBlock, &patternBR, fg, bg); err != nil {
						return nil, err
					}
				} else {
					if !bgPerPattern {
						// legacy mode stores BG per block; consume to stay in sync
						if _, err := bgStream.next(); err != nil {
							return nil, err
						}
					}
					if err := fillBlockPlane(plane, imgW, mx, my, macroBlock, macroBlock, fg); err != nil {
						return nil, err
					}
				}
				blockIndex++
			} else {
				// grid of smallBlock x smallBlock blocks covering the macroBlock area
				for by := 0; by < macroBlock; by += smallBlock {
					for bx := 0; bx < macroBlock; bx += smallBlock {
						if blockIndex >= int(blockCount) {
							return nil, fmt.Errorf("unexpected end of blocks in macro grid")
						}
						bitType, err := typeBR.readBit()
						if err != nil {
							return nil, err
						}
						fg, err := fgStream.next()
						if err != nil {
							return nil, err
						}
						if bitType {
							bg := fg
							if bgPerPattern {
								bg, err = bgStream.next()
								if err != nil {
									return nil, err
								}
							} else {
								bg, err = bgStream.next()
								if err != nil {
									return nil, err
								}
							}
							if err := drawBlockPlane(plane, imgW, mx+bx, my+by, smallBlock, smallBlock, &patternBR, fg, bg); err != nil {
								return nil, err
							}
						} else {
							if !bgPerPattern {
								// legacy mode stores BG per block; consume to stay in sync
								if _, err := bgStream.next(); err != nil {
									return nil, err
								}
							}
							if err := fillBlockPlane(plane, imgW, mx+bx, my+by, smallBlock, smallBlock, fg); err != nil {
								return nil, err
							}
						}
						blockIndex++
					}
				}
			}
			macroIndex++
		}
	}

	// right stripe: small blocks only
	for my := 0; my < fullH; my += smallBlock {
		for mx := fullW; mx < w4; mx += smallBlock {
			if blockIndex >= int(blockCount) {
				return nil, fmt.Errorf("unexpected end of blocks in right stripe")
			}
			bitType, err := typeBR.readBit()
			if err != nil {
				return nil, err
			}
			fg, err := fgStream.next()
			if err != nil {
				return nil, err
			}
			if bitType {
				bg := fg
				if bgPerPattern {
					bg, err = bgStream.next()
					if err != nil {
						return nil, err
					}
				} else {
					bg, err = bgStream.next()
					if err != nil {
						return nil, err
					}
				}
				if err := drawBlockPlane(plane, imgW, mx, my, smallBlock, smallBlock, &patternBR, fg, bg); err != nil {
					return nil, err
				}
			} else {
				if !bgPerPattern {
					// legacy mode stores BG per block; consume to stay in sync
					if _, err := bgStream.next(); err != nil {
						return nil, err
					}
				}
				if err := fillBlockPlane(plane, imgW, mx, my, smallBlock, smallBlock, fg); err != nil {
					return nil, err
				}
			}
			blockIndex++
		}
	}
	// bottom stripe: small blocks only (including bottom-right corner)
	for my := fullH; my < h4; my += smallBlock {
		for mx := 0; mx < w4; mx += smallBlock {
			if blockIndex >= int(blockCount) {
				return nil, fmt.Errorf("unexpected end of blocks in bottom stripe")
			}
			bitType, err := typeBR.readBit()
			if err != nil {
				return nil, err
			}
			fg, err := fgStream.next()
			if err != nil {
				return nil, err
			}
			if bitType {
				bg := fg
				if bgPerPattern {
					bg, err = bgStream.next()
					if err != nil {
						return nil, err
					}
				} else {
					bg, err = bgStream.next()
					if err != nil {
						return nil, err
					}
				}
				if err := drawBlockPlane(plane, imgW, mx, my, smallBlock, smallBlock, &patternBR, fg, bg); err != nil {
					return nil, err
				}
			} else {
				if !bgPerPattern {
					// legacy mode stores BG per block; consume to stay in sync
					if _, err := bgStream.next(); err != nil {
						return nil, err
					}
				}
				if err := fillBlockPlane(plane, imgW, mx, my, smallBlock, smallBlock, fg); err != nil {
					return nil, err
				}
			}
			blockIndex++
		}
	}

	if blockIndex != int(blockCount) {
		return nil, fmt.Errorf("block count mismatch: used %d of %d", blockIndex, blockCount)
	}
	if fgStream.i != fgStream.n {
		return nil, fmt.Errorf("color stream mismatch: fg used=%d expected=%d", fgStream.i, fgStream.n)
	}
	if bgStream.i != bgStream.n {
		return nil, fmt.Errorf("color stream mismatch: bg used=%d expected=%d", bgStream.i, bgStream.n)
	}

	return plane, nil
}
