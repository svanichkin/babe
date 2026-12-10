package babe

import (
	"bufio"
	"cmp"
	"encoding/binary"
	"fmt"
	"image"
	"io"
)

type decoderChannelScratch struct {
	plane    []uint8
	macroBig []bool
}

// Decoder reuses large scratch buffers across Decode calls to reduce allocations.
// It is not safe for concurrent use. The returned *image.RGBA is reused and will
// be overwritten on the next Decode call.
type Decoder struct {
	// chatModels: block video's chat colours' models, carried from picture
	// to picture (a keyframe starts them anew: BlockVideoDecoder).
	chatModels *chatModels
	// palCarry: block video's palette streams' models, carried likewise.
	palCarry *palCarry
	text     textScratch // the text's buffers (-ctext)

	// Palette, when set, is the cells' palette learnt from the stream
	// (block_palette.go): used by the payloads coded with one, learning
	// from each.
	Palette *AdaptivePalette

	// The chat mode (block_chat.go): the colour part of the picture being
	// decoded (nil: none), the luma's blocks.
	chat *chatState

	// TextNearest (-textnearest, experimental): a picture of text cells
	// (-ctext) drawn with each pixel the cell pixel under its centre.
	TextNearest bool

	// Parallel enables entropy workers, per-channel decoding and RGB conversion.
	// Set to false to reduce goroutine overhead and allocations.
	Parallel bool

	// GlyphsOnly renders the stored first channel as grayscale for inspection.
	// In lossless mode the first channel is G, not luminance.
	GlyphsOnly bool

	// Ref is the reference frame's Y, Cb and Cr planes for a frame of video
	// (SplitVideoDecoder): blocks the frame copies come from them. Nil: a
	// picture alone.
	Ref     [3][]byte
	cut     *image.RGBA // a padded picture cut (block_pad.go)
	refHalf bool        // the shifts of Ref by quarter pixels (bsp_halfpel.go)

	// BlockChromaBlur is the radius of the box blurring the block
	// mode's chroma at macroblocks of 4 and 8 (block_chroma_blur.go): 0
	// blockChromaBlurDefault, a negative value none.
	BlockChromaBlur int
	cblurPlanes     [2][]byte
	planes          [3][]byte // a plain block picture's Y, Cb, Cr (decode_planes.go)

	// DecodeNative's (decode_native.go): asked for, handed over by a
	// decoder, the picture, the text's planes, a grey chroma.
	yccWanted, yccReady bool
	ycc                 image.YCbCr
	yccBuf              [3][]byte
	yccGrey             []byte
	blockVideo          bool      // the block mode's video: no rhombi (block_rhomb.go)
	videoKinds          bool      // the block mode's video: its block sizes kept all the same (blockKinds)
	kindsOK             bool      // blockKinds the last decode's
	rhombSrc            [3][]byte // the luma's band as decoded (block_rhomb.go)
	blockKinds          []byte    // the luma's block sizes by 4x4 cell (block_rhomb.go)

	// ChromaBlur sets the radius of the box blurring the decoded chroma of
	// error-split (BSP1) images, whose coarse levels leave coloured
	// rectangles: 0 by the chroma level step (three quarters of it, up to
	// 6), a negative value none.
	ChromaBlur int

	drawn drawnPlanes // DecodePlanes' last, for Picture

	// Seam is the largest step across the border of a textured leaf or
	// block cell (BSP1) smoothed as a seam; larger steps are edges. 0
	// means the default (four level steps of the tree, at most 64), a
	// negative value none.
	Seam int

	// NoBumpFix leaves out the correction of the bumped luma (bumpFix;
	// comparisons).
	NoBumpFix bool

	// CurveIter and CurveBand (experimental, -crvit=N, -crvband=N) are the
	// sweeps of the diffusion spreading the edge curves' corrections and
	// the band it fills around them in pixels: 0 the defaults (crvIters and
	// crvBand, 8 and 8).
	CurveIter, CurveBand int

	// ShowVertices replaces BSP1 images with error-split luma by their
	// vertex map: the junctions the smooth rendering interpolates between, in
	// their grey value on black.
	ShowVertices bool
	// NoGrain (measurements): no film grain laid over the image.
	NoGrain bool
	// BlockMap (-blockmap): BlockMapImg gets the decoded image enlarged
	// with every coded block framed in its coder's colour
	// (bsp_blockmap.go).
	BlockMap    bool
	BlockMapImg *image.RGBA
	curvePaths  [][][2]float64 // the curves' paths for the block map

	payload []byte

	y  decoderChannelScratch
	cb decoderChannelScratch
	cr decoderChannelScratch

	neutral    []uint8
	dst        *image.RGBA
	guidedOut  []byte
	crvRef     [3][]byte   // the planes as unpacked, for the curves
	fgCache    fgTemplates // film grain templates of the last model
	bspChans   [4]*bspChannel
	bspFlatPix [3][]uint8 // per plane when the planes are drawn in parallel, else [0]
	bspVertex  [3][]int32
}

func NewDecoder() *Decoder {
	return &Decoder{Parallel: true}
}

func (d *Decoder) Decode(compData []byte, postfilter bool) (*image.RGBA, error) {
	d.drawn = drawnPlanes{}
	if len(compData) >= 4 && string(compData[:4]) == textMagic {
		return d.text.decode(compData, d.TextNearest, d)
	}
	if len(compData) >= 4 && string(compData[:4]) == padMagic {
		return d.decodePadded(compData)
	}
	if len(compData) >= 4 && string(compData[:4]) == photoLosslessMagic {
		return decodePhotoLossless(compData, nil)
	}
	codecStateMu.Lock()
	defer codecStateMu.Unlock()
	if len(compData) >= 4 && string(compData[:4]) == splitMagic {
		return d.decodeBSP(compData)
	}
	payload, err := decompressPayloadExt(compData, d.payload[:0], d.Parallel, d.chat != nil, d.palCarry)
	if err != nil {
		return nil, fmt.Errorf("decode payload: %w", err)
	}
	d.payload = payload
	isBlock := len(payload) >= payloadHeaderSize && string(payload[:len(codec)]) == codec
	merged := false
	if isBlock && payload[9]&channelFlagMerge != 0 {
		// Merged flat macroblocks (block_merge.go): the planar path reads
		// them as they are, the lossless 2x2 quad path has them expanded
		// back.
		h, err := parsePayloadHeader(payload)
		if err != nil {
			return nil, fmt.Errorf("decode payload: %w", err)
		}
		if h.small == 1 && h.macro == 2 && payload[9]&channelFlagLossless != 0 {
			if payload, err = mergePayload(payload, false); err != nil {
				return nil, fmt.Errorf("decode payload: %w", err)
			}
		} else {
			merged = true
		}
	}
	if isBlock && payload[9]&channelFlagGlyph != 0 {
		// Glyph tiles (Encoder.BlockGlyphs): back to the masks.
		if payload, err = glyphPayload(payload, false, d.Parallel); err != nil {
			return nil, fmt.Errorf("decode payload: %w", err)
		}
	}
	if isBlock && payload[9]&channelFlagPredict != 0 {
		// Predicted values (Encoder.BlockPredict): back to the plain
		// streams the decoding below reads.
		if payload, err = predictPayload(payload, false, d.Parallel); err != nil {
			return nil, fmt.Errorf("decode payload: %w", err)
		}
	}
	if err := validatePayloadExt(payload, d.chat != nil); err != nil {
		return nil, err
	}
	h, err := parsePayloadHeader(payload)
	if err != nil {
		return nil, err
	}
	smallBlock, macroBlock = h.small, h.macro
	imgW, imgH := h.w, h.h
	mask := payload[9]
	if d.dst == nil || d.dst.Bounds().Dx() != imgW || d.dst.Bounds().Dy() != imgH {
		d.dst = image.NewRGBA(image.Rect(0, 0, imgW, imgH))
	}
	dst := d.dst
	pos := payloadHeaderSize
	var segs [3][]byte
	for c, flag := range [3]byte{channelFlagY, channelFlagCb, channelFlagCr} {
		if mask&flag == 0 {
			continue
		}
		if segs[c], err = readChannelSegment(payload, &pos); err != nil {
			return nil, err
		}
	}
	lossless := mask&channelFlagLossless != 0
	if lossless {
		if smallBlock != 1 || macroBlock != 2 {
			return nil, fmt.Errorf("decode: lossless needs 2x2 macroblocks of 1x1 blocks")
		}
		d.decodeQuadImage(segs, imgW, imgH)
		return dst, nil
	}
	// Through planes (decode_planes.go); the chroma blurred at macroblocks
	// of 4 and 8.
	r := 0
	if macroBlock == 4 || macroBlock == 8 {
		r = cmp.Or(d.BlockChromaBlur, blockChromaBlurDefault)
	}
	palette := mask&channelFlagPalette != 0
	if palette && d.Palette != nil {
		d.Palette.forget()
	}
	if err := d.decodePlainPlanes(segs, imgW, imgH, r, merged, palette, dst.Pix, dst.Stride); err != nil {
		return nil, err
	}
	if palette && d.Palette != nil {
		d.Palette.commit() // learnt from this payload (block_palette.go)
	}
	return dst, nil
}

// DecodeFrom reads compressed data from r and decodes it.
// This mirrors codecs that accept io.Reader/io.Writer and is useful for
// benchmarking. It allocates to read the full input; for zero-copy decoding,
// prefer Decode([]byte,...).
func (d *Decoder) DecodeFrom(r io.Reader, postfilter bool) (*image.RGBA, error) {
	compData, err := io.ReadAll(r)
	if err != nil {
		return nil, err
	}
	return d.Decode(compData, postfilter)
}

// ycbcrPixel converts one pixel to R, G, B and an opaque alpha, each term
// rounded (+32768; truncated the colours came out 1.7 levels dark).
func ycbcrPixel(y, cb, cr byte) (byte, byte, byte, byte) {
	Y, Cb, Cr := int32(y), int32(cb)-128, int32(cr)-128
	R := Y + ((91881*Cr + 32768) >> 16)
	G := Y - ((22554*Cb + 46802*Cr + 32768) >> 16)
	B := Y + ((116130*Cb + 32768) >> 16)
	return uint8(max(0, min(255, R))), uint8(max(0, min(255, G))), uint8(max(0, min(255, B))), 255
}

func ycbcrToRGB(pix []byte, stride, imgW int, yStart, yEnd int, hasCb, hasCr bool) {
	if hasCb && hasCr {
		for y := yStart; y < yEnd; y++ {
			row := pix[y*stride : y*stride+imgW*4]
			for x := 0; x < imgW; x++ {
				p := row[x*4 : x*4+4 : x*4+4]
				p[0], p[1], p[2], p[3] = ycbcrPixel(p[0], p[1], p[2])
			}
		}
		return
	}

	if hasCb {
		for y := yStart; y < yEnd; y++ {
			rowOff := y * stride
			for x := 0; x < imgW; x++ {
				o := rowOff + x*4
				Y := int32(pix[o+0])
				Cb := int32(pix[o+1]) - 128

				R := Y
				G := Y - ((22554*Cb + 32768) >> 16)
				B := Y + ((116130*Cb + 32768) >> 16)

				if R < 0 {
					R = 0
				} else if R > 255 {
					R = 255
				}
				if G < 0 {
					G = 0
				} else if G > 255 {
					G = 255
				}
				if B < 0 {
					B = 0
				} else if B > 255 {
					B = 255
				}

				pix[o+0] = uint8(R)
				pix[o+1] = uint8(G)
				pix[o+2] = uint8(B)
				pix[o+3] = 255
			}
		}
		return
	}

	if hasCr {
		for y := yStart; y < yEnd; y++ {
			rowOff := y * stride
			for x := 0; x < imgW; x++ {
				o := rowOff + x*4
				Y := int32(pix[o+0])
				Cr := int32(pix[o+2]) - 128

				R := Y + ((91881*Cr + 32768) >> 16)
				G := Y - ((46802*Cr + 32768) >> 16)
				B := Y

				if R < 0 {
					R = 0
				} else if R > 255 {
					R = 255
				}
				if G < 0 {
					G = 0
				} else if G > 255 {
					G = 255
				}
				if B < 0 {
					B = 0
				} else if B > 255 {
					B = 255
				}

				pix[o+0] = uint8(R)
				pix[o+1] = uint8(G)
				pix[o+2] = uint8(B)
				pix[o+3] = 255
			}
		}
		return
	}

	// Y only.
	for y := yStart; y < yEnd; y++ {
		rowOff := y * stride
		for x := 0; x < imgW; x++ {
			o := rowOff + x*4
			Y := pix[o+0]
			pix[o+0] = Y
			pix[o+1] = Y
			pix[o+2] = Y
			pix[o+3] = 255
		}
	}
}

// Decode reads a Babe file (any mode)
// and returns an image.Image.
func Decode(compData []byte, postfilter bool) (image.Image, error) {
	d := NewDecoder()
	return d.Decode(compData, postfilter)
}

type yuv struct {
	Y  int16
	Cb int16
	Cr int16
}

func rgbToYCbCr(r, g, b uint8) yuv {
	rr, gg, bb := int32(r), int32(g), int32(b)
	Y := (77*rr + 150*gg + 29*bb + 128) >> 8 // ≈ 0.299 0.587 0.114, rounded
	Cb := ((-43*rr - 85*gg + 128*bb + 127) >> 8) + 128
	Cr := ((128*rr - 107*gg - 21*bb + 127) >> 8) + 128
	return yuv{int16(Y), int16(Cb), int16(Cr)}
}

// delta‑coding of an 8‑bit value on a 0..255 ring into int8 [-128..127]
func encodeDelta8(prev, curr uint8) int8 {
	diff := int16(curr) - int16(prev)
	if diff < -128 {
		diff += 256
	} else if diff > 127 {
		diff -= 256
	}
	return int8(diff)
}

func decodeDelta8(prev uint8, d int8) uint8 {
	return uint8(int16(prev) + int16(d))
}

// bitsNeeded returns how many bits are required to represent v (0..255).
func bitsNeeded(v int) int {
	if v <= 0 {
		return 1
	}
	bits := 0
	for v > 0 {
		bits++
		v >>= 1
	}
	if bits > 8 {
		return 8
	}
	return bits
}

// writeDeltaPackedBytes delta-packs src (the layout deltaStream reads)
// straight into w, without an intermediate slice.
func writeDeltaPackedBytes(w *bufio.Writer, src []uint8) error {
	n := len(src)
	if n == 0 {
		return nil
	}
	if err := w.WriteByte(src[0]); err != nil {
		return err
	}

	prev := src[0]
	i := 1

	var buf [4096]byte
	for i < n {
		j := 0
		for j < len(buf) && i < n {
			d := encodeDelta8(prev, src[i])
			buf[j] = byte(d)
			prev = src[i]
			i++
			j++
		}
		if _, err := w.Write(buf[:j]); err != nil {
			return err
		}
	}
	return nil
}

func writeU16BE(w *bufio.Writer, v uint16) error {
	var buf [2]byte
	binary.BigEndian.PutUint16(buf[:], v)
	_, err := w.Write(buf[:])
	return err
}

func writeU32BE(w *bufio.Writer, v uint32) error {
	var buf [4]byte
	binary.BigEndian.PutUint32(buf[:], v)
	_, err := w.Write(buf[:])
	return err
}

// Global scale/bits for chroma-related packing (e.g. Cb/Cr).
// packBits must be enough to represent the range [0 .. 255/packScale].
const packScale = 1
const packBits = 8 // bitsNeeded(255 / packScale) for current scale

func init() {
	// Safety check: ensure packBits is consistent with packScale.
	expected := bitsNeeded(255 / packScale)
	if expected != packBits {
		panic(fmt.Sprintf("packBits (%d) mismatch bitsNeeded(255/packScale)=%d", packBits, expected))
	}
}

// deltaStream provides on-the-fly decoding of a delta-packed byte slice
// produced by writeDeltaPackedBytes, without allocating a separate output buffer.
type deltaStream struct {
	packed []byte
	n      int // total number of decoded values expected
	i      int // number of values already returned
	prev   byte
}

func newDeltaStream(packed []byte, n int) (deltaStream, error) {
	if n == 0 {
		return deltaStream{}, nil
	}
	if len(packed) < n {
		return deltaStream{}, fmt.Errorf("delta stream truncated: have %d, need %d", len(packed), n)
	}
	return deltaStream{
		packed: packed,
		n:      n,
		i:      0,
		prev:   packed[0],
	}, nil
}

func (ds *deltaStream) next() (byte, error) {
	if ds.n == 0 {
		return 0, io.EOF
	}
	if ds.i >= ds.n {
		return 0, io.EOF
	}
	if ds.i == 0 {
		ds.i = 1
		return ds.prev, nil
	}
	d := int8(ds.packed[ds.i])
	v := decodeDelta8(ds.prev, d)
	ds.prev = v
	ds.i++
	return v, nil
}

// nextFast is a no-error variant of next. The caller must ensure the stream
// has at least one remaining value.
func (ds *deltaStream) nextFast() byte {
	if ds.i == 0 {
		ds.i = 1
		return ds.prev
	}
	d := int8(ds.packed[ds.i])
	ds.prev = decodeDelta8(ds.prev, d)
	ds.i++
	return ds.prev
}
