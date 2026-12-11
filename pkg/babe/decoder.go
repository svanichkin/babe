package babe

import (
	"bufio"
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
	// palCarry: block video's sizes and types streams' models, carried likewise.
	palCarry *palCarry
	text     textScratch // the text's buffers (ModeText)

	// The chat mode (block_chat.go): the colour part of the picture being
	// decoded (nil: none), the luma's blocks.
	chat *chatState

	// Parallel enables entropy workers, per-channel decoding and RGB conversion.
	// Set to false to reduce goroutine overhead and allocations.
	Parallel bool

	// Ref is the reference frame's Y, Cb and Cr planes for a frame of video
	// (SplitVideoDecoder): blocks the frame copies come from them. Nil: a
	// picture alone.
	Ref     [3][]byte
	cut     *image.RGBA // a padded picture cut (block_pad.go)
	refHalf bool        // the shifts of Ref by quarter pixels (bsp_halfpel.go)

	cblurPlanes [2][]byte
	planes      [3][]byte // a plain block picture's Y, Cb, Cr (decode_planes.go)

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

	// noChromaBlur: the decoded chroma of error-split (BSP1) images is not
	// blurred (split video).
	noChromaBlur bool

	drawn drawnPlanes // DecodePlanes' last, for Picture

	payload []byte

	y  decoderChannelScratch
	cb decoderChannelScratch
	cr decoderChannelScratch

	neutral    []uint8
	dst        *image.RGBA
	guidedOut  []byte
	bspChans   [3]*bspChannel
	bspFlatPix [3][]uint8 // per plane when the planes are drawn in parallel, else [0]
	bspVertex  [3][]int32
}

func NewDecoder() *Decoder {
	return &Decoder{Parallel: true}
}

func (d *Decoder) Decode(compData []byte, postfilter bool) (*image.RGBA, error) {
	d.drawn = drawnPlanes{}
	if len(compData) >= 4 && string(compData[:4]) == textMagic {
		return d.text.decode(compData, d)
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
		// them as they are (never lossless: parsePayloadHeader).
		merged = true
	}
	if isBlock && payload[9]&channelFlagPredict != 0 {
		// Predicted values (Encoder.blockPredict): back to the plain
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
	if (macroBlock == 4 || macroBlock == 8) && !d.blockVideo {
		r = blockChromaBlurDefault
	}
	if err := d.decodePlainPlanes(segs, imgW, imgH, r, merged, dst.Pix, dst.Stride); err != nil {
		return nil, err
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
