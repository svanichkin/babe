// BABE (Bi-Level Adaptive Block Encoding) is a dual-tone block codec for images.
// It operates in YCbCr color space, uses adaptive block sizes (small and macro blocks)
// and per-channel bi-level patterns, plus a light post-process for deblocking
// and gradient smoothing.

package babe

import (
	"bytes"
	"encoding/binary"
	"fmt"
	"image"
	"io"
	"runtime"
	"sync"
)

const (
	codec = "BABE\n"
)

// Default block sizes; these are overridden by compression presets via setBlocksForQuality.
var (
	// base size of the small block (in pixels)
	smallBlock = 1
	// size of the macroblock (in pixels)
	macroBlock = 2

	// codecStateMu serializes access to global codec configuration/state.
	// The current codec implementation still uses package-level block settings
	// and mode flags during encode/decode.
	codecStateMu sync.Mutex
)

// Current encode quality and its fixed-point profile. Access is serialized by
// codecStateMu, including the per-channel workers started by an encode.
var encQuality int = 70
var qualityProfileFP int = 70 * 256

// encodeDither is protected by codecStateMu, including channel workers.
var encodeDither bool
var encodePattern2 bool

// channel presence flags for the header; at least Y must be set.
const (
	channelFlagY        = 1 << 0
	channelFlagCb       = 1 << 1
	channelFlagCr       = 1 << 2
	channelFlagLossless = 1 << 3
)

// encodeBW toggles grayscale mode; when true, only the Y channel is stored.
var encodeBW bool

// Quality mapping:
// - quality is in [0..100]
// - smallBlock/macroBlock are chosen from a small set of presets
//   to trade off quality vs. compression.

// setBlocksForQuality configures the block sizes from the calibrated quality profile.
func setBlocksForQuality(quality int) error {
	// clamp quality to [0..100]
	if quality < 0 {
		quality = 0
	}
	if quality > 100 {
		quality = 100
	}

	// remember quality globally so heuristics (macro vs small) can use it directly
	encQuality = quality
	qualityProfileFP = profileForQuality(quality)

	switch {
	case qualityProfileFP >= 75*256:
		smallBlock, macroBlock = 1, 2
	case qualityProfileFP >= 40*256:
		smallBlock, macroBlock = 2, 4
	default:
		smallBlock, macroBlock = 4, 8
	}

	return nil
}

// bitWriter writes bits to a bytes.Buffer (msb-first in each byte).
// It avoids interface-based io.ByteWriter to keep allocations low.
type bitWriter struct {
	buf *bytes.Buffer
	acc uint64 // the bits not yet written, the latest lowest
	n   uint8  // how many (0..63)
}

func newBitWriter(buf *bytes.Buffer) bitWriter {
	return bitWriter{buf: buf}
}

// put writes the 64 bits of acc.
func (bw *bitWriter) put(acc uint64) {
	var b [8]byte
	binary.BigEndian.PutUint64(b[:], acc)
	_, _ = bw.buf.Write(b[:])
}

// writeBit writes a single bit (msb-first in byte).
func (bw *bitWriter) writeBit(bit bool) {
	bw.acc <<= 1
	if bit {
		bw.acc |= 1
	}
	bw.n++
	if bw.n == 64 {
		bw.put(bw.acc)
		bw.acc, bw.n = 0, 0
	}
}

// writeBits writes n bits from bits (msb-first within the provided n bits).
// For example, if n=4 and bits=0b1011, this writes: 1,0,1,1.
func (bw *bitWriter) writeBits(bits uint64, n uint8) {
	if n == 0 {
		return
	}
	if n < 64 {
		bits &= 1<<n - 1
	}
	free := 64 - bw.n
	if n < free {
		bw.acc = bw.acc<<n | bits
		bw.n += n
		return
	}
	rest := n - free
	bw.put(bw.acc<<free | bits>>rest)
	bw.acc, bw.n = bits&(1<<rest-1), rest
}

// flush writes any remaining bits, left-padded with zeros.
func (bw *bitWriter) flush() {
	if bw.n > 0 {
		var b [8]byte
		binary.BigEndian.PutUint64(b[:], bw.acc<<(64-bw.n))
		_, _ = bw.buf.Write(b[:(bw.n+7)/8])
		bw.acc, bw.n = 0, 0
	}
}

// bitReader reads bits from a byte slice (msb-first in each byte).
type bitReader struct {
	data []byte
	idx  int
	bit  uint8 // bit position in current byte (0..7), msb-first
}

func newBitReader(data []byte) bitReader {
	return bitReader{data: data, idx: 0, bit: 0}
}

// readBit returns the next bit, or error if out of data.
func (br *bitReader) readBit() (bool, error) {
	if br.idx >= len(br.data) {
		return false, io.EOF
	}
	b := br.data[br.idx]
	isSet := (b & (1 << (7 - br.bit))) != 0
	br.bit++
	if br.bit == 8 {
		br.bit = 0
		br.idx++
	}
	return isSet, nil
}

// readBitFast is a no-error variant of readBit. The caller must ensure
// there is enough input data remaining.
func (br *bitReader) readBitFast() bool {
	b := br.data[br.idx]
	isSet := (b & (1 << (7 - br.bit))) != 0
	br.bit++
	if br.bit == 8 {
		br.bit = 0
		br.idx++
	}
	return isSet
}

// readBits reads n bits (1..8) and returns them in the low n bits of the result,
// msb-first within the n bits. For example, if the next bits are 1,0,1,1 and n=4,
// this returns 0b1011.
func (br *bitReader) readBits(n uint8) (uint8, error) {
	if n == 0 || n > 8 {
		return 0, fmt.Errorf("readBits: invalid bit count %d", n)
	}
	if br.idx >= len(br.data) {
		return 0, io.EOF
	}

	rem := uint8(8 - br.bit)
	if n <= rem {
		b := br.data[br.idx]
		shift := rem - n
		out := uint8((b >> shift) & byte((1<<n)-1))
		br.bit += n
		if br.bit == 8 {
			br.bit = 0
			br.idx++
		}
		return out, nil
	}

	// Need bits from the next byte as well.
	if br.idx+1 >= len(br.data) {
		return 0, io.EOF
	}

	b0 := br.data[br.idx]
	b1 := br.data[br.idx+1]

	first := uint8(b0 & byte((1<<rem)-1)) // lower "rem" bits
	n2 := n - rem
	second := uint8(b1 >> (8 - n2))

	out := (first << n2) | second
	br.idx++
	br.bit = n2
	return out, nil
}

// readBitsFast is a no-error variant of readBits. The caller must ensure
// there is enough input data remaining, and 1 <= n <= 8.
func (br *bitReader) readBitsFast(n uint8) uint8 {
	rem := uint8(8 - br.bit)
	if n <= rem {
		b := br.data[br.idx]
		shift := rem - n
		out := uint8((b >> shift) & byte((1<<n)-1))
		br.bit += n
		if br.bit == 8 {
			br.bit = 0
			br.idx++
		}
		return out
	}

	// Need bits from the next byte as well.
	b0 := br.data[br.idx]
	b1 := br.data[br.idx+1]

	first := uint8(b0 & byte((1<<rem)-1)) // lower "rem" bits
	n2 := n - rem
	second := uint8(b1 >> (8 - n2))

	out := (first << n2) | second
	br.idx++
	br.bit = n2
	return out
}

// channel IDs for Y, Cb, Cr.
const (
	chY  = 0
	chCb = 1
	chCr = 2
)

// extractYCbCrPlanes converts an image.Image into three planar Y, Cb, Cr slices.
// Each plane has size w*h and is indexed as plane[y*w + x] with 0 <= x < w and 0 <= y < h.
//
// For common concrete types (RGBA/NRGBA) we bypass img.At/RGBA() and read pixels
// directly from the backing Pix slice to reduce allocations and overhead.
func extractYCbCrPlanes(img image.Image) ([]uint8, []uint8, []uint8, int, int) {
	b := img.Bounds()
	w := b.Dx()
	h := b.Dy()

	yPlane := make([]uint8, w*h)
	cbPlane := make([]uint8, w*h)
	crPlane := make([]uint8, w*h)

	extractYCbCrPlanesInto(img, yPlane, cbPlane, crPlane)
	return yPlane, cbPlane, crPlane, w, h
}

func extractYCbCrPlanesInto(img image.Image, yPlane, cbPlane, crPlane []uint8) {
	b := img.Bounds()
	w := b.Dx()
	h := b.Dy()

	switch src := img.(type) {
	case *image.RGBA:
		extractYCbCrFromRGBA(src, yPlane, cbPlane, crPlane, w, h)
	case *image.NRGBA:
		extractYCbCrFromNRGBA(src, yPlane, cbPlane, crPlane, w, h)
	case *image.YCbCr:
		extractYCbCrFromYCbCr(src, yPlane, cbPlane, crPlane, w, h)
	case *image.Gray:
		extractYCbCrFromGray(src, yPlane, cbPlane, crPlane, w, h)
	default:
		// Fallback: generic path using img.At. Still parallelised by rows.
		workers := min(runtime.NumCPU(), h)
		if workers < 1 {
			workers = 1
		}

		rowsPerWorker := (h + workers - 1) / workers

		var wg sync.WaitGroup
		for i := 0; i < workers; i++ {
			y0 := i * rowsPerWorker
			if y0 >= h {
				break
			}
			y1 := y0 + rowsPerWorker
			if y1 > h {
				y1 = h
			}

			wg.Add(1)
			go extractYCbCrFromImageStripe(img, b, w, yPlane, cbPlane, crPlane, y0, y1, &wg)
		}
		wg.Wait()
	}
}

func extractYCbCrFromImageStripe(img image.Image, b image.Rectangle, w int, yPlane, cbPlane, crPlane []uint8, yStart, yEnd int, wg *sync.WaitGroup) {
	defer wg.Done()
	for y := yStart; y < yEnd; y++ {
		baseIdx := y * w
		for x := 0; x < w; x++ {
			c := img.At(b.Min.X+x, b.Min.Y+y)
			r16, g16, b16, _ := c.RGBA()
			r8 := uint8(r16 >> 8)
			g8 := uint8(g16 >> 8)
			b8 := uint8(b16 >> 8)
			ycc := rgbToYCbCr(r8, g8, b8)
			idx := baseIdx + x
			yPlane[idx] = uint8(ycc.Y)
			cbPlane[idx] = uint8(ycc.Cb)
			crPlane[idx] = uint8(ycc.Cr)
		}
	}
}

func extractYCbCrPlanesIntoSerial(img image.Image, yPlane, cbPlane, crPlane []uint8) {
	b := img.Bounds()
	w := b.Dx()
	h := b.Dy()

	switch src := img.(type) {
	case *image.RGBA:
		extractYCbCrFromRGBASequential(src, yPlane, cbPlane, crPlane, w, h)
	case *image.NRGBA:
		extractYCbCrFromNRGBASequential(src, yPlane, cbPlane, crPlane, w, h)
	case *image.YCbCr:
		extractYCbCrFromYCbCrSequential(src, yPlane, cbPlane, crPlane, w, h)
	case *image.Gray:
		extractYCbCrFromGraySequential(src, yPlane, cbPlane, crPlane, w, h)
	default:
		for y := 0; y < h; y++ {
			baseIdx := y * w
			for x := 0; x < w; x++ {
				c := img.At(b.Min.X+x, b.Min.Y+y)
				r16, g16, b16, _ := c.RGBA()
				r8 := uint8(r16 >> 8)
				g8 := uint8(g16 >> 8)
				b8 := uint8(b16 >> 8)
				ycc := rgbToYCbCr(r8, g8, b8)
				idx := baseIdx + x
				yPlane[idx] = uint8(ycc.Y)
				cbPlane[idx] = uint8(ycc.Cb)
				crPlane[idx] = uint8(ycc.Cr)
			}
		}
	}
}

// extractYCbCrFromRGBA converts an *image.RGBA into planar Y, Cb, Cr slices.
// It assumes dst planes are sized to w*h, where w/h come from src.Bounds().Dx/Dy.
func extractYCbCrFromRGBA(src *image.RGBA, yPlane, cbPlane, crPlane []uint8, w, h int) {
	stride := src.Stride
	pix := src.Pix

	workers := runtime.NumCPU()
	if workers > h {
		workers = h
	}
	if workers < 1 {
		workers = 1
	}

	rowsPerWorker := (h + workers - 1) / workers

	var wg sync.WaitGroup
	for i := 0; i < workers; i++ {
		y0 := i * rowsPerWorker
		if y0 >= h {
			break
		}
		y1 := y0 + rowsPerWorker
		if y1 > h {
			y1 = h
		}

		wg.Add(1)
		go extractYCbCrFromRGBAStripe(pix, stride, w, yPlane, cbPlane, crPlane, y0, y1, &wg)
	}
	wg.Wait()
}

func extractYCbCrFromRGBAStripe(pix []byte, stride, w int, yPlane, cbPlane, crPlane []uint8, yStart, yEnd int, wg *sync.WaitGroup) {
	defer wg.Done()
	for y := yStart; y < yEnd; y++ {
		idx := y * w
		pixRow := y * stride
		rgba2ycc(pix[pixRow:pixRow+w*4], yPlane[idx:idx+w], cbPlane[idx:idx+w], crPlane[idx:idx+w])
	}
}

func extractYCbCrFromRGBASequential(src *image.RGBA, yPlane, cbPlane, crPlane []uint8, w, h int) {
	stride := src.Stride
	pix := src.Pix

	for y := 0; y < h; y++ {
		idx := y * w
		pixRow := y * stride
		rgba2ycc(pix[pixRow:pixRow+w*4], yPlane[idx:idx+w], cbPlane[idx:idx+w], crPlane[idx:idx+w])
	}
}

// extractYCbCrFromNRGBA converts an *image.NRGBA into planar Y, Cb, Cr slices.
// It reads RGB directly from Pix; for primarily opaque images this matches the old At/RGBA path well enough.
func extractYCbCrFromNRGBA(src *image.NRGBA, yPlane, cbPlane, crPlane []uint8, w, h int) {
	stride := src.Stride
	pix := src.Pix

	workers := runtime.NumCPU()
	if workers > h {
		workers = h
	}
	if workers < 1 {
		workers = 1
	}

	rowsPerWorker := (h + workers - 1) / workers

	var wg sync.WaitGroup
	for i := 0; i < workers; i++ {
		y0 := i * rowsPerWorker
		if y0 >= h {
			break
		}
		y1 := y0 + rowsPerWorker
		if y1 > h {
			y1 = h
		}

		wg.Add(1)
		go extractYCbCrFromNRGBAStripe(pix, stride, w, yPlane, cbPlane, crPlane, y0, y1, &wg)
	}
	wg.Wait()
}

func extractYCbCrFromNRGBAStripe(pix []byte, stride, w int, yPlane, cbPlane, crPlane []uint8, yStart, yEnd int, wg *sync.WaitGroup) {
	defer wg.Done()
	for y := yStart; y < yEnd; y++ {
		idx := y * w
		pixRow := y * stride
		rgba2ycc(pix[pixRow:pixRow+w*4], yPlane[idx:idx+w], cbPlane[idx:idx+w], crPlane[idx:idx+w])
	}
}

func extractYCbCrFromNRGBASequential(src *image.NRGBA, yPlane, cbPlane, crPlane []uint8, w, h int) {
	stride := src.Stride
	pix := src.Pix

	for y := 0; y < h; y++ {
		idx := y * w
		pixRow := y * stride
		rgba2ycc(pix[pixRow:pixRow+w*4], yPlane[idx:idx+w], cbPlane[idx:idx+w], crPlane[idx:idx+w])
	}
}

// extractYCbCrFromYCbCr copies (and upsamples) the planes in parallel stripes.
func extractYCbCrFromYCbCr(src *image.YCbCr, yPlane, cbPlane, crPlane []uint8, w, h int) {
	b := src.Bounds()
	minX, minY := b.Min.X, b.Min.Y

	workers := runtime.NumCPU()
	if workers > h {
		workers = h
	}
	if workers < 1 {
		workers = 1
	}
	rowsPerWorker := (h + workers - 1) / workers

	var wg sync.WaitGroup
	for i := 0; i < workers; i++ {
		y0 := i * rowsPerWorker
		if y0 >= h {
			break
		}
		y1 := y0 + rowsPerWorker
		if y1 > h {
			y1 = h
		}

		wg.Add(1)
		go extractYCbCrFromYCbCrStripe(src, minX, minY, w, yPlane, cbPlane, crPlane, y0, y1, &wg)
	}
	wg.Wait()
}

func extractYCbCrFromYCbCrFastRows(src *image.YCbCr, yPlane, cbPlane, crPlane []uint8, w, yStart, yEnd int) bool {
	yStride := src.YStride
	cStride := src.CStride
	yPix := src.Y
	cbPix := src.Cb
	crPix := src.Cr

	switch src.SubsampleRatio {
	case image.YCbCrSubsampleRatio444:
		for y := yStart; y < yEnd; y++ {
			base := y * w
			copy(yPlane[base:base+w], yPix[y*yStride:y*yStride+w])
			cRow := y * cStride
			copy(cbPlane[base:base+w], cbPix[cRow:cRow+w])
			copy(crPlane[base:base+w], crPix[cRow:cRow+w])
		}
		return true
	case image.YCbCrSubsampleRatio422:
		cw := (w + 1) / 2
		for y := yStart; y < yEnd; y++ {
			base := y * w
			copy(yPlane[base:base+w], yPix[y*yStride:y*yStride+w])
			si := y * cStride
			dup2(cbPlane[base:base+w], crPlane[base:base+w], cbPix[si:si+cw], crPix[si:si+cw])
		}
		return true
	case image.YCbCrSubsampleRatio420:
		cw := (w + 1) / 2
		for y := yStart; y < yEnd; y++ {
			base := y * w
			copy(yPlane[base:base+w], yPix[y*yStride:y*yStride+w])
			si := (y >> 1) * cStride
			dup2(cbPlane[base:base+w], crPlane[base:base+w], cbPix[si:si+cw], crPix[si:si+cw])
		}
		return true
	case image.YCbCrSubsampleRatio440:
		for y := yStart; y < yEnd; y++ {
			base := y * w
			copy(yPlane[base:base+w], yPix[y*yStride:y*yStride+w])
			cRow := (y >> 1) * cStride
			copy(cbPlane[base:base+w], cbPix[cRow:cRow+w])
			copy(crPlane[base:base+w], crPix[cRow:cRow+w])
		}
		return true
	case image.YCbCrSubsampleRatio411:
		for y := yStart; y < yEnd; y++ {
			base := y * w
			copy(yPlane[base:base+w], yPix[y*yStride:y*yStride+w])
			dstCb := cbPlane[base : base+w]
			dstCr := crPlane[base : base+w]
			si := y * cStride
			for di := 0; di < w; {
				cbv := cbPix[si]
				crv := crPix[si]
				si++
				dstCb[di] = cbv
				dstCr[di] = crv
				di++
				if di < w {
					dstCb[di] = cbv
					dstCr[di] = crv
					di++
				}
				if di < w {
					dstCb[di] = cbv
					dstCr[di] = crv
					di++
				}
				if di < w {
					dstCb[di] = cbv
					dstCr[di] = crv
					di++
				}
			}
		}
		return true
	case image.YCbCrSubsampleRatio410:
		for y := yStart; y < yEnd; y++ {
			base := y * w
			copy(yPlane[base:base+w], yPix[y*yStride:y*yStride+w])
			dstCb := cbPlane[base : base+w]
			dstCr := crPlane[base : base+w]
			si := (y >> 1) * cStride
			for di := 0; di < w; {
				cbv := cbPix[si]
				crv := crPix[si]
				si++
				dstCb[di] = cbv
				dstCr[di] = crv
				di++
				if di < w {
					dstCb[di] = cbv
					dstCr[di] = crv
					di++
				}
				if di < w {
					dstCb[di] = cbv
					dstCr[di] = crv
					di++
				}
				if di < w {
					dstCb[di] = cbv
					dstCr[di] = crv
					di++
				}
			}
		}
		return true
	default:
		return false
	}
}

func extractYCbCrFromYCbCrStripe(src *image.YCbCr, minX, minY, w int, yPlane, cbPlane, crPlane []uint8, yStart, yEnd int, wg *sync.WaitGroup) {
	defer wg.Done()
	if extractYCbCrFromYCbCrFastRows(src, yPlane, cbPlane, crPlane, w, yStart, yEnd) {
		return
	}
	rectMinX, rectMinY := src.Rect.Min.X, src.Rect.Min.Y
	yStride := src.YStride
	yPix := src.Y
	cbPix := src.Cb
	crPix := src.Cr

	for y := yStart; y < yEnd; y++ {
		yAbs := minY + y
		baseIdx := y * w
		yRow := (yAbs - rectMinY) * yStride
		for x := 0; x < w; x++ {
			xAbs := minX + x
			yPlane[baseIdx+x] = yPix[yRow+(xAbs-rectMinX)]
			ci := src.COffset(xAbs, yAbs)
			cbPlane[baseIdx+x] = cbPix[ci]
			crPlane[baseIdx+x] = crPix[ci]
		}
	}
}

func extractYCbCrFromYCbCrSequential(src *image.YCbCr, yPlane, cbPlane, crPlane []uint8, w, h int) {
	if extractYCbCrFromYCbCrFastRows(src, yPlane, cbPlane, crPlane, w, 0, h) {
		return
	}

	b := src.Bounds()
	minX, minY := b.Min.X, b.Min.Y
	rectMinX, rectMinY := src.Rect.Min.X, src.Rect.Min.Y

	yStride := src.YStride
	yPix := src.Y
	cbPix := src.Cb
	crPix := src.Cr

	for y := 0; y < h; y++ {
		yAbs := minY + y
		baseIdx := y * w
		yRow := (yAbs - rectMinY) * yStride
		for x := 0; x < w; x++ {
			xAbs := minX + x
			yPlane[baseIdx+x] = yPix[yRow+(xAbs-rectMinX)]
			ci := src.COffset(xAbs, yAbs)
			cbPlane[baseIdx+x] = cbPix[ci]
			crPlane[baseIdx+x] = crPix[ci]
		}
	}
}

func extractYCbCrFromGray(src *image.Gray, yPlane, cbPlane, crPlane []uint8, w, h int) {
	b := src.Bounds()
	minX, minY := b.Min.X, b.Min.Y
	rectMinX, rectMinY := src.Rect.Min.X, src.Rect.Min.Y
	stride := src.Stride
	pix := src.Pix

	workers := runtime.NumCPU()
	if workers > h {
		workers = h
	}
	if workers < 1 {
		workers = 1
	}
	rowsPerWorker := (h + workers - 1) / workers

	var wg sync.WaitGroup
	for i := 0; i < workers; i++ {
		y0 := i * rowsPerWorker
		if y0 >= h {
			break
		}
		y1 := y0 + rowsPerWorker
		if y1 > h {
			y1 = h
		}

		wg.Add(1)
		go extractYCbCrFromGrayStripe(pix, stride, minX, minY, rectMinX, rectMinY, w, yPlane, cbPlane, crPlane, y0, y1, &wg)
	}
	wg.Wait()
}

func extractYCbCrFromGrayStripe(pix []byte, stride, minX, minY, rectMinX, rectMinY, w int, yPlane, cbPlane, crPlane []uint8, yStart, yEnd int, wg *sync.WaitGroup) {
	defer wg.Done()
	for y := yStart; y < yEnd; y++ {
		yAbs := minY + y
		baseIdx := y * w
		pixRow := (yAbs - rectMinY) * stride
		for x := 0; x < w; x++ {
			xAbs := minX + x
			v := pix[pixRow+(xAbs-rectMinX)]
			yPlane[baseIdx+x] = v
			cbPlane[baseIdx+x] = 128
			crPlane[baseIdx+x] = 128
		}
	}
}

func extractYCbCrFromGraySequential(src *image.Gray, yPlane, cbPlane, crPlane []uint8, w, h int) {
	b := src.Bounds()
	minX, minY := b.Min.X, b.Min.Y
	rectMinX, rectMinY := src.Rect.Min.X, src.Rect.Min.Y
	stride := src.Stride
	pix := src.Pix

	for y := 0; y < h; y++ {
		yAbs := minY + y
		baseIdx := y * w
		pixRow := (yAbs - rectMinY) * stride
		for x := 0; x < w; x++ {
			xAbs := minX + x
			v := pix[pixRow+(xAbs-rectMinX)]
			yPlane[baseIdx+x] = v
			cbPlane[baseIdx+x] = 128
			crPlane[baseIdx+x] = 128
		}
	}
}

// allowedMacroSpreadForQuality returns the maximum spread as an 8.8 fixed-point
// value. The threshold is interpolated within each compatible block geometry.
func allowedMacroSpreadForQuality(quality int) int32 {
	fp := profileForQuality(quality)
	if fp >= 100*256 {
		fp = 100*256 - 1
	}
	switch {
	case fp >= 75*256:
		rem := 100*256 - fp
		return 256 + int32(int64(rem)*int64(rem)*63/(25*25*256))
	case fp >= 40*256:
		return 256*256 - int32((fp-40*256)*255/35)
	default:
		return 256*256 - int32(fp*255/40)
	}
}

// blockSpread distributes the fractional part of a threshold across blocks
// using their position. This avoids changing a large number of blocks at once
// when a threshold crosses an integer; it is deterministic across worker counts.
func blockSpread(spread int32, x, y int) int32 {
	whole, frac := spread>>8, uint32(spread&255)
	if frac == 0 {
		return whole
	}
	v := uint32(x)*0x1f123bb5 ^ uint32(y)*0x5f356495
	v ^= v >> 16
	v *= 0x7feb352d
	v ^= v >> 15
	v *= 0x846ca68b
	v ^= v >> 16
	if v&255 < frac {
		whole++
	}
	return whole
}

// canUseBigBlockChannel reports whether a macroblock's spread fits its threshold.
func canUseBigBlockChannel(plane []uint8, stride, height, x0, y0 int, spread int32) bool {
	if spread <= 0 {
		return false
	}
	if stride <= 0 || height <= 0 || x0 < 0 || y0 < 0 || macroBlock <= 0 {
		return false
	}
	if x0+macroBlock > stride || y0+macroBlock > height {
		return false
	}

	if macroBlock == 2 {
		idx0 := y0*stride + x0
		idx1 := idx0 + stride

		v0 := plane[idx0]
		v1 := plane[idx0+1]
		v2 := plane[idx1]
		v3 := plane[idx1+1]

		minV := v0
		maxV := v0
		if v1 < minV {
			minV = v1
		} else if v1 > maxV {
			maxV = v1
		}
		if v2 < minV {
			minV = v2
		} else if v2 > maxV {
			maxV = v2
		}
		if v3 < minV {
			minV = v3
		} else if v3 > maxV {
			maxV = v3
		}
		return int32(maxV)-int32(minV) < spread
	}

	if spread > 255 {
		return true // no byte range can reach it
	}
	// Branch-free row extremes; the early exit only needs row granularity.
	minV := plane[y0*stride+x0]
	maxV := minV
	for yy := 0; yy < macroBlock; yy++ {
		row := plane[(y0+yy)*stride+x0 : (y0+yy)*stride+x0+macroBlock]
		for _, v := range row {
			minV = min(minV, v)
			maxV = max(maxV, v)
		}
		if int32(maxV)-int32(minV) >= spread {
			return false
		}
	}
	return true
}

// encodeBlockPlane encodes a single block for one planar channel:
// - computes a mean-based threshold
// - computes FG/BG levels
// - returns whether a bi-level pattern is actually needed (FG != BG)
// - writes pattern bits to pw only when needed
func writePatternComposite(pw *bitWriter, bits uint64, bw, bh int) {
	if pw == nil {
		return
	}
	if bw == 6 && bh == 6 && smallBlock == 3 && macroBlock == 6 {
		const child = 3
		for qy := 0; qy < 2; qy++ {
			for qx := 0; qx < 2; qx++ {
				var sub uint64
				for yy := 0; yy < child; yy++ {
					for xx := 0; xx < child; xx++ {
						srcY := qy*child + yy
						srcX := qx*child + xx
						srcShift := 35 - (srcY*6 + srcX)
						sub <<= 1
						if ((bits >> srcShift) & 1) != 0 {
							sub |= 1
						}
					}
				}
				pw.writeBits(sub, 9)
			}
		}
		return
	}
	if bw == 8 && bh == 8 && smallBlock == 4 && macroBlock == 8 {
		const child = 4
		for qy := 0; qy < 2; qy++ {
			for qx := 0; qx < 2; qx++ {
				var sub uint64
				for yy := 0; yy < child; yy++ {
					for xx := 0; xx < child; xx++ {
						srcY := qy*child + yy
						srcX := qx*child + xx
						srcShift := 63 - (srcY*8 + srcX)
						sub <<= 1
						if ((bits >> srcShift) & 1) != 0 {
							sub |= 1
						}
					}
				}
				pw.writeBits(sub, 16)
			}
		}
		return
	}
	pw.writeBits(bits, uint8(bw*bh))
}

func encodeBlockPlane(plane []uint8, stride, height, x0, y0, bw, bh, quantStep int, pw *bitWriter) (uint8, uint8, bool, error) {
	fg, bg, pattern, bits, err := encodeBlockBits(plane, stride, height, x0, y0, bw, bh, quantStep)
	if pattern {
		writePatternComposite(pw, bits, bw, bh)
	}
	return fg, bg, pattern, err
}

// encodeBlockBits returns a block's levels and, for a two-tone block, its
// raster-order pattern: pixel (x,y) is bit bw*bh-1-(y*bw+x).
func encodeBlockBits(plane []uint8, stride, height, x0, y0, bw, bh, quantStep int) (uint8, uint8, bool, uint64, error) {
	total := bw * bh
	if total <= 0 {
		return 0, 0, false, 0, fmt.Errorf("invalid block size")
	}

	if bw == 1 && bh == 1 {
		if x0 < 0 || y0 < 0 || x0 >= stride {
			return 0, 0, false, 0, fmt.Errorf("encodeBlockPlane: index out of range")
		}
		idx := y0*stride + x0
		if idx < 0 || idx >= len(plane) {
			return 0, 0, false, 0, fmt.Errorf("encodeBlockPlane: index out of range")
		}
		v := quantizeLevel(plane[idx], quantStep)
		return v, v, false, 0, nil
	}

	if x0 < 0 || y0 < 0 || bw <= 0 || bh <= 0 || stride <= 0 || height <= 0 || x0+bw > stride {
		return 0, 0, false, 0, fmt.Errorf("encodeBlockPlane: index out of range")
	}
	if y0+bh > height {
		return 0, 0, false, 0, fmt.Errorf("encodeBlockPlane: index out of range")
	}

	if bw == 2 && bh == 2 {
		idx0 := y0*stride + x0
		idx1 := idx0 + stride

		v0 := plane[idx0]
		v1 := plane[idx0+1]
		v2 := plane[idx1]
		v3 := plane[idx1+1]

		sum := uint64(v0) + uint64(v1) + uint64(v2) + uint64(v3)
		avg := uint8(sum / 4)
		thr := avg

		var fgSum, bgSum uint64
		var fgCnt, bgCnt uint32

		var bits uint64
		isFg0 := v0 >= thr
		bits <<= 1
		if isFg0 {
			bits |= 1
			fgSum += uint64(v0)
			fgCnt++
		} else {
			bgSum += uint64(v0)
			bgCnt++
		}

		isFg1 := v1 >= thr
		bits <<= 1
		if isFg1 {
			bits |= 1
			fgSum += uint64(v1)
			fgCnt++
		} else {
			bgSum += uint64(v1)
			bgCnt++
		}

		isFg2 := v2 >= thr
		bits <<= 1
		if isFg2 {
			bits |= 1
			fgSum += uint64(v2)
			fgCnt++
		} else {
			bgSum += uint64(v2)
			bgCnt++
		}

		isFg3 := v3 >= thr
		bits <<= 1
		if isFg3 {
			bits |= 1
			fgSum += uint64(v3)
			fgCnt++
		} else {
			bgSum += uint64(v3)
			bgCnt++
		}

		if fgCnt == 0 || bgCnt == 0 {
			v := quantizeLevel(avg, quantStep)
			return v, v, false, 0, nil
		}
		fg := quantizeLevel(uint8(fgSum/uint64(fgCnt)), quantStep)
		bg := quantizeLevel(uint8(bgSum/uint64(bgCnt)), quantStep)
		if fg == bg {
			return fg, bg, false, 0, nil
		}
		return fg, bg, true, bits, nil
	}

	// Read the block once into a small stack buffer.
	var valsBuf [64]uint8
	if total > len(valsBuf) {
		return 0, 0, false, 0, fmt.Errorf("encodeBlockPlane: block too large")
	}
	vals := valsBuf[:total]

	var sum uint64
	i := 0
	for yy := 0; yy < bh; yy++ {
		row := (y0+yy)*stride + x0
		for xx := 0; xx < bw; xx++ {
			v := plane[row+xx]
			vals[i] = v
			sum += uint64(v)
			i++
		}
	}
	thr := uint8(sum / uint64(total))

	var fgSum, bgSum uint64
	var fgCnt, bgCnt uint32

	var bits uint64
	if encodeDither && bw >= 4 && bh >= 4 {
		lo, hi := byte(255), byte(0)
		for _, v := range vals {
			lo, hi = min(lo, v), max(hi, v)
		}
		bayer := [16]int{0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5}
		for i, v := range vals {
			x, y := x0+i%bw, y0+i/bw
			level := bayer[(y&3)*4+(x&3)]
			// Modulate the existing threshold gently, rather than spreading it
			// across the full block range and turning edges into heavy noise.
			threshold := int(thr)*32 + (2*level-15)*(int(hi)-int(lo))/4
			isFg := int(v)*32 >= threshold
			bits <<= 1
			if isFg {
				bits |= 1
				fgSum += uint64(v)
				fgCnt++
			} else {
				bgSum += uint64(v)
				bgCnt++
			}
		}
	} else {
		for _, v := range vals {
			isFg := v >= thr
			bits <<= 1
			if isFg {
				bits |= 1
				fgSum += uint64(v)
				fgCnt++
			} else {
				bgSum += uint64(v)
				bgCnt++
			}
		}
	}

	avg := uint8(sum / uint64(total))
	// A rare bright feature can leave floor(mean) at the background level,
	// collapsing a nonuniform block. Preserve larger differences while
	// allowing the lossy encoder to omit very small (under 8-level) changes.
	retry := false
	if (fgCnt == 0 || bgCnt == 0) && (encodeDither || sum > uint64(avg)*uint64(total)) {
		lo, hi := vals[0], vals[0]
		for _, v := range vals[1:] {
			lo, hi = min(lo, v), max(hi, v)
		}
		retry = int(hi)-int(lo) >= 8
	}
	if retry {
		fgSum, bgSum, fgCnt, bgCnt, bits = 0, 0, 0, 0, 0
		for _, v := range vals {
			bits <<= 1
			if v > avg {
				bits |= 1
				fgSum += uint64(v)
				fgCnt++
			} else {
				bgSum += uint64(v)
				bgCnt++
			}
		}
	}
	if fgCnt == 0 || bgCnt == 0 {
		v := quantizeLevel(avg, quantStep)
		return v, v, false, 0, nil
	}
	fg := quantizeLevel(uint8(fgSum/uint64(fgCnt)), quantStep)
	bg := quantizeLevel(uint8(bgSum/uint64(bgCnt)), quantStep)
	if fg == bg {
		return fg, bg, false, 0, nil
	}
	if encodePattern2 && bw == bh && bw >= 4 {
		bits = simplifyPattern2(bits, bw)
		if bits == 0 {
			return bg, bg, false, 0, nil
		}
		all := ^uint64(0) >> (64 - uint(bw*bh))
		if bits == all {
			return fg, fg, false, 0, nil
		}
	}
	return fg, bg, true, bits, nil
}

// simplifyPattern2 expands 2x2 majority samples when at most 1/16 of the mask
// bits change. It keeps the old bitstream layout, allowing entropy coding to
// exploit repeated patterns; it does not guarantee a smaller file.
func simplifyPattern2(bits uint64, size int) uint64 {
	if size != 4 && size != 8 {
		return bits
	}
	var out uint64
	changes := 0
	for y := 0; y < size; y += 2 {
		for x := 0; x < size; x += 2 {
			count := 0
			for dy := 0; dy < 2; dy++ {
				for dx := 0; dx < 2; dx++ {
					count += int((bits >> uint(size*size-1-(y+dy)*size-x-dx)) & 1)
				}
			}
			if count == 2 {
				return bits
			} // do not arbitrarily break a tie
			changes += min(count, 4-count)
			if count >= 3 {
				for dy := 0; dy < 2; dy++ {
					for dx := 0; dx < 2; dx++ {
						out |= 1 << uint(size*size-1-(y+dy)*size-x-dx)
					}
				}
			}
		}
	}
	if changes > size*size/16 {
		return bits
	}
	return out
}

// encodeChannelBlock optionally replaces a low-contrast block with its
// quantized average. This reduces chroma detail at the lower quality levels.
func encodeChannelBlock(plane []uint8, stride, height, x0, y0, bw, bh, step int, solidThreshold int, pw *bitWriter) (uint8, uint8, bool, error) {
	fg, bg, pattern, bits, err := encodeChannelBlockBits(plane, stride, height, x0, y0, bw, bh, step, solidThreshold)
	if pattern {
		writePatternComposite(pw, bits, bw, bh)
	}
	return fg, bg, pattern, err
}

// block encodes the block (x0, y0, bw, bh) of plane with the channel's
// limits, writing its pattern bits to pw; with a lambda a two-tone block is
// kept only when its error saving pays for its second value and its mask.
func (s *encoderChannelScratch) block(plane []uint8, stride, height, x0, y0, bw, bh int, pw *bitWriter) (uint8, uint8, bool, error) {
	fg, bg, pattern, bits, err := encodeChannelBlockBits(plane, stride, height, x0, y0, bw, bh, s.quantStep, s.solidThreshold)
	if pattern && s.glyph && bw == 8 && bh == 8 {
		fg, bg, pattern, bits = fitGlyphBlock(plane, stride, x0, y0, fg, bg, s.quantStep)
	}
	if pattern && s.lambda > 0 {
		if v, solid := rdSolid(plane, stride, x0, y0, bw, bh, fg, bg, bits, s.quantStep, s.lambda); solid {
			fg, bg, pattern = v, v, false
		}
	}
	if pattern {
		writePatternComposite(pw, bits, bw, bh)
	}
	return fg, bg, pattern, err
}

// quad is block for a 2x2 block without a lambda (the small blocks of 4x4
// macroblocks and the stripes beside them): the same values and bits,
// without the general path's checks, loops and branches per pixel.
func (s *encoderChannelScratch) quad(plane []uint8, stride, x0, y0 int, pw *bitWriter) (uint8, uint8, bool) {
	i := y0*stride + x0
	r0, r1 := plane[i:i+2:i+2], plane[i+stride:i+stride+2:i+stride+2]
	v0, v1, v2, v3 := r0[0], r0[1], r1[0], r1[1]
	step := s.quantStep
	if t := s.solidThreshold; t > 0 && (t >= 256 || int(max(v0, v1, v2, v3))-int(min(v0, v1, v2, v3)) < t) {
		v := quantizeLevel(uint8((uint32(v0)+uint32(v1)+uint32(v2)+uint32(v3))/4), step)
		return v, v, false
	}
	fg, bg, bits := quadLevels(v0, v1, v2, v3, step)
	if fg == bg {
		return fg, bg, false
	}
	pw.writeBits(bits, 4)
	return fg, bg, true
}

// square is block for an n x n block (4 or 8) without dithering, simplified
// patterns, glyph tiles or a lambda: the same values and bits in one pass
// over the pixels and one more, the classification without a branch.
func (s *encoderChannelScratch) squareCore(plane []uint8, stride, x0, y0, n int) (uint8, uint8, bool, uint64) {
	total := uint32(n * n)
	sum, lo, hi := s.pyr[n/4].at(x0, y0, n) // the sum, least and greatest value from the pyramid
	mean := uint8(sum / total)
	step := s.quantStep
	if t := s.solidThreshold; t > 0 && (t >= 256 || int(hi)-int(lo) < t) {
		v := quantizeLevel(mean, step)
		return v, v, false, 0
	}
	// v >= mean set; when that leaves one side empty and the block spans 8
	// levels or more, v > mean (encodeBlockBits' retry).
	// An 8x8 block of 4x4 small blocks writes its mask by quarters
	// (writePatternComposite): the bits are made in that order.
	quarters := n == 8 && smallBlock == 4 && macroBlock == 8
	split := func(strict uint32) (bits uint64, fgSum, fgCnt uint32) {
		thr := uint32(mean) + strict
		add := func(row []uint8) {
			for _, v := range row {
				f := 1 ^ ((uint32(v) - thr) >> 31)
				bits = bits<<1 | uint64(f)
				fgSum += uint32(v) * f
				fgCnt += f
			}
		}
		if quarters {
			for _, q := range [4][2]int{{0, 0}, {4, 0}, {0, 4}, {4, 4}} {
				for y := y0 + q[1]; y < y0+q[1]+4; y++ {
					add(plane[y*stride+x0+q[0] : y*stride+x0+q[0]+4])
				}
			}
			return
		}
		for y := y0; y < y0+n; y++ {
			add(plane[y*stride+x0 : y*stride+x0+n])
		}
		return
	}
	bits, fgSum, fgCnt := split(0)
	if (fgCnt == 0 || fgCnt == total) && sum > uint32(mean)*total && int(hi)-int(lo) >= 8 {
		bits, fgSum, fgCnt = split(1)
	}
	if fgCnt == 0 || fgCnt == total {
		v := quantizeLevel(mean, step)
		return v, v, false, 0
	}
	if int(fgSum/fgCnt)-int((sum-fgSum)/(total-fgCnt)) < s.toneMin {
		v := quantizeLevel(mean, step)
		return v, v, false, 0
	}
	fg := quantizeLevel(uint8(fgSum/fgCnt), step)
	bg := quantizeLevel(uint8((sum-fgSum)/(total-fgCnt)), step)
	if fg == bg {
		return fg, bg, false, 0
	}
	return fg, bg, true, bits
}

// square is squareCore with the mask written to pw.
func (s *encoderChannelScratch) square(plane []uint8, stride, x0, y0, n int, pw *bitWriter) (uint8, uint8, bool) {
	fg, bg, pat, bits := s.squareCore(plane, stride, x0, y0, n)
	if pat {
		s.writeMask(pw, bits, n)
	}
	return fg, bg, pat
}

// pyr2Go fills the 2x2 blocks of rows r0 and r1 from block from: their
// sums, least and greatest values.
func pyr2Go(r0, r1 []uint8, sum []uint16, lo, hi []uint8, from int) {
	lo, hi = lo[:len(sum)], hi[:len(sum)]
	for x := from; x < len(sum); x++ {
		a, b, c, d := r0[2*x], r0[2*x+1], r1[2*x], r1[2*x+1]
		sum[x] = uint16(a) + uint16(b) + uint16(c) + uint16(d)
		lo[x], hi[x] = min(a, b, c, d), max(a, b, c, d)
	}
}

// rdSolid weighs a two-tone block (raster pattern bits, set: fg) against
// its quantized mean: it returns the mean and whether the two tones save
// less squared error than lambda times their bits (a value and the mask).
func rdSolid(plane []uint8, stride, x0, y0, bw, bh int, fg, bg uint8, bits uint64, step int, lambda float64) (uint8, bool) {
	n := bw * bh
	sum := 0
	for y := y0; y < y0+bh; y++ {
		for _, v := range plane[y*stride+x0 : y*stride+x0+bw] {
			sum += int(v)
		}
	}
	m := int(quantizeLevel(uint8(sum/n), step))
	var sseS, sseT int
	sh := n - 1
	for y := y0; y < y0+bh; y++ {
		for _, v := range plane[y*stride+x0 : y*stride+x0+bw] {
			t := int(bg)
			if bits>>sh&1 != 0 {
				t = int(fg)
			}
			sh--
			sseS += (int(v) - m) * (int(v) - m)
			sseT += (int(v) - t) * (int(v) - t)
		}
	}
	return uint8(m), float64(sseS-sseT) < lambda*float64(8+n)
}

// encodeChannelBlockBits is encodeChannelBlock returning raster pattern bits.
func encodeChannelBlockBits(plane []uint8, stride, height, x0, y0, bw, bh, step int, solidThreshold int) (uint8, uint8, bool, uint64, error) {
	if solidThreshold <= 0 {
		return encodeBlockBits(plane, stride, height, x0, y0, bw, bh, step)
	}
	if x0 < 0 || y0 < 0 || bw <= 0 || bh <= 0 || stride <= 0 || height <= 0 || x0+bw > stride || y0+bh > height || (y0+bh-1)*stride+x0+bw > len(plane) {
		return 0, 0, false, 0, fmt.Errorf("encodeChannelBlock: index out of range")
	}
	var sum int
	minV, maxV := byte(255), byte(0)
	if solidThreshold >= 256 {
		for y := 0; y < bh; y++ {
			row := (y0+y)*stride + x0
			for x := 0; x < bw; x++ {
				sum += int(plane[row+x])
			}
		}
	} else {
		for y := 0; y < bh; y++ {
			row := (y0+y)*stride + x0
			for x := 0; x < bw; x++ {
				v := plane[row+x]
				sum += int(v)
				minV = min(minV, v)
				maxV = max(maxV, v)
			}
		}
	}
	if solidThreshold < 256 && int(maxV)-int(minV) >= solidThreshold {
		return encodeBlockBits(plane, stride, height, x0, y0, bw, bh, step)
	}
	v := quantizeLevel(uint8(sum/(bw*bh)), step)
	return v, v, false, 0, nil
}

type encoderChannelScratch struct {
	quantStep      int
	solidThreshold int
	levels         *[256]uint8 // the levels fitted to the picture (block_levels.go; nil: the step's)
	toneMin        int         // the least contrast of a block's two tones (block_levels.go; 0: the levels')
	wholeMacro     bool        // every macroblock whole (Encoder.BlockChroma)
	// The palettes (block_palette.go): on, the channel's by kind, the
	// stream rewritten, the scratch of its layout.
	palOn       bool
	palAdaptive bool
	pal         [pkKinds]*palTab
	palOut      []byte
	palW        palWork
	// The chat mode (block_chat.go): keep the blocks and masks.
	recordCells bool
	cells       []CellAt
	lambda      float64 // two-tone blocks must pay this per bit (Encoder.BlockSolidLuma)
	glyph       bool    // two-tone 8x8 blocks drawn by glyph tiles (Encoder.BlockGlyphs)
	sizeBuf     bytes.Buffer
	typeBuf     bytes.Buffer
	patternBuf  bytes.Buffer
	fgVals      []uint8
	bgVals      []uint8
	pyr         [3]blockStats // the plane's 2x2, 4x4 and 8x8 blocks (pyramid)

	// Merging (block_merge.go): on, and the share a channel's merge
	// must take away; each macroblock's planned coding and merge state.
	merge    bool
	mergeMin float64
	mRes     []macroPlan
	mState   []int8
	mMap     bitAppender
	mLevel   [3][]int32 // groups of 2x2, 4x4, 8x8 macroblocks: one solid value, or -1
	mKeyBuf  []int32
	mKey     []int32 // the chat mode: each macroblock's Cb, Cr, kept apart by merging (nil: none)
}

// blockStats are the sum, least and greatest value of each n x n block of
// a plane's w4 x h4 area, w blocks a row.
type blockStats struct {
	sum    []uint16
	lo, hi []uint8
	w      int
}

// at is block (x0, y0)'s sum, least and greatest value (x0, y0 multiples
// of the level's side n).
func (b *blockStats) at(x0, y0, n int) (uint32, uint8, uint8) {
	i := y0/n*b.w + x0/n
	return uint32(b.sum[i]), b.lo[i], b.hi[i]
}

// pyramid fills scratch.pyr up to blocks of side top (4 or 8) over the
// plane's w4 x h4 area: each level from the four blocks of the one below,
// the first from the pixels.
func (s *encoderChannelScratch) pyramid(plane []uint8, stride, w4, h4, top int) {
	l := &s.pyr[0]
	l.w = w4 / 2
	n := l.w * (h4 / 2)
	l.sum, l.lo, l.hi = grow(l.sum, n), grow(l.lo, n), grow(l.hi, n)
	for y := 0; y+1 < h4; y += 2 {
		r0, r1 := plane[y*stride:y*stride+w4], plane[(y+1)*stride:(y+1)*stride+w4]
		o := y / 2 * l.w
		pyr2(r0, r1, l.sum[o:o+l.w], l.lo[o:o+l.w], l.hi[o:o+l.w])
	}
	for k := 1; k < 3 && 2<<k <= top; k++ {
		p, l := &s.pyr[k-1], &s.pyr[k]
		side := 2 << k
		l.w = w4 / side
		h := h4 / side
		l.sum, l.lo, l.hi = grow(l.sum, l.w*h), grow(l.lo, l.w*h), grow(l.hi, l.w*h)
		for y := range h {
			a, b := 2*y*p.w, (2*y+1)*p.w
			for x := range l.w {
				i, j := a+2*x, b+2*x
				o := y*l.w + x
				l.sum[o] = p.sum[i] + p.sum[i+1] + p.sum[j] + p.sum[j+1]
				l.lo[o] = min(p.lo[i], p.lo[i+1], p.lo[j], p.lo[j+1])
				l.hi[o] = max(p.hi[i], p.hi[i+1], p.hi[j], p.hi[j+1])
			}
		}
	}
}

type encodeChannelSpec struct {
	id    int
	plane []uint8
}

type encodeChannelResult struct {
	blockCount   uint32
	sizeBytes    []byte
	typeBytes    []byte
	patternBytes []byte
	fgVals       []uint8
	bgVals       []uint8
	err          error
}

func encodeChannelWorker(e *Encoder, dst *encodeChannelResult, plane []uint8, stride, w4, h4, fullW, fullH int, useMacro bool, scratch *encoderChannelScratch, wg *sync.WaitGroup) {
	defer wg.Done()
	blockCount, sizeBytes, typeBytes, patternBytes, fgVals, bgVals, err := e.encodeChannelReuse(plane, stride, w4, h4, fullW, fullH, useMacro, scratch)
	dst.blockCount = blockCount
	dst.sizeBytes = sizeBytes
	dst.typeBytes = typeBytes
	dst.patternBytes = patternBytes
	dst.fgVals = fgVals
	dst.bgVals = bgVals
	dst.err = err
}

// Encoder reuses large scratch buffers across Encode calls to reduce allocations.
// It is not safe for concurrent use. The returned []byte is reused and will be
// overwritten on the next Encode call.
