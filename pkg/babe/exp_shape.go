package babe

import (
	"bytes"
	"encoding/binary"
	"fmt"
	"image"
	"image/color"
	"image/jpeg"
)

// How Babe exp codes a new shape's pixels (ExpEncoder.Codec; the frame
// carries the one used): ExpAuto is JPEG below q100 and without loss at
// q100 (on a call, 2026-11-22: JPEG at q0 a quarter of the lossless
// shapes' bytes at the same PSNR, at q50 half; Babe block, tried, larger
// than both: a channel's framing in every small shape). JPEG goes without
// its header: both sides know what is in it (the box's size from the
// mask, the quality from the frame), so only the rest is sent.
const (
	ExpAuto = iota
	ExpLossless
	ExpJPEG
	// ExpSplit is Babe split at q, its first 12 bytes (BSM4, the width
	// and height) not sent.
	ExpSplit
)

// expCodec is the codec used at q.
func expCodec(codec, q int) int {
	if codec != ExpAuto {
		return codec
	}
	if q >= 100 {
		return ExpLossless
	}
	return ExpJPEG
}

// expCoders are a side's coders for the shapes' pixels.
type expCoders struct {
	jpegQ int      // JPEG's quality, when set (else expJPEGQuality(q))
	enc   *Encoder // Babe split's
	dec   *Decoder
	head  map[[3]int][]byte // the JPEG's header by width, height, quality
}

// expJPEGQuality is JPEG's quality of a new shape at q (10 to 95).
func expJPEGQuality(q int) int { return 10 + max(0, min(100, q))*85/100 }

// jpegQuality is the JPEG quality c codes at, at q.
func (c *expCoders) jpegQuality(q int) int {
	if c.jpegQ > 0 {
		return c.jpegQ
	}
	return expJPEGQuality(q)
}

// expShape codes (e) or decodes (d) a new shape's pixels by codec; what
// both sides keep (the codec's decoding) replaces pix.
func expShape(e *ctxEncoder, d *ctxDecoder, m *expModels, sw, sh int, mask []uint64, pix *[3][]byte, q, codec int, c *expCoders) error {
	if codec == ExpLossless {
		return expShapeLossless(e, d, m, sw, sh, mask, pix)
	}
	if codec != ExpJPEG && codec != ExpSplit {
		return fmt.Errorf("exp: an unknown shape codec")
	}
	var body []byte
	if e != nil {
		var err error
		if body, err = c.pack(sw, sh, mask, pix, q, codec); err != nil {
			return err
		}
		for b := 3; b >= 0; b-- {
			expByte(e, nil, &m.jlen[b], (len(body)>>(8*b))&255)
		}
		for _, v := range body {
			expByte(e, nil, &m.jbyte, int(v))
		}
	} else {
		n := 0
		for b := 3; b >= 0; b-- {
			n |= expByte(nil, d, &m.jlen[b], 0) << (8 * b)
		}
		if n <= 0 || n > 1<<24 {
			return fmt.Errorf("exp: a bad shape")
		}
		body = make([]byte, n)
		for i := range body {
			body[i] = byte(expByte(nil, d, &m.jbyte, 0))
		}
	}
	im, err := c.unpack(body, sw, sh, q, codec)
	if err != nil {
		return err
	}
	*pix = expGather(im, sw, sh, mask)
	return nil
}

// expByte codes (e, v) or decodes (d) a byte as eight bits of a tree.
func expByte(e *ctxEncoder, d *ctxDecoder, t *[256]bitModel, v int) int {
	node := 1
	for b := 7; b >= 0; b-- {
		var bit int
		if e != nil {
			bit = (v >> b) & 1
			e.encode(&t[node], uint32(bit))
		} else {
			bit = int(d.decode(&t[node]))
		}
		node = node*2 + bit
	}
	return node - 256
}

// expBox is a shape's box as a picture (4:4:4): the shape's pixels, the
// mask's outside their mean.
func expBox(sw, sh int, mask []uint64, pix *[3][]byte) *image.YCbCr {
	var mean [3]int
	n := len(pix[0])
	for c := range mean {
		for _, v := range pix[c] {
			mean[c] += int(v)
		}
		mean[c] = (mean[c] + n/2) / max(1, n)
	}
	img := image.NewYCbCr(image.Rect(0, 0, sw, sh), image.YCbCrSubsampleRatio444)
	k := 0
	for y := 0; y < sh; y++ {
		for x := 0; x < sw; x++ {
			v := [3]byte{byte(mean[0]), byte(mean[1]), byte(mean[2])}
			if expBit(mask, y*sw+x) {
				v = [3]byte{pix[0][k], pix[1][k], pix[2][k]}
				k++
			}
			i := y*sw + x
			img.Y[i], img.Cb[i], img.Cr[i] = v[0], v[1], v[2]
		}
	}
	return img
}

// expGather is the pixels under the mask of a decoded box, raster order.
func expGather(im image.Image, sw, sh int, mask []uint64) [3][]byte {
	var out [3][]byte
	ycc, isYCC := im.(*image.YCbCr)
	for y := 0; y < sh; y++ {
		for x := 0; x < sw; x++ {
			if !expBit(mask, y*sw+x) {
				continue
			}
			var v [3]byte
			if isYCC {
				ci := ycc.COffset(ycc.Rect.Min.X+x, ycc.Rect.Min.Y+y)
				v = [3]byte{ycc.Y[ycc.YOffset(ycc.Rect.Min.X+x, ycc.Rect.Min.Y+y)], ycc.Cb[ci], ycc.Cr[ci]}
			} else {
				r, g, b, _ := im.At(im.Bounds().Min.X+x, im.Bounds().Min.Y+y).RGBA()
				v[0], v[1], v[2] = color.RGBToYCbCr(uint8(r>>8), uint8(g>>8), uint8(b>>8))
			}
			for c := range out {
				out[c] = append(out[c], v[c])
			}
		}
	}
	return out
}

// pack is a shape's box as JPEG without its header.
func (c *expCoders) pack(sw, sh int, mask []uint64, pix *[3][]byte, q, codec int) ([]byte, error) {
	img := expBox(sw, sh, mask, pix)
	if codec == ExpSplit {
		if c.enc == nil {
			c.enc = NewEncoder()
			c.enc.Mode = ModeSplit
		}
		b, err := c.enc.Encode(img, q, false)
		if err != nil {
			return nil, err
		}
		if len(b) < 12 || string(b[:4]) != "BSM4" {
			return nil, fmt.Errorf("exp: not a BSM4 stream")
		}
		return append([]byte{}, b[12:]...), nil
	}
	var buf bytes.Buffer
	if err := jpeg.Encode(&buf, img, &jpeg.Options{Quality: c.jpegQuality(q)}); err != nil {
		return nil, err
	}
	b := buf.Bytes()
	head, err := c.jpegHead(sw, sh, q)
	if err != nil {
		return nil, err
	}
	if !bytes.HasPrefix(b, head) || len(b) < len(head)+2 {
		return nil, fmt.Errorf("exp: a JPEG's header unlike the one rebuilt")
	}
	return append([]byte{}, b[len(head):len(b)-2]...), nil
}

// unpack decodes a shape's box from body (its header rebuilt).
func (c *expCoders) unpack(body []byte, sw, sh, q, codec int) (image.Image, error) {
	if codec == ExpSplit {
		full := []byte("BSM4")
		full = binary.BigEndian.AppendUint32(full, uint32(sw))
		full = binary.BigEndian.AppendUint32(full, uint32(sh))
		full = append(full, body...)
		if c.dec == nil {
			c.dec = NewDecoder()
		}
		im, err := c.dec.DecodeNative(full)
		if err != nil {
			return nil, err
		}
		if im.Bounds().Dx() != sw || im.Bounds().Dy() != sh {
			return nil, fmt.Errorf("exp: a shape's box of another size")
		}
		return im, nil
	}
	head, err := c.jpegHead(sw, sh, q)
	if err != nil {
		return nil, err
	}
	full := append(append(append([]byte{}, head...), body...), 0xff, 0xd9)
	im, err := jpeg.Decode(bytes.NewReader(full))
	if err != nil {
		return nil, err
	}
	if im.Bounds().Dx() != sw || im.Bounds().Dy() != sh {
		return nil, fmt.Errorf("exp: a shape's box of another size")
	}
	return im, nil
}

// jpegHead is Go's JPEG header for a sw x sh colour picture at q (the
// quality's tables, the size, the standard Huffman tables: the same for
// any picture of that size), through the start of scan.
func (c *expCoders) jpegHead(sw, sh, q int) ([]byte, error) {
	k := [3]int{sw, sh, c.jpegQuality(q)}
	if h, ok := c.head[k]; ok {
		return h, nil
	}
	var buf bytes.Buffer
	img := image.NewYCbCr(image.Rect(0, 0, sw, sh), image.YCbCrSubsampleRatio444)
	if err := jpeg.Encode(&buf, img, &jpeg.Options{Quality: k[2]}); err != nil {
		return nil, err
	}
	b := buf.Bytes()
	for i := 2; i+3 < len(b); {
		if b[i] != 0xff {
			return nil, fmt.Errorf("exp: a JPEG without its markers")
		}
		n := int(b[i+2])<<8 | int(b[i+3])
		if b[i+1] == 0xda {
			if c.head == nil {
				c.head = map[[3]int][]byte{}
			}
			c.head[k] = append([]byte{}, b[:i+2+n]...)
			return c.head[k], nil
		}
		i += 2 + n
	}
	return nil, fmt.Errorf("exp: a JPEG without its scan")
}
