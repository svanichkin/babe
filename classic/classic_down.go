package classic

import (
	"encoding/binary"
	"fmt"
	"image"
	"image/draw"
)

// Fewer, larger cells below the classic mode's lowest quality
// (Encoder.ClassicDown, -cdown=f, experimental): as Say does when its
// quality falls, the picture is coded at 1/f of its size (each f x f
// square averaged) and the decoder enlarges it back, every pixel repeated
// f x f times, so the glyph cells of 4x8 become 4f x 8f. The file is the
// smaller picture's, wrapped: classicDownMagic, the width and height
// (uint32 big-endian), f, then the inner file.
const classicDownMagic = "BCDN"

// shrinkRGBA averages im over f x f squares (the last ones partial).
func shrinkRGBA(im image.Image, f int) *image.RGBA {
	b := im.Bounds()
	src := image.NewRGBA(image.Rect(0, 0, b.Dx(), b.Dy()))
	draw.Draw(src, src.Rect, im, b.Min, draw.Src)
	w, h := b.Dx(), b.Dy()
	sw, sh := (w+f-1)/f, (h+f-1)/f
	out := image.NewRGBA(image.Rect(0, 0, sw, sh))
	for y := 0; y < sh; y++ {
		for x := 0; x < sw; x++ {
			var s [3]int
			n := 0
			for j := y * f; j < min(h, y*f+f); j++ {
				for i := x * f; i < min(w, x*f+f); i++ {
					p := src.Pix[j*src.Stride+4*i:]
					s[0], s[1], s[2] = s[0]+int(p[0]), s[1]+int(p[1]), s[2]+int(p[2])
					n++
				}
			}
			o := out.Pix[y*out.Stride+4*x:]
			o[0], o[1], o[2], o[3] = uint8((s[0]+n/2)/n), uint8((s[1]+n/2)/n), uint8((s[2]+n/2)/n), 255
		}
	}
	return out
}

// encodeDown codes im at 1/f of its size and wraps the file.
func (e *Encoder) encodeDown(im image.Image, quality int, bwmode bool, f int) ([]byte, error) {
	b := im.Bounds()
	keep := e.ClassicDown
	e.ClassicDown = 0
	inner, err := e.encode(shrinkRGBA(im, f), quality, bwmode, e.ClassicChromaQ)
	e.ClassicDown = keep
	if err != nil {
		return nil, err
	}
	out := make([]byte, 0, len(inner)+13)
	out = append(out, classicDownMagic...)
	out = binary.BigEndian.AppendUint32(out, uint32(b.Dx()))
	out = binary.BigEndian.AppendUint32(out, uint32(b.Dy()))
	out = append(out, byte(f))
	return append(out, inner...), nil
}

// decodeDown decodes a wrapped file and enlarges it to its size.
func (d *Decoder) decodeDown(data []byte, postfilter bool) (*image.RGBA, error) {
	if len(data) < 13 {
		return nil, fmt.Errorf("classic: truncated %s", classicDownMagic)
	}
	w, h, f := int(binary.BigEndian.Uint32(data[4:])), int(binary.BigEndian.Uint32(data[8:])), int(data[12])
	if err := checkImageSize(w, h); err != nil {
		return nil, err
	}
	small, err := d.Decode(data[13:], postfilter)
	if err != nil {
		return nil, err
	}
	sw, sh := small.Rect.Dx(), small.Rect.Dy()
	if f < 2 || sw != (w+f-1)/f || sh != (h+f-1)/f {
		return nil, fmt.Errorf("classic: %s sizes %dx%d by %d against %dx%d", classicDownMagic, w, h, f, sw, sh)
	}
	out := image.NewRGBA(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		row := small.Pix[(y/f)*small.Stride:]
		o := out.Pix[y*out.Stride:]
		for x := 0; x < w; x++ {
			copy(o[4*x:4*x+4], row[4*(x/f):4*(x/f)+4])
		}
	}
	return out, nil
}
