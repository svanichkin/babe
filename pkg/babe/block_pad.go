package babe

import (
	"fmt"
	"image"
)

// A block picture whose sides are not multiples of 4 is coded padded to them
// (its last column and row repeated) and cut on decoding. Before, its small
// blocks were single pixels and the file about twice the size.
//
// The file: padMagic, a byte of the columns (high four bits) and the rows
// added, the padded picture's file less its magic.
const padMagic = "BBP1"

// padded is whether encodePadded codes a picture of w x h at quality q.
func (e *Encoder) padded(w, h, q int) bool {
	return e.Mode == ModeBlock && !e.Hybrid && q != 100 && e.TextCellScale == 0 && (w%4 != 0 || h%4 != 0)
}

func (e *Encoder) encodePadded(img image.Image, q int, bw bool) ([]byte, error) {
	b := img.Bounds()
	w, h := b.Dx(), b.Dy()
	pw, ph := (w+3)&^3, (h+3)&^3
	if err := checkImageSize(pw, ph); err != nil {
		return nil, err
	}
	var src [3][]byte
	p := image.NewYCbCr(image.Rect(0, 0, pw, ph), image.YCbCrSubsampleRatio444)
	for c := range src {
		src[c] = make([]byte, w*h)
	}
	extractYCbCrPlanesInto(img, src[0], src[1], src[2])
	for c, dst := range [3][]byte{p.Y, p.Cb, p.Cr} {
		for y := range ph {
			row := dst[y*pw : (y+1)*pw]
			copy(row, src[c][min(y, h-1)*w:][:w])
			for x := w; x < pw; x++ {
				row[x] = row[w-1]
			}
		}
	}
	f, err := e.encodeOwn(p, q, bw)
	if err != nil {
		return nil, err
	}
	if string(f[:len(blockMagic)]) != blockMagic {
		return nil, fmt.Errorf("block: a padded picture of another kind")
	}
	out := append([]byte(padMagic), byte((pw-w)<<4|(ph-h)))
	return append(out, f[len(blockMagic):]...), nil
}

// decodePadded decodes encodePadded's.
func (d *Decoder) decodePadded(data []byte) (*image.RGBA, error) {
	if len(data) < len(padMagic)+1 {
		return nil, fmt.Errorf("block: a short padded picture")
	}
	cw, ch := int(data[len(padMagic)]>>4), int(data[len(padMagic)]&15)
	im, err := d.Decode(append([]byte(blockMagic), data[len(padMagic)+1:]...), false)
	if err != nil {
		return nil, err
	}
	w, h := im.Rect.Dx()-cw, im.Rect.Dy()-ch
	if cw > 3 || ch > 3 || w < 1 || h < 1 {
		return nil, fmt.Errorf("block: a bad padding")
	}
	if d.yccReady {
		d.ycc.Rect = image.Rect(0, 0, w, h)
	}
	d.cut = growRGBA(d.cut, w, h)
	for y := range h {
		copy(d.cut.Pix[4*w*y:4*w*(y+1)], im.Pix[y*im.Stride:])
	}
	return d.cut, nil
}

func growRGBA(im *image.RGBA, w, h int) *image.RGBA {
	if im == nil || im.Rect.Dx() != w || im.Rect.Dy() != h {
		return image.NewRGBA(image.Rect(0, 0, w, h))
	}
	return im
}
