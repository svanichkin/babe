package babe

import "image"

// DecodeNative decodes data as Decode does and hands the picture over in
// the form the decoder holds it exactly: Y, Cb and Cr planes (an
// *image.YCbCr, 4:4:4, full range as JFIF) when converting them by the
// decoder's formula (ycbcrPixel; text cells: color.YCbCrToRGB) gives
// Decode's RGBA, so that whoever shows it lets the GPU convert it (Core
// Video, Metal) and the decoder skips its last pass; else the *image.RGBA.
// Planes: the block mode's blocks (lossy), split's BSP1
// without curves or exact cell colours, text cells. RGBA: lossless (8-bit
// YCbCr does not keep RGB), BSP1 with RGB
// drawn over it, the older formats. Either is the Decoder's own, valid
// until its next Decode.
func (d *Decoder) DecodeNative(data []byte) (image.Image, error) {
	d.yccWanted, d.yccReady = true, false
	im, err := d.Decode(data, false)
	d.yccWanted = false
	if err != nil {
		return nil, err
	}
	if d.yccReady {
		return &d.ycc, nil
	}
	return im, nil
}

// setYCC makes the planes y, cb, cr (yStride and cStride a row) of a w x h
// picture d's YCbCr picture.
func (d *Decoder) setYCC(y, cb, cr []byte, yStride, cStride, w, h int) {
	d.ycc = image.YCbCr{Y: y, Cb: cb, Cr: cr, YStride: yStride, CStride: cStride,
		SubsampleRatio: image.YCbCrSubsampleRatio444, Rect: image.Rect(0, 0, w, h)}
	d.yccReady = true
}

// greyChroma is a w·h plane of 128 (the chroma of a grey picture).
func (d *Decoder) greyChroma(n int) []byte {
	if len(d.yccGrey) != n {
		d.yccGrey = make([]byte, n)
		for i := range d.yccGrey {
			d.yccGrey[i] = 128
		}
	}
	return d.yccGrey
}

// textYCC draws text cells (z.glyphs, cols x rows; each cell's background
// and foreground Y, Cb, Cr in z.ycw) into d's planes of a w x h picture as
// decode draws them into RGBA.
func (z *textScratch) textYCC(d *Decoder, cols, rows, w, h int, nearest bool) {
	for c := range 3 {
		d.yccBuf[c] = grow(d.yccBuf[c], w*h)
	}
	cw, ch := cols*4, rows*8
	xs := make([]int, w)
	for x := range w {
		xs[x] = x * cw / w
		if nearest {
			xs[x] = (2*x + 1) * cw / (2 * w)
		}
	}
	for b := range z.rows {
		z.rows[b] = grow(z.rows[b], cw)
	}
	yp, cbp, crp := d.yccBuf[0], d.yccBuf[1], d.yccBuf[2]
	runParallel(textBands, true, func(b int) {
		lo, hi := band(b, textBands, h)
		row, last := z.rows[b], -1
		for y := lo; y < hi; y++ {
			sy := y * ch / h
			if nearest {
				sy = (2*y + 1) * ch / (2 * h)
			}
			if sy == last {
				copy(yp[y*w:(y+1)*w], yp[(y-1)*w:y*w])
				copy(cbp[y*w:(y+1)*w], cbp[(y-1)*w:y*w])
				copy(crp[y*w:(y+1)*w], crp[(y-1)*w:y*w])
				continue
			}
			// The cells' pixels of this row as Y | Cb<<8 | Cr<<16 words.
			cy, py := sy/8, sy%8
			glyphs, two := z.glyphs[cy*cols:(cy+1)*cols], z.ycw[cy*cols:(cy+1)*cols]
			for cx, g := range glyphs {
				nib := textPatterns[g] >> (28 - 4*py) & 15
				c := &two[cx]
				o := row[4*cx : 4*cx+4 : 4*cx+4]
				o[0], o[1], o[2], o[3] = c[nib>>3], c[nib>>2&1], c[nib>>1&1], c[nib&1]
			}
			last = sy
			ry, rb, rr := yp[y*w:(y+1)*w], cbp[y*w:(y+1)*w], crp[y*w:(y+1)*w]
			for x, sx := range xs {
				v := row[sx]
				ry[x], rb[x], rr[x] = byte(v), byte(v>>8), byte(v>>16)
			}
		}
	})
	d.setYCC(yp, cbp, crp, w, w, w, h)
}

// PictureNative is Picture handed over as DecodeNative hands a picture
// over: the planes when converting them gives Picture's RGBA (the RGB
// stages' last pass skipped), else the RGBA. The planes are the decoder's
// own (a video's reference among them), valid until its next Decode.
func (d *Decoder) PictureNative() (image.Image, error) {
	d.yccWanted, d.yccReady = true, false
	im, err := d.Picture()
	d.yccWanted = false
	if err != nil {
		return nil, err
	}
	if d.yccReady {
		return &d.ycc, nil
	}
	return im, nil
}
