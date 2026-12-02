package babe

import "image"

// Equal luma: split's pictures are coded on Y = (R + G + B)/3, Co =
// (R - B)/2 + 128 and Cg = (2G - R - B)/4 + 128 instead of Y, Cb, Cr. The
// error of each of R, G and B counts the same there (Kodak and GB82 at the
// same RGB PSNR: q0 -9.5%, q20 -5 to -7%, q50 -3 to -6%, q70 -3 to -4%,
// q90 -0.5 to -1% bytes); video (the camera's YCbCr) keeps Y, Cb, Cr. One
// byte after the palettes tells (bspSpace).

// bspSpace: the planes of a BSP1 picture.
const (
	bspSpaceYCbCr = 0
	bspSpaceEq    = 1
)

// toPlanes is RGB in the planes of space (a picture's other than Y, Cb,
// Cr: equal luma).
func toPlanes(space byte, r, g, b byte) (byte, byte, byte) { return rgbEq(r, g, b) }

// fromPlanes is toPlanes's inverse.
func fromPlanes(space byte, y, c1, c2 byte) (byte, byte, byte) { return eqRGB(y, c1, c2) }

// rgbEq is RGB's equal-luma planes in bytes.
func rgbEq(r, g, b byte) (byte, byte, byte) {
	R, G, B := int(r), int(g), int(b)
	return byte((R + G + B + 1) / 3), byte(((R - B) >> 1) + 128), byte(((2*G - R - B) >> 2) + 128)
}

// eqRGB is rgbEq's inverse in integers the SIMD kernels share: with
// c = Co - 128 and d = Cg - 128, G = Y + 4d/3 (as (85d + 32) >> 6),
// R + B = 3Y - G, R - B = 2c (R rounded, B the rest), each clamped.
func eqRGB(y, co, cg byte) (byte, byte, byte) {
	Y, c, d := int(y), int(co)-128, int(cg)-128
	g := Y + (85*d+32)>>6
	rb := 3*Y - g
	r := (rb + 2*c + 1) >> 1
	b := rb - r
	cl := func(v int) byte { return byte(max(0, min(255, v))) }
	return cl(r), cl(g), cl(b)
}

// eqRowsGo converts the equal-luma planes y, co, cg from x0 on into RGBA
// dst (alpha 255).
func eqRowsGo(y, co, cg, dst []byte, x0 int) {
	for x := x0; x < len(y); x++ {
		p := dst[4*x : 4*x+4 : 4*x+4]
		p[0], p[1], p[2] = eqRGB(y[x], co[x], cg[x])
		p[3] = 255
	}
}

// eqRows converts the planes y, co, cg of space (equal luma) into RGBA dst.
func eqRows(space byte, y, co, cg, dst []byte) { eqRowsSIMD(y, co, cg, dst) }

// eqSource reports whether img is a picture the equal luma may code (a
// colour one).
func eqSource(img image.Image) bool {
	switch img.(type) {
	case *image.Gray, *image.Gray16:
		return false
	}
	return img != nil
}

// detLuma is the luma plane p as the detectors (screen, text, cells,
// curves) read it: the equal luma of a picture (also when it is coded on
// Y, Cb, Cr: on photographs fewer cells are taken for text, Kodak and
// GB82 q0 -6 to -7% bytes).
func (e *Encoder) detLuma(p []byte) []byte {
	if e.eqInput {
		return p // the planes are equal luma already
	}
	if len(e.detY) == len(p) && len(p) > 0 && len(e.yPlane) > 0 && &p[0] == &e.yPlane[0] {
		return e.detY
	}
	return p
}

// spaceOf is the planes' space of the picture being coded (0: Y, Cb, Cr).
func (e *Encoder) spaceOf() byte {
	if e.eqLuma {
		return bspSpaceEq
	}
	return bspSpaceYCbCr
}

// eqRowPix is the RGBA (or NRGBA, opaque as coded) pixels of row y of img
// when it holds them so, else nil.
func eqRowPix(img image.Image, y, w int) []byte {
	switch m := img.(type) {
	case *image.RGBA:
		o := m.PixOffset(m.Rect.Min.X, m.Rect.Min.Y+y)
		return m.Pix[o : o+4*w]
	case *image.NRGBA:
		o := m.PixOffset(m.Rect.Min.X, m.Rect.Min.Y+y)
		return m.Pix[o : o+4*w]
	}
	return nil
}

// eqLumaOf writes img's equal luma into y (w x h).
func eqLumaOf(img image.Image, y []byte, w, h int, parallel bool) {
	if m, ok := img.(*image.YCbCr); ok {
		yccEqPlanes(m, y, nil, nil, w, h, parallel)
		return
	}
	if eqRowPix(img, 0, w) == nil {
		rgb := rgbPlanes(img, w, h)
		for i := range y {
			y[i] = byte((int(rgb[0][i]) + int(rgb[1][i]) + int(rgb[2][i]) + 1) / 3)
		}
		return
	}
	parallelRows(parallel, w, h, func(y0, y1 int) {
		for r := y0; r < y1; r++ {
			p, d := eqRowPix(img, r, w), y[r*w:r*w+w]
			for x := range d {
				q := p[4*x : 4*x+3 : 4*x+3]
				d[x] = byte((int(q[0]) + int(q[1]) + int(q[2]) + 1) / 3)
			}
		}
	})
}

// eqPlanesOf writes img's equal-luma planes into y, co, cg (w x h).
func eqPlanesOf(img image.Image, y, co, cg []byte, w, h int, parallel bool) {
	if m, ok := img.(*image.YCbCr); ok {
		yccEqPlanes(m, y, co, cg, w, h, parallel)
		return
	}
	if eqRowPix(img, 0, w) == nil {
		rgb := rgbPlanes(img, w, h)
		for i := range y {
			y[i], co[i], cg[i] = rgbEq(rgb[0][i], rgb[1][i], rgb[2][i])
		}
		return
	}
	parallelRows(parallel, w, h, func(y0, y1 int) {
		for r := y0; r < y1; r++ {
			p := eqRowPix(img, r, w)
			o := r * w
			for x := 0; x < w; x++ {
				q := p[4*x : 4*x+3 : 4*x+3]
				y[o+x], co[o+x], cg[o+x] = rgbEq(q[0], q[1], q[2])
			}
		}
	})
}

// Y, Cb, Cr and equal luma straight, without RGB (a camera's frames, JPEG
// pictures; the decoder's planes handed out as Y, Cb, Cr): linear in 1/128
// (lin3: out0 = in0 + (k0·u + k1·v + 64) >> 7, out1 and out2 = 128 + (k2·u
// + k3·v + 64) >> 7 and (k4·u + k5·v + 64) >> 7, with u and v the inputs'
// second and third less 128, each clamped).
var (
	yccToEq = [6]int16{61, 29, -113, 90, -79, -91} // Cb, Cr -> Y, Co, Cg
	eqToYcc = [6]int16{24, 65, -86, -85, 74, -107} // Co, Cg -> Y, Cb, Cr
)

// lin3Go is lin3 from x0 on.
func lin3Go(a, b, c, o0, o1, o2 []byte, k *[6]int16, x0 int) {
	cl := func(v int) byte { return byte(max(0, min(255, v))) }
	for x := x0; x < len(a); x++ {
		u, v := int(b[x])-128, int(c[x])-128
		o0[x] = cl(int(a[x]) + (int(k[0])*u+int(k[1])*v+64)>>7)
		o1[x] = cl(128 + (int(k[2])*u+int(k[3])*v+64)>>7)
		o2[x] = cl(128 + (int(k[4])*u+int(k[5])*v+64)>>7)
	}
}

// yccEqPlanes writes img's (a YCbCr picture) equal-luma planes into y, co,
// cg (w x h); y alone when co is nil.
func yccEqPlanes(img *image.YCbCr, y, co, cg []byte, w, h int, parallel bool) {
	parallelRows(parallel, w, h, func(y0, y1 int) {
		var cb, cr, t1, t2 []byte
		for r := y0; r < y1; r++ {
			yo := img.YOffset(img.Rect.Min.X, img.Rect.Min.Y+r)
			ys := img.Y[yo : yo+w]
			cb, cr = chromaRow(img, r, w, cb, cr)
			o0 := y[r*w : r*w+w]
			if co == nil {
				t1, t2 = grow(t1, w), grow(t2, w)
				lin3(ys, cb, cr, o0, t1, t2, &yccToEq)
				continue
			}
			lin3(ys, cb, cr, o0, co[r*w:r*w+w], cg[r*w:r*w+w], &yccToEq)
		}
	})
}

// chromaRow is row r of img's Cb and Cr at the luma's resolution (the
// picture's own rows when 4:4:4, else repeated into cb, cr).
func chromaRow(img *image.YCbCr, r, w int, cb, cr []byte) ([]byte, []byte) {
	co := img.COffset(img.Rect.Min.X, img.Rect.Min.Y+r)
	if img.SubsampleRatio == image.YCbCrSubsampleRatio444 {
		return img.Cb[co : co+w], img.Cr[co : co+w]
	}
	cb, cr = grow(cb, w), grow(cr, w)
	if (img.SubsampleRatio == image.YCbCrSubsampleRatio420 || img.SubsampleRatio == image.YCbCrSubsampleRatio422) && img.Rect.Min.X%2 == 0 {
		// A column of two pixels a chroma sample: the row's samples each
		// twice.
		sb, sr := img.Cb[co:], img.Cr[co:]
		for x := 0; x < w; x++ {
			cb[x], cr[x] = sb[x>>1], sr[x>>1]
		}
		return cb, cr
	}
	for x := 0; x < w; x++ {
		ci := img.COffset(img.Rect.Min.X+x, img.Rect.Min.Y+r)
		cb[x], cr[x] = img.Cb[ci], img.Cr[ci]
	}
	return cb, cr
}

// eqAsYcc is equal-luma planes y, co, cg (the chroma rows cStride apart)
// as Y, Cb, Cr (the decoder's buffers, chroma w a row).
func (d *Decoder) eqAsYcc(y, co, cg []byte, cStride, w, h int) ([]byte, []byte, []byte) {
	for k := range d.eqYcc {
		d.eqYcc[k] = grow(d.eqYcc[k], w*h)
	}
	for r := 0; r < h; r++ {
		lin3(y[r*w:r*w+w], co[r*cStride:r*cStride+w], cg[r*cStride:r*cStride+w],
			d.eqYcc[0][r*w:r*w+w], d.eqYcc[1][r*w:r*w+w], d.eqYcc[2][r*w:r*w+w], &eqToYcc)
	}
	return d.eqYcc[0], d.eqYcc[1], d.eqYcc[2]
}
