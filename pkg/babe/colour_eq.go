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

// eqSource reports whether img is a picture the equal luma may code: RGB
// in (not a camera's YCbCr).
func eqSource(img image.Image) bool {
	switch img.(type) {
	case *image.YCbCr, *image.Gray, *image.Gray16:
		return false
	}
	return img != nil
}

// detLuma is the luma plane p as the detectors (screen, text, cells,
// curves) read it: the equal luma of a picture (also when it is coded on
// Y, Cb, Cr: on photographs fewer cells are taken for text, Kodak and
// GB82 q0 -6 to -7% bytes).
func (e *Encoder) detLuma(p []byte) []byte {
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
