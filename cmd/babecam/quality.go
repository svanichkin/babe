package main

import (
	"image"
	"math"
)

// lumaOf is the luma (BT.601, as image/color's RGBToYCbCr) of an RGBA
// picture, into dst.
func lumaOf(im *image.RGBA, dst []byte) []byte {
	w, h := im.Rect.Dx(), im.Rect.Dy()
	if cap(dst) < w*h {
		dst = make([]byte, w*h)
	}
	dst = dst[:w*h]
	for y := 0; y < h; y++ {
		p := im.Pix[y*im.Stride:]
		for x := 0; x < w; x++ {
			r, g, b := int32(p[4*x]), int32(p[4*x+1]), int32(p[4*x+2])
			dst[y*w+x] = byte((19595*r + 38470*g + 7471*b + 1<<15) >> 16)
		}
	}
	return dst
}

// ssimMSE compares the luma planes a (the source) and b (the picture
// drawn) of w x h: SSIM over 8x8 windows every 4 pixels (the constants of
// Wang et al.: K1 0.01, K2 0.03) and the mean squared error.
func ssimMSE(a, b []byte, w, h int) (ssim, mse float64) {
	const c1, c2 = (0.01 * 255) * (0.01 * 255), (0.03 * 255) * (0.03 * 255)
	var se int64
	for i := range a[:w*h] {
		d := int64(a[i]) - int64(b[i])
		se += d * d
	}
	mse = float64(se) / float64(w*h)
	var sum float64
	n := 0
	for y := 0; y+8 <= h; y += 4 {
		for x := 0; x+8 <= w; x += 4 {
			var sa, sb, saa, sbb, sab int64
			for j := 0; j < 8; j++ {
				ra, rb := a[(y+j)*w+x:], b[(y+j)*w+x:]
				for i := 0; i < 8; i++ {
					va, vb := int64(ra[i]), int64(rb[i])
					sa, sb = sa+va, sb+vb
					saa, sbb, sab = saa+va*va, sbb+vb*vb, sab+va*vb
				}
			}
			ma, mb := float64(sa)/64, float64(sb)/64
			va := float64(saa)/64 - ma*ma
			vb := float64(sbb)/64 - mb*mb
			cov := float64(sab)/64 - ma*mb
			sum += (2*ma*mb + c1) * (2*cov + c2) / ((ma*ma + mb*mb + c1) * (va + vb + c2))
			n++
		}
	}
	if n == 0 {
		return 1, mse
	}
	return sum / float64(n), mse
}

// psnrOf is the PSNR of a mean squared error (lossless: 99).
func psnrOf(mse float64) float64 {
	if mse <= 0 {
		return 99
	}
	return 10 * math.Log10(255*255/mse)
}
