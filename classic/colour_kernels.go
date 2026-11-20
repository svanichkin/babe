package classic

// planes2rgbaGo writes the planes y, cb and cr from x0 on into dst as four
// bytes a pixel: y, cb, cr, 255.
func planes2rgbaGo(y, cb, cr, dst []byte, x0 int) {
	for x := x0; x < len(y); x++ {
		p := dst[x*4 : x*4+4 : x*4+4]
		p[0], p[1], p[2], p[3] = y[x], cb[x], cr[x], 255
	}
}

// ycc2rgbaGo converts the planes y, cb and cr from x0 on into RGBA in dst.
func ycc2rgbaGo(y, cb, cr, dst []byte, x0 int) {
	for x := x0; x < len(y); x++ {
		p := dst[x*4 : x*4+4 : x*4+4]
		p[0], p[1], p[2], p[3] = ycbcrPixel(y[x], cb[x], cr[x])
	}
}

// rgba2yccGo converts the RGBA (or NRGBA) pixels of pix from x0 on into the
// planes y, cb and cr: Y = (77R + 150G + 29B + 128)>>8, Cb = (128B − 43R −
// 85G + 127)>>8 + 128, Cr = (128R − 107G − 21B + 127)>>8 + 128: rounded
// (truncated, the round trip RGB -> YCbCr -> RGB alone capped R and B at
// 43 and 42 dB, all of them 1.7 levels dark; rounded both ways 52 dB).
// Chroma rounds up from above a half (+127): the SIMD kernels' 16-bit
// sums must not reach 65536.
func rgba2yccGo(pix, y, cb, cr []byte, x0 int) {
	for x := x0; x < len(y); x++ {
		p := pix[x*4 : x*4+3 : x*4+3]
		r, g, b := int32(p[0]), int32(p[1]), int32(p[2])
		y[x] = uint8((77*r + 150*g + 29*b + 128) >> 8)
		cb[x] = uint8(((128*b - 43*r - 85*g + 127) >> 8) + 128)
		cr[x] = uint8(((128*r - 107*g - 21*b + 127) >> 8) + 128)
	}
}

// dup2Go fills a and b from x0 on with every byte of sa and sb twice:
// a[x] = sa[x/2], b[x] = sb[x/2] (horizontal 2:1 chroma upsampling).
func dup2Go(a, b, sa, sb []byte, x0 int) {
	for x := x0; x < len(a); x++ {
		a[x], b[x] = sa[x>>1], sb[x>>1]
	}
}
