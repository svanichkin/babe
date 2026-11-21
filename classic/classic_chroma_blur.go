package classic

// The classic mode's chroma blurred (Decoder.ClassicChromaBlur). The
// classic mode codes its chroma in solid blocks (8x8 and 4x4 at
// macroblocks of 8, 4x4 and 2x2 at 4): on skin and walls they show as
// coloured patches that ripple from frame to frame. A box blur of radius 2
// (boxBlurPlane: NEON, SSE2) takes their steps out: on camera frames the
// chroma's PSNR +2.0-2.6 dB at 3-9.5 KB, on Kodak +0.9-1.5 dB, the luma
// untouched. Drawing the solid blocks as Coons patches between junctions
// (as -smooth's leaves) gave about as much at three times the cost; radii
// 1, 3 and 4 less. Classic video keeps its chroma as decoded: its frames
// are references, and its atlases hold unrelated tiles side by side.

// classicChromaBlurDefault is the radius when Decoder.ClassicChromaBlur is 0.
const classicChromaBlurDefault = 2

// classicChromaBlur blurs the chroma (Cb, Cr in pix's slots 1 and 2, w x h)
// by a (2r+1)^2 box.
func (d *Decoder) classicChromaBlur(pix []byte, stride, w, h, r int, hasCb, hasCr bool) {
	if !hasCb && !hasCr {
		return
	}
	d.cblurPlanes[0] = grow(d.cblurPlanes[0], w*h)
	d.cblurPlanes[1] = grow(d.cblurPlanes[1], w*h)
	cb, cr := d.cblurPlanes[0], d.cblurPlanes[1]
	parallelRows(d.Parallel, w, h, func(y0, y1 int) {
		for y := y0; y < y1; y++ {
			row := pix[y*stride : y*stride+4*w]
			b, c := cb[y*w:(y+1)*w], cr[y*w:(y+1)*w]
			for x := range b {
				b[x], c[x] = row[4*x+1], row[4*x+2]
			}
		}
	})
	runParallel(2, d.Parallel, func(k int) {
		if (k == 0 && hasCb) || (k == 1 && hasCr) {
			boxBlurPlane(d.cblurPlanes[k], w, h, r, false)
		}
	})
	parallelRows(d.Parallel, w, h, func(y0, y1 int) {
		for y := y0; y < y1; y++ {
			row := pix[y*stride : y*stride+4*w]
			b, c := cb[y*w:(y+1)*w], cr[y*w:(y+1)*w]
			switch {
			case hasCb && hasCr:
				for x := range b {
					row[4*x+1], row[4*x+2] = b[x], c[x]
				}
			case hasCb:
				for x := range b {
					row[4*x+1] = b[x]
				}
			default:
				for x := range c {
					row[4*x+2] = c[x]
				}
			}
		}
	})
}
