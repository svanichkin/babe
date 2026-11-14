package classic

import (
	"math"
	"sync"
)

// Luma-guided chroma. With 8x8 macroblocks a chroma block is usually a single
// colour, so where a luma edge crosses a block the colour of one side bleeds
// into the other: a dark glyph gets the sky's hue, a light one the hill's.
// A guided filter (He, Sun and Tang) models chroma as a·Y + b in every
// (2r+1)^2 window and averages the overlapping models, so colour edges follow
// the decoded luma edges. Flat luma areas receive the window's mean colour.

// Tuned on rate against RGB and chroma PSNR at qualities 0-20.
var (
	guidedChromaRadius         = 3
	guidedChromaEps    float32 = 10    // squared luma units; damps a in flat areas
	guidedChromaOff            = false // tests only
)

const guidedChromaBand = 64 // output rows per independent band

// The luma-guided filter helps BSM4 chroma only in the middle of the
// quality scale (4.jpg, 3.jpg, 1.jpg: +0.2 to +0.7 dB chroma PSNR at q8-q55).
// Coarse images gain under 0.1 dB, and fine ones lose (-3 to -8 dB at
// q80-q90): their chroma leaves are as small as the luma's, which the
// filter's 7x7 windows blur across. The decoder tells by the mean leaf side
// (√(area/leaves)), filtering from bsm4GuideSideLo to below bsm4GuideSideHi.
var bsm4GuideSideLo, bsm4GuideSideHi = 3.0, 14.0

// guideSplit reports whether the error-split luma ch gets guided chroma.
func guideSplit(ch *bsm3Channel) bool {
	if len(ch.blocks) == 0 {
		return true
	}
	side := math.Sqrt(float64(ch.w*ch.h) / float64(len(ch.blocks)))
	return side >= bsm4GuideSideLo && side < bsm4GuideSideHi
}

// SetGuidedChroma turns the luma-guided chroma filter on or off
// (temporary, for measurements).
func SetGuidedChroma(on bool) { guidedChromaOff = !on }

// guidedChroma filters channels 1 and 2 of pix (Y, Cb, Cr per pixel) in place.
// Bands only read pix and write out, so they run independently, and the
// result does not depend on the number of workers.
//
// Every pixel's chroma may change, including those of 4x4 luma glyphs, whose
// luma -smooth otherwise preserves: colour edges at detailed luma edges are
// exactly where single-colour chroma blocks bleed.
func (d *Decoder) guidedChroma(pix []byte, stride, w, h int) {
	if guidedChromaOff {
		return
	}
	n := w * h
	d.guidedOut = grow(d.guidedOut, 2*n)
	out := d.guidedOut
	bands := (h + guidedChromaBand - 1) / guidedChromaBand
	runParallel(bands, d.Parallel && n >= 1<<16, func(i int) {
		y0 := i * guidedChromaBand
		guidedChromaRows(pix, stride, w, h, y0, min(h, y0+guidedChromaBand), out)
	})
	parallelRows(d.Parallel, w, h, func(y0, y1 int) {
		for y := y0; y < y1; y++ {
			row := pix[y*stride:]
			cb, cr := out[2*y*w:2*y*w+w], out[2*y*w+w:2*y*w+2*w]
			for x := 0; x < w; x++ {
				row[x*4+1], row[x*4+2] = cb[x], cr[x]
			}
		}
	})
}

type guidedScratch struct {
	i []int32
	f []float32
}

var guidedPool = sync.Pool{New: func() any { return &guidedScratch{} }}

// guidedChromaRows writes filtered Cb and Cr of rows [y0, y1) into out: row y
// holds Cb at 2yw and Cr at 2yw+w. Windows are clipped to the image and
// averaged over the pixels they contain. Box sums are separable: horizontal
// sliding sums per row, then running vertical sums per column. The window
// sums of Y, Y², Cb, Cr, Y·Cb and Y·Cr are exact integers.
func guidedChromaRows(pix []byte, stride, w, h, y0, y1 int, out []byte) {
	r := guidedChromaRadius
	// Output rows average a and b over [a0, a1); those need windows over
	// source rows [e0, e1).
	a0, a1 := max(0, y0-r), min(h, y1+r)
	e0, e1 := max(0, a0-r), min(h, a1+r)
	er, ar := e1-e0, a1-a0
	sc := guidedPool.Get().(*guidedScratch)
	defer guidedPool.Put(sc)
	sc.i = grow(sc.i, w*(6*er+6))
	sc.f = grow(sc.f, w*(8*ar+4+1))
	ibuf, fbuf := sc.i, sc.f
	takeI := func(n int) []int32 {
		s := ibuf[:n]
		ibuf = ibuf[n:]
		return s
	}
	takeF := func(n int) []float32 {
		s := fbuf[:n]
		fbuf = fbuf[n:]
		return s
	}
	// Stage 1: horizontal window sums of the six moments per source row.
	hs := takeI(6 * er * w) // row-major, six interleaved values per pixel
	for y := e0; y < e1; y++ {
		row := pix[y*stride : y*stride+w*4]
		dst := hs[(y-e0)*6*w : (y-e0+1)*6*w]
		var s0, s1, s2, s3, s4, s5 int32
		for j := 0; j < min(r, w); j++ {
			v, cb, cr := int32(row[j*4]), int32(row[j*4+1]), int32(row[j*4+2])
			s0, s1, s2, s3, s4, s5 = s0+v, s1+v*v, s2+cb, s3+cr, s4+v*cb, s5+v*cr
		}
		for x := 0; x < w; x++ {
			if j := x + r; j < w {
				v, cb, cr := int32(row[j*4]), int32(row[j*4+1]), int32(row[j*4+2])
				s0, s1, s2, s3, s4, s5 = s0+v, s1+v*v, s2+cb, s3+cr, s4+v*cb, s5+v*cr
			}
			if j := x - r - 1; j >= 0 {
				v, cb, cr := int32(row[j*4]), int32(row[j*4+1]), int32(row[j*4+2])
				s0, s1, s2, s3, s4, s5 = s0-v, s1-v*v, s2-cb, s3-cr, s4-v*cb, s5-v*cr
			}
			o := x * 6
			dst[o], dst[o+1], dst[o+2], dst[o+3], dst[o+4], dst[o+5] = s0, s1, s2, s3, s4, s5
		}
	}
	// Stage 2: running vertical sums give the window means; per window fit
	// chroma = a·Y + b. Explicit float32 conversions keep results identical
	// on every platform.
	acc := takeI(6 * w)
	invCols := takeF(w)
	for x := range invCols {
		invCols[x] = 1 / float32(min(w-1, x+r)-max(0, x-r)+1)
	}
	ab := takeF(4 * ar * w) // a, b for Cb, then for Cr, interleaved per pixel
	for y := a0; y < a1; y++ {
		if y == a0 {
			clear(acc)
			for yy := max(0, y-r); yy <= min(h-1, y+r); yy++ {
				for k, v := range hs[(yy-e0)*6*w : (yy-e0+1)*6*w] {
					acc[k] += v
				}
			}
		} else {
			if yy := y + r; yy < h {
				for k, v := range hs[(yy-e0)*6*w : (yy-e0+1)*6*w] {
					acc[k] += v
				}
			}
			if yy := y - r - 1; yy >= 0 {
				for k, v := range hs[(yy-e0)*6*w : (yy-e0+1)*6*w] {
					acc[k] -= v
				}
			}
		}
		invRows := 1 / float32(min(h-1, y+r)-max(0, y-r)+1)
		dst := ab[(y-a0)*4*w : (y-a0+1)*4*w]
		for x := 0; x < w; x++ {
			inv := invCols[x] * invRows
			m := acc[x*6 : x*6+6]
			mI, mII := float32(m[0])*inv, float32(m[1])*inv
			vr := mII - float32(mI*mI) + guidedChromaEps
			mP, mIP := float32(m[2])*inv, float32(m[4])*inv
			a := (mIP - float32(mI*mP)) / vr
			dst[x*4], dst[x*4+1] = a, mP-float32(a*mI)
			mP, mIP = float32(m[3])*inv, float32(m[5])*inv
			a = (mIP - float32(mI*mP)) / vr
			dst[x*4+2], dst[x*4+3] = a, mP-float32(a*mI)
		}
	}
	// Stage 3: horizontal sums of the four model values in place, then
	// running vertical sums; average and apply to each output pixel.
	line := takeF(4 * w)
	for y := a0; y < a1; y++ {
		row := ab[(y-a0)*4*w : (y-a0+1)*4*w]
		copy(line, row)
		var s0, s1, s2, s3 float32
		for j := 0; j < min(r, w); j++ {
			s0, s1, s2, s3 = s0+line[j*4], s1+line[j*4+1], s2+line[j*4+2], s3+line[j*4+3]
		}
		for x := 0; x < w; x++ {
			if j := x + r; j < w {
				s0, s1, s2, s3 = s0+line[j*4], s1+line[j*4+1], s2+line[j*4+2], s3+line[j*4+3]
			}
			if j := x - r - 1; j >= 0 {
				s0, s1, s2, s3 = s0-line[j*4], s1-line[j*4+1], s2-line[j*4+2], s3-line[j*4+3]
			}
			row[x*4], row[x*4+1], row[x*4+2], row[x*4+3] = s0, s1, s2, s3
		}
	}
	facc := takeF(4 * w)
	for y := y0; y < y1; y++ {
		if y == y0 {
			clear(facc)
			for yy := max(0, y-r); yy <= min(h-1, y+r); yy++ {
				for k, v := range ab[(yy-a0)*4*w : (yy-a0+1)*4*w] {
					facc[k] += v
				}
			}
		} else {
			if yy := y + r; yy < h {
				for k, v := range ab[(yy-a0)*4*w : (yy-a0+1)*4*w] {
					facc[k] += v
				}
			}
			if yy := y - r - 1; yy >= 0 {
				for k, v := range ab[(yy-a0)*4*w : (yy-a0+1)*4*w] {
					facc[k] -= v
				}
			}
		}
		invRows := 1 / float32(min(h-1, y+r)-max(0, y-r)+1)
		row := pix[y*stride:]
		cb, cr := out[2*y*w:2*y*w+w], out[2*y*w+w:2*y*w+2*w]
		for x := 0; x < w; x++ {
			inv := invCols[x] * invRows
			v := float32(row[x*4])
			m := facc[x*4 : x*4+4]
			q := float32(float32(m[0]*inv)*v) + float32(m[1]*inv) + 0.5
			cb[x] = byte(max(0, min(255, int(q))))
			q = float32(float32(m[2]*inv)*v) + float32(m[3]*inv) + 0.5
			cr[x] = byte(max(0, min(255, int(q))))
		}
	}
}
