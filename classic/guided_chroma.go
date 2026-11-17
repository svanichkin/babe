package classic

import (
	"math"
	"math/bits"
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
// The hybrid's classic cells are not leaves: their chroma is kept as decoded,
// and counted as 8x8 leaves they lifted the side of a fine tree over the low
// end (q98 of the blend: -0.9 to -1.3 dB on Kodak), so the side is of the
// tree's own leaves over the area they cover.
var bsm4GuideSideLo, bsm4GuideSideHi = 3.0, 14.0

// guideSplit reports whether the error-split luma ch gets guided chroma.
func guideSplit(ch *bsm3Channel) bool {
	cells := 0
	for _, m := range ch.cells {
		cells += bits.OnesCount64(m)
	}
	leaves := len(ch.blocks) - cells
	area := ch.w*ch.h - cells*bsm4HybridSide*bsm4HybridSide
	if cells > 0 && area < ch.w*ch.h/8 {
		// Nearly all classic cells, whose chroma stays as decoded: the
		// filter would be undone.
		return false
	}
	if leaves <= 0 {
		return true
	}
	side := math.Sqrt(float64(max(area, leaves)) / float64(leaves))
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
	out := d.guidedChromaOut(pix, stride, w, h)
	if out == nil {
		return
	}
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

// guidedChromaOut computes the filtered chroma of pix without writing it
// back: row y's Cb at 2yw and Cr at 2yw+w of the result (nil when off).
func (d *Decoder) guidedChromaOut(pix []byte, stride, w, h int) []byte {
	if guidedChromaOff {
		return nil
	}
	n := w * h
	d.guidedOut = grow(d.guidedOut, 2*n)
	out := d.guidedOut
	bands := (h + guidedChromaBand - 1) / guidedChromaBand
	runParallel(bands, d.Parallel && n >= 1<<16, func(i int) {
		y0 := i * guidedChromaBand
		guidedChromaRows(pix, stride, w, h, y0, min(h, y0+guidedChromaBand), out)
	})
	return out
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
// sums of Y, Y², Cb, Cr, Y·Cb and Y·Cr are exact integers. Every buffer holds
// one plane per value (w entries each), so the per-pixel kernels
// (guidedFitRow, guidedApplyRow) run on contiguous arrays.
func guidedChromaRows(pix []byte, stride, w, h, y0, y1 int, out []byte) {
	r := guidedChromaRadius
	// Output rows average a and b over [a0, a1); those need windows over
	// source rows [e0, e1).
	a0, a1 := max(0, y0-r), min(h, y1+r)
	e0, e1 := max(0, a0-r), min(h, a1+r)
	er, ar := e1-e0, a1-a0
	sc := guidedPool.Get().(*guidedScratch)
	defer guidedPool.Put(sc)
	sc.i = grow(sc.i, w*(6*er+12)+6*(w+2*r))
	sc.f = grow(sc.f, w*(4*ar+10)+2*r) // invCols, ab, line, facc, zero4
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
	// Stage 1: horizontal window sums of the six moments per source row
	// (six planes a row): the moments of the row, padded with r zeros on
	// each side, summed over 2r+1 neighbours.
	hs := takeI(6 * er * w)
	mom := takeI(6 * (w + 2*r))
	clear(mom)
	for y := e0; y < e1; y++ {
		guidedMomentsRow(pix[y*stride:y*stride+w*4], mom, w, r)
		d := hs[(y-e0)*6*w : (y-e0+1)*6*w]
		for k := 0; k < 6; k++ {
			boxSumI32(mom[k*(w+2*r):(k+1)*(w+2*r)], d[k*w:(k+1)*w], w, r)
		}
	}
	// Stage 2: running vertical sums give the window means; per window fit
	// chroma = a·Y + b.
	acc := takeI(6 * w)
	invCols := takeF(w)
	for x := range invCols {
		invCols[x] = 1 / float32(min(w-1, x+r)-max(0, x-r)+1)
	}
	ab := takeF(4 * ar * w) // a, b for Cb, then for Cr: four planes a row
	zero6 := takeI(6 * w)   // stays zero: the row added or removed outside the image
	clear(zero6)
	for y := a0; y < a1; y++ {
		// The rows entering and leaving the vertical window (none: zero).
		add, sub := zero6, zero6
		if y == a0 {
			clear(acc)
			for yy := max(0, y-r); yy <= min(h-1, y+r); yy++ {
				for k, v := range hs[(yy-e0)*6*w : (yy-e0+1)*6*w] {
					acc[k] += v
				}
			}
		} else {
			if yy := y + r; yy < h {
				add = hs[(yy-e0)*6*w : (yy-e0+1)*6*w]
			}
			if yy := y - r - 1; yy >= 0 {
				sub = hs[(yy-e0)*6*w : (yy-e0+1)*6*w]
			}
		}
		invRows := 1 / float32(min(h-1, y+r)-max(0, y-r)+1)
		guidedFitRow(acc, add, sub, invCols, invRows, ab[(y-a0)*4*w:(y-a0+1)*4*w], w)
	}
	// Stage 3: horizontal sums of the four model values in place (each the
	// sum of its 2r+1 neighbours, left to right, zeros past the edges), then
	// running vertical sums; average and apply to each output pixel.
	line := takeF(w + 2*r)
	clear(line)
	for y := a0; y < a1; y++ {
		for k := 0; k < 4; k++ {
			row := ab[((y-a0)*4+k)*w : ((y-a0)*4+k+1)*w]
			copy(line[r:], row)
			boxSumF32(line, row, w, r)
		}
	}
	facc := takeF(4 * w)
	zero4 := takeF(4 * w) // stays zero
	clear(zero4)
	for y := y0; y < y1; y++ {
		// The model rows entering and leaving the window: added, then
		// removed, in that order, as two passes over the row would (adding
		// or removing zero leaves the sums as they are).
		add, sub := zero4, zero4
		if y == y0 {
			clear(facc)
			for yy := max(0, y-r); yy <= min(h-1, y+r); yy++ {
				for k, v := range ab[(yy-a0)*4*w : (yy-a0+1)*4*w] {
					facc[k] += v
				}
			}
		} else {
			if yy := y + r; yy < h {
				add = ab[(yy-a0)*4*w : (yy-a0+1)*4*w]
			}
			if yy := y - r - 1; yy >= 0 {
				sub = ab[(yy-a0)*4*w : (yy-a0+1)*4*w]
			}
		}
		invRows := 1 / float32(min(h-1, y+r)-max(0, y-r)+1)
		guidedApplyRow(facc, add, sub, invCols, invRows, pix[y*stride:y*stride+w*4], out[2*y*w:2*y*w+w], out[2*y*w+w:2*y*w+2*w], w)
	}
}

// guidedFitRow updates the six vertical window sums acc (planes of w) by the
// rows add and sub, and writes the window models of the row into ab: a and b
// for Cb, then for Cr (planes of w). Every product is rounded before it is
// added (mul32: the compiler fuses x - y*z on arm64 even through float32
// conversions), as in the assembly versions, so all platforms agree.
// The Go version does pixels from x0 on.
func guidedFitRowGo(acc, add, sub []int32, invCols []float32, invRows float32, ab []float32, w, x0 int) {
	acc, add, sub, ab = acc[:6*w], add[:6*w], sub[:6*w], ab[:4*w]
	invCols = invCols[:w]
	for x := x0; x < w; x++ {
		for k := 0; k < 6; k++ {
			acc[k*w+x] += add[k*w+x] - sub[k*w+x]
		}
		inv := invCols[x] * invRows
		mI, mII := mul32(float32(acc[x]), inv), mul32(float32(acc[w+x]), inv)
		iv := 1 / (mII - mul32(mI, mI) + guidedChromaEps)
		mP, mIP := mul32(float32(acc[2*w+x]), inv), mul32(float32(acc[4*w+x]), inv)
		a := (mIP - mul32(mI, mP)) * iv
		ab[x], ab[w+x] = a, mP-mul32(a, mI)
		mP, mIP = mul32(float32(acc[3*w+x]), inv), mul32(float32(acc[5*w+x]), inv)
		a = (mIP - mul32(mI, mP)) * iv
		ab[2*w+x], ab[3*w+x] = a, mP-mul32(a, mI)
	}
}

// guidedApplyRow updates the four vertical model sums facc (planes of w) by
// the rows add, then sub, and writes each pixel's chroma, the averaged model
// applied to its luma (pix: four bytes a pixel, luma first), into cb and cr.
// The Go version does pixels from x0 on.
func guidedApplyRowGo(facc, add, sub, invCols []float32, invRows float32, pix, cb, cr []byte, w, x0 int) {
	facc, add, sub = facc[:4*w], add[:4*w], sub[:4*w]
	invCols, pix, cb, cr = invCols[:w], pix[:4*w], cb[:w], cr[:w]
	for x := x0; x < w; x++ {
		for k := 0; k < 4; k++ {
			m := facc[k*w+x] + add[k*w+x]
			facc[k*w+x] = m - sub[k*w+x]
		}
		inv := invCols[x] * invRows
		v := float32(pix[x*4])
		q := float32(float32(facc[x]*inv)*v) + float32(facc[w+x]*inv) + 0.5
		cb[x] = byte(max(0, min(255, int(q))))
		q = float32(float32(facc[2*w+x]*inv)*v) + float32(facc[3*w+x]*inv) + 0.5
		cr[x] = byte(max(0, min(255, int(q))))
	}
}

// mul32 is x·y rounded to float32: as a call it cannot be fused into a
// multiply-add.
//
//go:noinline
func mul32(x, y float32) float32 { return x * y }

// guidedMomentsRow writes the six moments of the row's pixels (four bytes
// each: luma, Cb, Cr) into mom, six planes of w+2r with the values at r..r+w
// (the pads stay as they are: zero).
func guidedMomentsRowGo(pix []byte, mom []int32, w, r, x0 int) {
	n := w + 2*r
	for x := x0; x < w; x++ {
		v, cb, cr := int32(pix[x*4]), int32(pix[x*4+1]), int32(pix[x*4+2])
		i := r + x
		mom[i], mom[n+i], mom[2*n+i] = v, v*v, cb
		mom[3*n+i], mom[4*n+i], mom[5*n+i] = cr, v*cb, v*cr
	}
}

// boxSumI32 writes into dst[x] the sum of src[x..x+2r] for x < w.
func boxSumI32Go(src, dst []int32, w, r, x0 int) {
	for x := x0; x < w; x++ {
		var s int32
		for _, v := range src[x : x+2*r+1] {
			s += v
		}
		dst[x] = s
	}
}

// boxSumF32 writes into dst[x] the sum of src[x..x+2r], added left to right,
// for x < w.
func boxSumF32Go(src, dst []float32, w, r, x0 int) {
	for x := x0; x < w; x++ {
		s := src[x]
		for _, v := range src[x+1 : x+2*r+1] {
			s += v
		}
		dst[x] = s
	}
}

// keepCellChroma puts the decoded chroma (cb, cr) of the classic cells back
// into out, the guided filter's (Cb at 2yw, Cr at 2yw+w of row y): their
// chroma is coded per pixel, so the filter, which suits the tree's blocks
// of one chroma value, only blurs it (hybrid q90: -0.8 to -2.5 dB).
// keepCells copies the pixels of the classic cells from src into the w x h
// plane dst.
func keepCells(dst, src []byte, cells []uint64, w, h int) {
	tilesX := (w + bsm3Tile - 1) / bsm3Tile
	const n = bsm3Tile / bsm4HybridSide
	for t, m := range cells {
		tx, ty := (t%tilesX)*bsm3Tile, (t/tilesX)*bsm3Tile
		for ; m != 0; m &= m - 1 {
			c := bits.TrailingZeros64(m)
			x, y := tx+(c%n)*bsm4HybridSide, ty+(c/n)*bsm4HybridSide
			x1, y1 := min(w, x+bsm4HybridSide), min(h, y+bsm4HybridSide)
			for yy := y; yy < y1; yy++ {
				copy(dst[yy*w+x:yy*w+x1], src[yy*w+x:yy*w+x1])
			}
		}
	}
}

func keepCellChroma(out, cb, cr []byte, cells []uint64, w, h int) {
	tilesX := (w + bsm3Tile - 1) / bsm3Tile
	const n = bsm3Tile / bsm4HybridSide
	for t, m := range cells {
		tx, ty := (t%tilesX)*bsm3Tile, (t/tilesX)*bsm3Tile
		for ; m != 0; m &= m - 1 {
			c := bits.TrailingZeros64(m)
			x, y := tx+(c%n)*bsm4HybridSide, ty+(c/n)*bsm4HybridSide
			x1, y1 := min(w, x+bsm4HybridSide), min(h, y+bsm4HybridSide)
			for yy := y; yy < y1; yy++ {
				copy(out[2*yy*w+x:2*yy*w+x1], cb[yy*w+x:yy*w+x1])
				copy(out[2*yy*w+w+x:2*yy*w+w+x1], cr[yy*w+x:yy*w+x1])
			}
		}
	}
}
