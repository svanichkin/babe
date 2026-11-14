package classic

// Deblocking of 4x4 macroblocks. The -smooth corner and glyph smoothing need
// 8x8 macroblocks, so at qualities with 4x4 macroblocks flat areas show the
// block grid. A 4x4 cell is flat when its values span at most
// deblock4Contrast: a solid block, or a low-contrast pattern that stands for
// a shallow gradient. Its rounded mean sits at its centre, and its pixels are
// shifted by the bilinear interpolation between neighbouring centres minus
// that mean, keeping any pattern inside the cell. Only flat neighbours whose
// means differ by at most deblock4Threshold take part; higher-contrast
// patterns and larger steps are left as decoded.

// Chosen by eye on q21-50 images; on the samples they cost about 0.18 dB
// PSNR and 0.002 SSIM, since block means are accurate and only their grid
// is removed.
var (
	deblock4Threshold = 10    // largest smoothed step between cell means
	deblock4Contrast  = 30    // largest value range inside a flat cell
	deblock4Off       = false // tests only
)

// deblock4 smooths channel c (0-2) of pix, a w x h image of Y, Cb, Cr pixels.
// vals and flat are scratch of at least (w/4+2)*(h/4+2): the cell grid with
// a one-cell border that is never flat.
func deblock4(pix []byte, stride, w, h, c, threshold, contrast int, vals []byte, flat []bool, parallel bool) {
	bw, bh := w/4, h/4
	if bw == 0 || bh == 0 {
		return
	}
	gw := bw + 2
	clear(flat[:gw*(bh+2)])
	parallelRows(parallel, w, bh, func(b0, b1 int) {
		for by := b0; by < b1; by++ {
			for bx := 0; bx < bw; bx++ {
				o := by*4*stride + bx*16 + c
				lo, hi, sum := pix[o], pix[o], 0
				for y := 0; y < 4; y++ {
					row := pix[o+y*stride : o+y*stride+13]
					a, b, cc, d := row[0], row[4], row[8], row[12]
					lo, hi = min(lo, a, b, cc, d), max(hi, a, b, cc, d)
					sum += int(a) + int(b) + int(cc) + int(d)
				}
				i := (by+1)*gw + bx + 1
				vals[i], flat[i] = byte((sum+8)/16), int(hi)-int(lo) <= contrast
			}
		}
	})
	// Quadrant q of a cell: horizontal side sx = q&1 (0 left, 1 right) and
	// vertical side sy = q>>1. Its pixels lie at weights 3 (outer) and 1
	// (inner) in eighths towards the neighbours.
	parallelRows(parallel, w, bh, func(b0, b1 int) {
		for by := b0; by < b1; by++ {
			for bx := 0; bx < bw; bx++ {
				i := (by+1)*gw + bx + 1
				if !flat[i] {
					continue
				}
				v := int(vals[i])
				// Levels of the 3x3 neighbourhood; ok marks flat cells within
				// the threshold.
				var nv [9]int
				var ok [9]bool
				differs := false
				for k := 0; k < 9; k++ {
					j := i + (k/3-1)*gw + k%3 - 1
					if !flat[j] {
						continue
					}
					nv[k] = int(vals[j])
					if d := nv[k] - v; d <= threshold && d >= -threshold {
						ok[k] = true
						differs = differs || d != 0
					}
				}
				if !differs {
					continue // every usable neighbour has this level
				}
				for q := 0; q < 4; q++ {
					sx, sy := q&1*2-1, q>>1*2-1
					kh, kv, kd := 4+sx, 4+3*sy, 4+3*sy+sx
					if !ok[kh] && !ok[kv] {
						continue
					}
					// A missing neighbour is replaced so that the bilinear
					// blend degrades to the planar or linear blend of the
					// others: H or V by this level, the diagonal by H+V-v.
					H, V := v, v
					if ok[kh] {
						H = nv[kh]
					}
					if ok[kv] {
						V = nv[kv]
					}
					D := H + V - v
					if ok[kh] && ok[kv] && ok[kd] {
						D = nv[kd]
					}
					a, b, cr := H-v, V-v, D-H-V+v
					// delta(wx, wy) = round((8wx·a + 8wy·b + wx·wy·cr) / 64)
					d33 := (24*a + 24*b + 9*cr + 32) >> 6
					d13 := (8*a + 24*b + 3*cr + 32) >> 6
					d31 := (24*a + 8*b + 3*cr + 32) >> 6
					d11 := (8*a + 8*b + cr + 32) >> 6
					if d33|d13|d31|d11 == 0 {
						continue
					}
					// Outer pixel columns/rows (weight 3) are 0 and 3 of the
					// cell, inner (weight 1) are 1 and 2.
					outerX, innerX := bx*4+(q&1)*3, bx*4+1+(q&1)
					outerY, innerY := by*4+(q>>1)*3, by*4+1+(q>>1)
					add := func(x, y, delta int) {
						if delta != 0 {
							o := y*stride + x*4 + c
							pix[o] = byte(max(0, min(255, int(pix[o])+delta)))
						}
					}
					add(outerX, outerY, d33)
					add(innerX, outerY, d13)
					add(outerX, innerY, d31)
					add(innerX, innerY, d11)
				}
			}
		}
	})
}

// deblock4Image smooths every stored channel.
func (d *Decoder) deblock4Image(pix []byte, stride, w, h int, hasCb, hasCr bool) {
	if deblock4Off {
		return
	}
	n := (w/4 + 2) * (h/4 + 2)
	d.deblockVals = grow(d.deblockVals, n)
	d.deblockSolid = grow(d.deblockSolid, n)
	for c, on := range [3]bool{true, hasCb, hasCr} {
		if on {
			deblock4(pix, stride, w, h, c, deblock4Threshold, deblock4Contrast, d.deblockVals, d.deblockSolid, d.Parallel)
		}
	}
}
