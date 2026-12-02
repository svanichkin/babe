package babe

import (
	"math"
	"runtime"
	"sync"
)

// Film grain synthesis for BSP1, after AV1. Large leaves lose the source's
// fine texture (skin, hair, fabric). The encoder measures that texture on
// the source minus its 3x3 mean, away from edges, and codes in the luma
// stream (no header change):
//
//   - at the start of every band, whether there is grain;
//   - at the start of the first band, an autoregressive model of 12
//     coefficients over the texture of the two rows above and the two
//     pixels to the left, which carries its character (fine or coarse,
//     round or stretched), its luma strength at 8 levels (a piecewise
//     linear scaling) and the strength of the Cb and Cr texture;
//   - after each tile's tree, a factor (0, 0.5, 1, 1.5) of how textured the
//     tile is against those strengths, so smooth areas get less grain.
//
// The decoder grows a 64x64 template per plane from deterministic Gaussian
// noise through the model, lays it in 32x32 blocks at pseudo-random
// offsets, scales it by the strength at each pixel's luma and the tile
// factors interpolated between tile centres, and adds it after the chroma
// alignment to large leaves, fading out toward small ones, which kept
// their detail.

// bspFilmGrain scales the synthesized grain (0: none coded).
var bspFilmGrain = 0.6

// SetFilmGrain sets the decoder's grain strength (temporary, for
// comparison from the command line).
func SetFilmGrain(v float64) { bspFilmGrain = v }

// The grain fades from full on leaves of depth bspFGFullDepth (64 pixels)
// to none at depth bspFGNoneDepth (8 pixels).
var bspFGFullDepth, bspFGNoneDepth = 6, 9

const (
	fgLevels    = 8
	fgCoeffs    = 12
	fgScaleBits = 5 // strengths in half units, 0-31
	fgCoeffBits = 6 // coefficients in 1/32, -32..31
	fgTemplate  = 64
	fgBlock     = 32
)

// fgFactors are the tile factors.
var fgFactors = [4]float64{0, 0.5, 1, 1.5}

// The grain's size follows the image's blocks, which the decoder knows (no
// bits): with a mean leaf side (the square root of the image area per leaf)
// of bspFGSideHi and more the template is stretched bspFGMaxSize times,
// with bspFGSideLo and less (about q20 and above) not at all, linearly
// between. So coarse images get coarse grain like their blocks.
var (
	bspFGMaxSize = 4.0
	bspFGSideLo  = 8.0
	bspFGSideHi  = 22.0
)

// grainSize is the stretch of the grain for the leaves of ch.
func grainSize(ch *bspChannel) float64 {
	if len(ch.blocks) == 0 {
		return 1
	}
	side := math.Sqrt(float64(ch.w*ch.h) / float64(len(ch.blocks)))
	t := max(0, min(1, (side-bspFGSideLo)/(bspFGSideHi-bspFGSideLo)))
	return 1 + (bspFGMaxSize-1)*t
}

// fgOffsets are the coefficients' neighbours (dx, dy), causal in raster
// order.
var fgOffsets = [fgCoeffs][2]int{
	{-2, -2}, {-1, -2}, {0, -2}, {1, -2}, {2, -2},
	{-2, -1}, {-1, -1}, {0, -1}, {1, -1}, {2, -1},
	{-2, 0}, {-1, 0},
}

type filmGrain struct {
	on     bool
	scale  [fgLevels]uint8
	ar     [fgCoeffs]int8
	chroma [2]uint8 // Cb and Cr strength, half units
	tiles  []uint8  // per tile: index into fgFactors
	all    bool     // on every leaf: the encoder took the noise out (Encoder.Denoise)
}

// estimateFilmGrain measures the texture of luma src against smooth, its
// 3x3 mean, and of the chroma planes csrc against csmooth (nil: none).
// With parallel the rows are measured concurrently. The sums are of
// integers, so the result does not depend on the order.
func estimateFilmGrain(src, smooth []byte, csrc, csmooth [2][]byte, w, h int, parallel bool) filmGrain {
	var fg filmGrain
	if w < 8 || h < 8 {
		return fg
	}
	// Sample about 200 thousand pixels for the strengths and every arEvery-th
	// flat one of them (in raster order), about 20 thousand, for the
	// autoregressive model.
	step := max(1, int(math.Sqrt(float64(w*h)/200000)))
	arEvery := max(1, (w/step)*(h/step)/20000)
	nRows := (h - 6 + step - 1) / step // rows 3, 3+step, ... below h-3
	parts := 1
	if parallel {
		parts = min(nRows, 4*runtime.GOMAXPROCS(0))
	}
	type part struct {
		sum, sq, cnt [fgLevels]int64
		csq          [2]int64
		flats        int
		ata          [fgCoeffs][fgCoeffs]int64
		atb          [fgCoeffs]int64
	}
	ps := make([]part, parts)
	rowsOf := func(i int) (int, int) { return 3 + i*nRows/parts*step, 3 + (i+1)*nRows/parts*step }
	// The strengths, and how many flat pixels each part has.
	runParallel(parts, parallel, func(i int) {
		p := &ps[i]
		y0, y1 := rowsOf(i)
		for y := y0; y < y1; y += step {
			up, mid, dn := smooth[(y-1)*w:y*w], smooth[y*w:(y+1)*w], smooth[(y+1)*w:(y+2)*w]
			sr := src[y*w : (y+1)*w]
			var cs, cm [2][]byte
			for c := range csrc {
				if csrc[c] != nil {
					cs[c], cm[c] = csrc[c][y*w:(y+1)*w], csmooth[c][y*w:(y+1)*w]
				}
			}
			for x := 3; x < w-3; x += step {
				if !flatAt(up, mid, dn, x) {
					continue
				}
				m := mid[x]
				r := int64(sr[x]) - int64(m)
				k := m >> 5 // of fgLevels
				p.sum[k] += r
				p.sq[k] += r * r
				p.cnt[k]++
				for c := range cs {
					if cs[c] != nil {
						d := int64(cs[c][x]) - int64(cm[c][x])
						p.csq[c] += d * d
					}
				}
				p.flats++
			}
		}
	})
	// The model from every arEvery-th flat pixel, counted from the image's
	// first.
	first := make([]int, parts)
	for i := 1; i < parts; i++ {
		first[i] = first[i-1] + ps[i-1].flats
	}
	runParallel(parts, parallel, func(i int) {
		p := &ps[i]
		n := first[i]
		y0, y1 := rowsOf(i)
		for y := y0; y < y1; y += step {
			up, mid, dn := smooth[(y-1)*w:y*w], smooth[y*w:(y+1)*w], smooth[(y+1)*w:(y+2)*w]
			for x := 3; x < w-3; x += step {
				if !flatAt(up, mid, dn, x) {
					continue
				}
				i := y*w + x
				n++
				if (n-1)%arEvery != 0 {
					continue
				}
				r := int64(src[i]) - int64(smooth[i])
				var f [fgCoeffs]int64
				for j, o := range fgOffsets {
					q := i + o[1]*w + o[0]
					f[j] = int64(src[q]) - int64(smooth[q])
				}
				for a := range f {
					p.atb[a] += f[a] * r
					for b := a; b < fgCoeffs; b++ {
						p.ata[a][b] += f[a] * f[b]
					}
				}
			}
		}
	})
	var sum, sq, cnt [fgLevels]int64
	var csq [2]int64
	var flats int
	var ata [fgCoeffs][fgCoeffs]int64
	var atb [fgCoeffs]int64
	for i := range ps {
		p := &ps[i]
		for k := range sum {
			sum[k], sq[k], cnt[k] = sum[k]+p.sum[k], sq[k]+p.sq[k], cnt[k]+p.cnt[k]
		}
		csq[0], csq[1] = csq[0]+p.csq[0], csq[1]+p.csq[1]
		flats += p.flats
		for a := range atb {
			atb[a] += p.atb[a]
			for b := a; b < fgCoeffs; b++ {
				ata[a][b] += p.ata[a][b]
			}
		}
	}
	ccnt := float64(flats)
	if ccnt < 256 {
		return fg
	}
	// Strength per level; levels with few samples take their neighbours'.
	var sd [fgLevels]float64
	var known [fgLevels]bool
	for k := range sd {
		if cnt[k] >= 32 {
			n := float64(cnt[k])
			m := float64(sum[k]) / n
			sd[k] = math.Sqrt(max(0, float64(sq[k])/n-m*m))
			known[k] = true
		}
	}
	for k := range sd {
		for d := 1; !known[k] && d < fgLevels; d++ {
			if k-d >= 0 && known[k-d] {
				sd[k] = sd[k-d]
				break
			}
			if k+d < fgLevels && known[k+d] {
				sd[k] = sd[k+d]
				break
			}
		}
	}
	lim5 := 1<<fgScaleBits - 1
	for k, v := range sd {
		fg.scale[k] = uint8(min(lim5, int(v*2+0.5)))
	}
	for p := range csq {
		fg.chroma[p] = uint8(min(lim5, int(math.Sqrt(float64(csq[p])/ccnt)*2+0.5)))
	}
	// The autoregressive model by least squares, with a small ridge.
	var a [fgCoeffs][fgCoeffs + 1]float64
	for i := range ata {
		for j := range ata {
			a[i][j] = float64(ata[min(i, j)][max(i, j)]) // the upper triangle
		}
		a[i][i] += 1e-3*float64(ata[i][i]) + 1
		a[i][fgCoeffs] = float64(atb[i])
	}
	coef := gaussSolve(a)
	// Keep the filter stable: the coefficients' magnitudes below 0.9.
	s := 0.0
	for _, c := range coef {
		s += math.Abs(c)
	}
	if s > 0.9 {
		for i := range coef {
			coef[i] *= 0.9 / s
		}
	}
	lim := 1 << (fgCoeffBits - 1)
	for i, c := range coef {
		fg.ar[i] = int8(max(-lim, min(lim-1, int(math.Round(c*float64(lim))))))
	}
	// Tile factors: each tile's texture against the levels' strengths
	// (squared, in quarter units).
	var want4 [fgLevels]int64
	for k, v := range fg.scale {
		want4[k] = int64(v) * int64(v)
	}
	tw, th := (w+bspTile-1)/bspTile, (h+bspTile-1)/bspTile
	fg.tiles = make([]uint8, tw*th)
	runParallel(th, parallel, func(ty int) {
		for tx := 0; tx < tw; tx++ {
			var got, want int64
			n := 0
			x0, x1 := max(3, tx*bspTile), min(w-3, (tx+1)*bspTile)
			for y := max(3, ty*bspTile); y < min(h-3, (ty+1)*bspTile); y++ {
				up, mid, dn := smooth[(y-1)*w:y*w], smooth[y*w:(y+1)*w], smooth[(y+1)*w:(y+2)*w]
				sr := src[y*w : (y+1)*w]
				for x := x0; x < x1; x++ {
					if !flatAt(up, mid, dn, x) {
						continue
					}
					r := int64(sr[x]) - int64(mid[x])
					got += r * r
					want += want4[mid[x]>>5]
					n++
				}
			}
			f := 2 // without measurements, as the image
			if n >= 64 && want > 0 {
				ratio := math.Sqrt(float64(got) / (float64(want) / 4))
				for i, v := range fgFactors {
					if math.Abs(ratio-v) < math.Abs(ratio-fgFactors[f]) {
						f = i
					}
				}
			}
			fg.tiles[ty*tw+tx] = uint8(f)
		}
	})
	fg.on = true
	return fg
}

// flatAt reports whether the smoothed gradient at x of the row mid (between
// up and dn) is small.
func flatAt(up, mid, dn []byte, x int) bool {
	gx := int(mid[x+1]) - int(mid[x-1])
	gy := int(dn[x]) - int(up[x])
	if gx < 0 {
		gx = -gx
	}
	if gy < 0 {
		gy = -gy
	}
	return gx+gy < 24
}

// gaussSolve solves the augmented system a by Gaussian elimination.
func gaussSolve(a [fgCoeffs][fgCoeffs + 1]float64) (x [fgCoeffs]float64) {
	n := fgCoeffs
	for c := 0; c < n; c++ {
		p := c
		for r := c + 1; r < n; r++ {
			if math.Abs(a[r][c]) > math.Abs(a[p][c]) {
				p = r
			}
		}
		a[c], a[p] = a[p], a[c]
		if math.Abs(a[c][c]) < 1e-12 {
			continue
		}
		for r := c + 1; r < n; r++ {
			f := a[r][c] / a[c][c]
			for k := c; k <= n; k++ {
				a[r][k] -= f * a[c][k]
			}
		}
	}
	for r := n - 1; r >= 0; r-- {
		s := a[r][n]
		for k := r + 1; k < n; k++ {
			s -= a[r][k] * x[k]
		}
		if math.Abs(a[r][r]) > 1e-12 {
			x[r] = s / a[r][r]
		}
	}
	return x
}

// codeFilmGrainOn codes whether there is grain, at the start of a band.
func (s *symCoder) codeFilmGrainOn(on bool) bool {
	v := uint32(0)
	if on {
		v = 1
	}
	return s.direct(v, 1) != 0
}

// codeFilmGrainParams codes fg's model at the start of the first band.
func (s *symCoder) codeFilmGrainParams(fg *filmGrain) {
	for k := range fg.scale {
		fg.scale[k] = uint8(s.direct(uint32(fg.scale[k]), fgScaleBits))
	}
	off := 1 << (fgCoeffBits - 1)
	for i := range fg.ar {
		fg.ar[i] = int8(int(s.direct(uint32(int(fg.ar[i])+off), fgCoeffBits)) - off)
	}
	for p := range fg.chroma {
		fg.chroma[p] = uint8(s.direct(uint32(fg.chroma[p]), fgScaleBits))
	}
	fg.all = s.direct(b2u(fg.all), 1) != 0
}

// codeFilmGrainTile codes the factor of the tile at (x, y) after its tree.
func (c *bspCoder) codeFilmGrainTile(x, y int) {
	ch := c.ch
	tw := (ch.w + bspTile - 1) / bspTile
	i := (y/bspTile)*tw + x/bspTile
	f := uint32(ch.fg.tiles[i])
	hi := c.sc.bit(&c.m.fgTile[0], f>>1)
	lo := c.sc.bit(&c.m.fgTile[1+hi], f&1)
	ch.fg.tiles[i] = uint8(hi<<1 | lo)
}

// fgNoise caches the Gaussian noise of the templates of seeds 0-2 (the
// planes): it depends on nothing else.
var (
	fgNoiseOnce [3]sync.Once
	fgNoise     [3][]float64
)

// fgNoiseOf is the template's Gaussian noise for seed.
func fgNoiseOf(seed uint64) []float64 {
	gen := func() []float64 {
		const pad = 3
		W, H := fgTemplate+2*pad, fgTemplate+pad
		g := make([]float64, W*H)
		rng := 0x9E3779B97F4A7C15 ^ seed*0xBF58476D1CE4E5B9
		next := func() float64 {
			rng ^= rng << 13
			rng ^= rng >> 7
			rng ^= rng << 17
			return float64(rng>>11) / (1 << 53)
		}
		for i := 0; i < len(g); i += 2 {
			// Box-Muller.
			u1, u2 := max(next(), 1e-12), next()
			r := math.Sqrt(-2 * math.Log(u1))
			g[i] = r * math.Cos(2*math.Pi*u2)
			if i+1 < len(g) {
				g[i+1] = r * math.Sin(2*math.Pi*u2)
			}
		}
		return g
	}
	if seed >= uint64(len(fgNoise)) {
		return gen()
	}
	fgNoiseOnce[seed].Do(func() { fgNoise[seed] = gen() })
	return fgNoise[seed]
}

// grainTemplate grows a unit-variance template of fg's model from noise
// seeded by seed.
func grainTemplate(fg *filmGrain, seed uint64) []float64 {
	const pad = 3
	W, H := fgTemplate+2*pad, fgTemplate+pad
	g := make([]float64, W*H)
	copy(g, fgNoiseOf(seed))
	lim := float64(int(1) << (fgCoeffBits - 1))
	for y := 2; y < H; y++ {
		for x := 2; x < W-2; x++ {
			v := g[y*W+x]
			for j, o := range fgOffsets {
				v += float64(fg.ar[j]) / lim * g[(y+o[1])*W+x+o[0]]
			}
			g[y*W+x] = v
		}
	}
	t := make([]float64, fgTemplate*fgTemplate)
	var sum, sq float64
	for y := 0; y < fgTemplate; y++ {
		for x := 0; x < fgTemplate; x++ {
			v := g[(y+pad)*W+x+pad]
			t[y*fgTemplate+x] = v
			sum += v
			sq += v * v
		}
	}
	n := float64(len(t))
	m := sum / n
	sd := math.Sqrt(max(1e-9, sq/n-m*m))
	for i := range t {
		t[i] = (t[i] - m) / sd
	}
	return t
}

// fgTemplates caches the stretched templates of the last grain model.
type fgTemplates struct {
	scale  [fgLevels]uint8
	ar     [fgCoeffs]int8
	size   float64
	planes int
	tsize  int
	tmpl   [3][]float64
	tq     [3][]int16 // tmpl in 1/64
}

// addFilmGrain adds fg's grain to pix (Y, Cb, Cr per 4 bytes, stride per
// row) on the large leaves of the luma channel ch; chroma when color.
func (d *Decoder) addFilmGrain(pix []byte, stride int, ch *bspChannel, fg *filmGrain, color bool) {
	w := ch.w
	d.addFilmGrainRows(ch, fg, color, 4, func(y int) (yr, cbr, crr []byte) {
		row := pix[y*stride : y*stride+w*4]
		return row, row[1:], row[2:]
	})
}

// addFilmGrainPlanes adds fg's grain to the planes of luma ch and chroma
// cb, cr (when color).
func (d *Decoder) addFilmGrainPlanes(ch, cb, cr *bspChannel, fg *filmGrain, color bool) {
	w := ch.w
	d.addFilmGrainRows(ch, fg, color, 1, func(y int) (yr, cbr, crr []byte) {
		yr = ch.rec[y*w : y*w+w]
		if color {
			cp, rp := cb.rec, cr.rec
			if cb.sub != 0 {
				cp, rp = cb.out, cr.out // drawn at the luma's resolution
			}
			cbr, crr = cp[y*w:y*w+w], rp[y*w:y*w+w]
		}
		return
	})
}

// addFilmGrainRows adds the grain through rows, which returns row y's
// luma, Cb and Cr, each at x·step.
func (d *Decoder) addFilmGrainRows(ch *bspChannel, fg *filmGrain, color bool, step int, rows func(y int) (yr, cbr, crr []byte)) {
	if d.NoGrain || !fg.on || bspFilmGrain <= 0 || len(fg.tiles) == 0 {
		return
	}
	w, h := ch.w, ch.h
	planes := 1
	if color {
		planes = 3
	}
	size := grainSize(ch)
	tsize := int(math.Ceil(fgTemplate * size))
	tblock := int(math.Ceil(fgBlock * size))
	c := &d.fgCache
	if c.scale != fg.scale || c.ar != fg.ar || c.size != size || c.planes < planes {
		c.scale, c.ar, c.size, c.planes, c.tsize = fg.scale, fg.ar, size, planes, tsize
		runParallel(planes, d.Parallel, func(p int) {
			c.tmpl[p] = stretchTemplate(grainTemplate(fg, uint64(p)), size, tsize)
			q := make([]int16, len(c.tmpl[p]))
			for i, v := range c.tmpl[p] {
				q[i] = int16(max(-2047, min(2047, math.Round(v*64))))
			}
			c.tq[p] = q
		})
	}
	// Integer arithmetic from here (the same pixels on every platform):
	// strengths in 1/16, weights in 1/256, templates in 1/64.
	var lut [256]int32
	for v := range lut {
		// Piecewise linear between the levels' centres.
		f := (float64(v)+0.5)*fgLevels/256 - 0.5
		k := int(math.Floor(f))
		u := f - float64(k)
		a := fg.scale[max(0, min(fgLevels-1, k))]
		b := fg.scale[max(0, min(fgLevels-1, k+1))]
		lut[v] = int32(math.Round(((1-u)*float64(a) + u*float64(b)) / 2 * bspFilmGrain * 16))
	}
	cs := [3]int32{0, int32(math.Round(float64(fg.chroma[0]) / 2 * bspFilmGrain * 16)), int32(math.Round(float64(fg.chroma[1]) / 2 * bspFilmGrain * 16))}
	tw, th := (w+bspTile-1)/bspTile, (h+bspTile-1)/bspTile
	// The weight by leaf size, per stored size (depth+1), in 1/128.
	span := float64(bspFGNoneDepth - bspFGFullDepth)
	var depthWt [256]int32
	for sz := range depthWt {
		depthWt[sz] = int32(math.Round(128 * max(0, min(1, float64(bspFGNoneDepth-(sz-1))/span))))
		if fg.all {
			depthWt[sz] = 128
		}
	}
	// Tile factors in 1/256, padded by one tile on every side (clamped).
	fw := tw + 2
	fac := make([]int32, fw*(th+2))
	for ty := -1; ty <= th; ty++ {
		for tx := -1; tx <= tw; tx++ {
			cx, cy := max(0, min(tw-1, tx)), max(0, min(th-1, ty))
			fac[(ty+1)*fw+tx+1] = int32(math.Round(fgFactors[fg.tiles[cy*tw+cx]] * 256))
		}
	}
	// Pixel column x lies between tile columns tx(x) and tx(x)+1 at u(x)
	// (in 1/256).
	txs := make([]int, w)
	us := make([]int32, w)
	for x := range txs {
		fx := (float64(x)+0.5)/bspTile - 0.5
		tx := int(math.Floor(fx))
		txs[x], us[x] = tx, int32(math.Round((fx-float64(tx))*256))
	}
	nbx := (w + tblock - 1) / tblock
	tq := c.tq
	parallelRows(d.Parallel, w, h, func(y0, y1 int) {
		offs := make([]int, nbx)
		wt := make([]int32, w)
		str := [3][]int16{make([]int16, w), make([]int16, w), make([]int16, w)}
		for y := y0; y < y1; y++ {
			by := y / tblock
			if y == y0 || y%tblock == 0 {
				for bx := range offs {
					hsh := uint32(bx)*0x9E3779B1 ^ uint32(by)*0x85EBCA77
					hsh ^= hsh >> 15
					hsh *= 0x2C1B3C6D
					hsh ^= hsh >> 12
					ox, oy := int(hsh%uint32(tsize-tblock+1)), int((hsh>>8)%uint32(tsize-tblock+1))
					offs[bx] = oy*tsize + ox
				}
			}
			fy := (float64(y)+0.5)/bspTile - 0.5
			ty := int(math.Floor(fy))
			v := int32(math.Round((fy - float64(ty)) * 256))
			f0 := fac[(ty+1)*fw : (ty+2)*fw]
			f1 := fac[(ty+2)*fw : (ty+3)*fw]
			yr, cbr, crr := rows(y)
			plane := [3][]byte{yr, cbr, crr}
			sizes := ch.size[y*w : y*w+w]
			// The row's weights (1/256).
			any := false
			for x := 0; x < w; {
				// A run of columns between the same two tile centres: the
				// factor is linear in u there.
				tx := txs[x]
				a := (256-v)*f0[tx+1] + v*f1[tx+1]
				b := (256-v)*f0[tx+2] + v*f1[tx+2]
				end := min(w, (tx+1)*bspTile+bspTile/2)
				for ; x < end; x++ {
					dw := depthWt[sizes[x]]
					u := us[x]
					f := ((256-u)*a + u*b + 1<<15) >> 16
					wt[x] = (dw*f + 64) >> 7
					any = any || wt[x] != 0
				}
			}
			if !any {
				continue
			}
			// Strengths in 1/256.
			for x := 0; x < w; x++ {
				str[0][x] = int16(min(32767, (lut[yr[x*step]]*wt[x]+8)>>4))
			}
			for p := 1; p < planes; p++ {
				for x := 0; x < w; x++ {
					str[p][x] = int16(min(32767, (cs[p]*wt[x]+8)>>4))
				}
			}
			yo := (y % tblock) * tsize
			for bx := 0; bx < nbx; bx++ {
				x0, x1 := bx*tblock, min(w, (bx+1)*tblock)
				ti := offs[bx] + yo
				for p := 0; p < planes; p++ {
					grainAdd(plane[p], step, x0, x1, str[p][x0:x1], tq[p][ti:ti+x1-x0])
				}
			}
		}
	})
}

// grainAddGo adds to p[x·step] for x0 <= x < x1 the grain s·t (s in 1/256,
// t in 1/64), rounded, clamped to 0-255.
func grainAddGo(p []byte, step, x0, x1 int, s, t []int16) {
	for i := range s[:x1-x0] {
		o := (x0 + i) * step
		v := int32(p[o]) + (int32(s[i])*int32(t[i])+1<<13)>>14
		p[o] = byte(max(0, min(255, v)))
	}
}

// stretchTemplate stretches the 64x64 template t by size into a tsize x
// tsize one by bilinear interpolation, at unit variance again.
func stretchTemplate(t []float64, size float64, tsize int) []float64 {
	if tsize == fgTemplate {
		return t
	}
	out := make([]float64, tsize*tsize)
	// The source cells and weights of each output row and column, clamped
	// at the template's edge.
	type axis struct {
		i0, i1 int
		u      float64
	}
	ax := make([]axis, tsize)
	for x := range ax {
		fx := (float64(x)+0.5)/size - 0.5
		x0 := int(math.Floor(fx))
		u := fx - float64(x0)
		x0 = max(0, x0)
		ax[x] = axis{min(fgTemplate-1, x0), min(fgTemplate-1, x0+1), u}
	}
	var sum, sq float64
	for y := 0; y < tsize; y++ {
		ay := ax[y]
		r0, r1 := t[ay.i0*fgTemplate:(ay.i0+1)*fgTemplate], t[ay.i1*fgTemplate:(ay.i1+1)*fgTemplate]
		v := ay.u
		row := out[y*tsize : (y+1)*tsize]
		for x, a := range ax {
			u := a.u
			g := (1-v)*((1-u)*r0[a.i0]+u*r0[a.i1]) + v*((1-u)*r1[a.i0]+u*r1[a.i1])
			row[x] = g
			sum += g
			sq += g * g
		}
	}
	n := float64(len(out))
	m := sum / n
	sd := math.Sqrt(max(1e-9, sq/n-m*m))
	for i := range out {
		out[i] = (out[i] - m) / sd
	}
	return out
}
