package classic

import "math"

// Film grain synthesis for BSM4, after AV1. Large leaves lose the source's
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

// bsm4FilmGrain scales the synthesized grain (0: none coded).
var bsm4FilmGrain = 0.6

// SetFilmGrain sets the decoder's grain strength (temporary, for
// comparison from the command line).
func SetFilmGrain(v float64) { bsm4FilmGrain = v }

// The grain fades from full on leaves of depth bsm4FGFullDepth (64 pixels)
// to none at depth bsm4FGNoneDepth (8 pixels).
var bsm4FGFullDepth, bsm4FGNoneDepth = 6, 9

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
// of bsm4FGSideHi and more the template is stretched bsm4FGMaxSize times,
// with bsm4FGSideLo and less (about q20 and above) not at all, linearly
// between. So coarse images get coarse grain like their blocks.
var (
	bsm4FGMaxSize = 4.0
	bsm4FGSideLo  = 8.0
	bsm4FGSideHi  = 22.0
)

// grainSize is the stretch of the grain for the leaves of ch.
func grainSize(ch *bsm3Channel) float64 {
	if len(ch.blocks) == 0 {
		return 1
	}
	side := math.Sqrt(float64(ch.w*ch.h) / float64(len(ch.blocks)))
	t := max(0, min(1, (side-bsm4FGSideLo)/(bsm4FGSideHi-bsm4FGSideLo)))
	return 1 + (bsm4FGMaxSize-1)*t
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
}

// estimateFilmGrain measures the texture of luma src against smooth, its
// 3x3 mean, and of the chroma planes csrc against csmooth (nil: none).
func estimateFilmGrain(src, smooth []byte, csrc, csmooth [2][]byte, w, h int) filmGrain {
	var fg filmGrain
	if w < 8 || h < 8 {
		return fg
	}
	res := func(x, y int) float64 { i := y*w + x; return float64(src[i]) - float64(smooth[i]) }
	flat := func(x, y int) bool {
		i := y*w + x
		gx := int(smooth[i+1]) - int(smooth[i-1])
		gy := int(smooth[i+w]) - int(smooth[i-w])
		return absInt(gx)+absInt(gy) < 24
	}
	// Sample about 200 thousand pixels for the strengths and every arEvery-th
	// flat one of them, about 20 thousand, for the autoregressive model.
	step := max(1, int(math.Sqrt(float64(w*h)/200000)))
	arEvery := max(1, (w/step)*(h/step)/20000)
	arSkip := 0
	var sum, sq, cnt [fgLevels]float64
	var csq [2]float64
	var ccnt float64
	var ata [fgCoeffs][fgCoeffs]float64
	var atb [fgCoeffs]float64
	for y := 3; y < h-3; y += step {
		for x := 3; x < w-3; x += step {
			if !flat(x, y) {
				continue
			}
			r := res(x, y)
			k := int(smooth[y*w+x]) * fgLevels / 256
			sum[k] += r
			sq[k] += r * r
			cnt[k]++
			for p := range csrc {
				if csrc[p] != nil {
					i := y*w + x
					d := float64(csrc[p][i]) - float64(csmooth[p][i])
					csq[p] += d * d
				}
			}
			ccnt++
			if arSkip--; arSkip > 0 {
				continue
			}
			arSkip = arEvery
			var f [fgCoeffs]float64
			for j, o := range fgOffsets {
				f[j] = res(x+o[0], y+o[1])
			}
			for a := range f {
				atb[a] += f[a] * r
				for b := a; b < fgCoeffs; b++ {
					ata[a][b] += f[a] * f[b]
				}
			}
		}
	}
	if ccnt < 256 {
		return fg
	}
	// Strength per level; levels with few samples take their neighbours'.
	var sd [fgLevels]float64
	var known [fgLevels]bool
	for k := range sd {
		if cnt[k] >= 32 {
			m := sum[k] / cnt[k]
			sd[k] = math.Sqrt(max(0, sq[k]/cnt[k]-m*m))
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
		fg.chroma[p] = uint8(min(lim5, int(math.Sqrt(csq[p]/ccnt)*2+0.5)))
	}
	// The autoregressive model by least squares, with a small ridge.
	var a [fgCoeffs][fgCoeffs + 1]float64
	for i := range ata {
		for j := range ata {
			a[i][j] = ata[min(i, j)][max(i, j)] // the upper triangle
		}
		a[i][i] += 1e-3*ata[i][i] + 1
		a[i][fgCoeffs] = atb[i]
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
	// Tile factors: each tile's texture against the levels' strengths.
	tw, th := (w+bsm3Tile-1)/bsm3Tile, (h+bsm3Tile-1)/bsm3Tile
	fg.tiles = make([]uint8, tw*th)
	for ty := 0; ty < th; ty++ {
		for tx := 0; tx < tw; tx++ {
			var got, want float64
			n := 0
			for y := max(3, ty*bsm3Tile); y < min(h-3, (ty+1)*bsm3Tile); y++ {
				for x := max(3, tx*bsm3Tile); x < min(w-3, (tx+1)*bsm3Tile); x++ {
					if !flat(x, y) {
						continue
					}
					r := res(x, y)
					got += r * r
					e := float64(fg.scale[int(smooth[y*w+x])*fgLevels/256]) / 2
					want += e * e
					n++
				}
			}
			f := 2 // without measurements, as the image
			if n >= 64 && want > 0 {
				ratio := math.Sqrt(got / want)
				for i, v := range fgFactors {
					if math.Abs(ratio-v) < math.Abs(ratio-fgFactors[f]) {
						f = i
					}
				}
			}
			fg.tiles[ty*tw+tx] = uint8(f)
		}
	}
	fg.on = true
	return fg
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
}

// codeFilmGrainTile codes the factor of the tile at (x, y) after its tree.
func (c *bsm3Coder) codeFilmGrainTile(x, y int) {
	ch := c.ch
	tw := (ch.w + bsm3Tile - 1) / bsm3Tile
	i := (y/bsm3Tile)*tw + x/bsm3Tile
	f := uint32(ch.fg.tiles[i])
	hi := c.sc.bit(&c.m.fgTile[0], f>>1)
	lo := c.sc.bit(&c.m.fgTile[1+hi], f&1)
	ch.fg.tiles[i] = uint8(hi<<1 | lo)
}

// grainTemplate grows a unit-variance template of fg's model from noise
// seeded by seed.
func grainTemplate(fg *filmGrain, seed uint64) []float64 {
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
}

// addFilmGrain adds fg's grain to pix (Y, Cb, Cr per 4 bytes, stride per
// row) on the large leaves of the luma channel ch; chroma when color.
func (d *Decoder) addFilmGrain(pix []byte, stride int, ch *bsm3Channel, fg *filmGrain, color bool) {
	w := ch.w
	d.addFilmGrainRows(ch, fg, color, 4, func(y int) (yr, cbr, crr []byte) {
		row := pix[y*stride : y*stride+w*4]
		return row, row[1:], row[2:]
	})
}

// addFilmGrainPlanes adds fg's grain to the planes of luma ch and chroma
// cb, cr (when color).
func (d *Decoder) addFilmGrainPlanes(ch, cb, cr *bsm3Channel, fg *filmGrain, color bool) {
	w := ch.w
	d.addFilmGrainRows(ch, fg, color, 1, func(y int) (yr, cbr, crr []byte) {
		yr = ch.rec[y*w : y*w+w]
		if color {
			cbr, crr = cb.rec[y*w:y*w+w], cr.rec[y*w:y*w+w]
		}
		return
	})
}

// addFilmGrainRows adds the grain through rows, which returns row y's
// luma, Cb and Cr, each at x·step.
func (d *Decoder) addFilmGrainRows(ch *bsm3Channel, fg *filmGrain, color bool, step int, rows func(y int) (yr, cbr, crr []byte)) {
	if !fg.on || bsm4FilmGrain <= 0 || len(fg.tiles) == 0 {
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
		for p := 0; p < planes; p++ {
			c.tmpl[p] = stretchTemplate(grainTemplate(fg, uint64(p)), size, tsize)
		}
	}
	tmpl := c.tmpl
	var lut [256]float64
	for v := range lut {
		// Piecewise linear between the levels' centres.
		f := (float64(v)+0.5)*fgLevels/256 - 0.5
		k := int(math.Floor(f))
		u := f - float64(k)
		a := fg.scale[max(0, min(fgLevels-1, k))]
		b := fg.scale[max(0, min(fgLevels-1, k+1))]
		lut[v] = ((1-u)*float64(a) + u*float64(b)) / 2 * bsm4FilmGrain
	}
	cs := [3]float64{0, float64(fg.chroma[0]) / 2 * bsm4FilmGrain, float64(fg.chroma[1]) / 2 * bsm4FilmGrain}
	tw, th := (w+bsm3Tile-1)/bsm3Tile, (h+bsm3Tile-1)/bsm3Tile
	// The weight by leaf size, per stored size (depth+1).
	span := float64(bsm4FGNoneDepth - bsm4FGFullDepth)
	var depthWt [256]float64
	for sz := range depthWt {
		depthWt[sz] = max(0, min(1, float64(bsm4FGNoneDepth-(sz-1))/span))
	}
	// Tile factors padded by one tile on every side (clamped).
	fw := tw + 2
	fac := make([]float64, fw*(th+2))
	for ty := -1; ty <= th; ty++ {
		for tx := -1; tx <= tw; tx++ {
			cx, cy := max(0, min(tw-1, tx)), max(0, min(th-1, ty))
			fac[(ty+1)*fw+tx+1] = fgFactors[fg.tiles[cy*tw+cx]]
		}
	}
	// Pixel column x lies between tile columns tx(x) and tx(x)+1 at u(x).
	txs := make([]int, w)
	us := make([]float64, w)
	for x := range txs {
		fx := (float64(x)+0.5)/bsm3Tile - 0.5
		tx := int(math.Floor(fx))
		txs[x], us[x] = tx, fx-float64(tx)
	}
	nbx := (w + tblock - 1) / tblock
	parallelRows(d.Parallel, w, h, func(y0, y1 int) {
		offs := make([]int, nbx)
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
			fy := (float64(y)+0.5)/bsm3Tile - 0.5
			ty := int(math.Floor(fy))
			v := fy - float64(ty)
			f0 := fac[(ty+1)*fw : (ty+2)*fw]
			f1 := fac[(ty+2)*fw : (ty+3)*fw]
			yr, cbr, crr := rows(y)
			plane := [3][]byte{yr, cbr, crr}
			sizes := ch.size[y*w : y*w+w]
			yo := (y % tblock) * tsize
			for x := 0; x < w; x++ {
				wt := depthWt[sizes[x]]
				if wt == 0 {
					continue
				}
				tx, u := txs[x], us[x]
				wt *= (1-v)*((1-u)*f0[tx+1]+u*f0[tx+2]) + v*((1-u)*f1[tx+1]+u*f1[tx+2])
				if wt == 0 {
					continue
				}
				ti := offs[x/tblock] + yo + x%tblock
				o := x * step
				luma := yr[o]
				s := [3]float64{lut[luma], cs[1], cs[2]}
				for p := 0; p < planes; p++ {
					q := float64(plane[p][o]) + s[p]*tmpl[p][ti]*wt
					plane[p][o] = byte(max(0, min(255, int(q+0.5))))
				}
			}
		}
	})
}

// stretchTemplate stretches the 64x64 template t by size into a tsize x
// tsize one by bilinear interpolation, at unit variance again.
func stretchTemplate(t []float64, size float64, tsize int) []float64 {
	if tsize == fgTemplate {
		return t
	}
	out := make([]float64, tsize*tsize)
	at := func(x, y int) float64 {
		return t[min(fgTemplate-1, y)*fgTemplate+min(fgTemplate-1, x)]
	}
	var sum, sq float64
	for y := 0; y < tsize; y++ {
		fy := (float64(y)+0.5)/size - 0.5
		y0 := int(math.Floor(fy))
		v := fy - float64(y0)
		y0 = max(0, y0)
		for x := 0; x < tsize; x++ {
			fx := (float64(x)+0.5)/size - 0.5
			x0 := int(math.Floor(fx))
			u := fx - float64(x0)
			x0 = max(0, x0)
			g := (1-v)*((1-u)*at(x0, y0)+u*at(x0+1, y0)) + v*((1-u)*at(x0, y0+1)+u*at(x0+1, y0+1))
			out[y*tsize+x] = g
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
