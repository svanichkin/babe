package main

import (
	"image"
	"math"
	"math/rand/v2"
)

// Post filters for the picture shown (the window's menu): drawn over a
// copy after the quality is measured, so they change neither the codec's
// stream nor its references. The colour maps (duotones, thermal,
// posterisation) take each pixel's luma alone; the others read its
// neighbours (edges, glow, shifts) or the frame's time (flicker, glitch).
type postFilter struct {
	label string
	apply func(f *filterState, src, dst *image.RGBA)
}

// filterState is what the filters keep between frames: the frame's
// number, a generator, the glitch under way and scratch planes.
type filterState struct {
	n        int
	rng      *rand.Rand
	glitch   int // frames the glitch still lasts
	gy0, gy1 int // its band
	gkind    int
	gshift   int
	out      *image.RGBA
	luma     []float64
	glow     []float64
	tmp      []float64
}

// filterChoice is the window's (postFilters; 0: none), set by the camera's
// loop before each frame.
var filterChoice int

var filters = &filterState{rng: rand.New(rand.NewPCG(1, 2))}

// gradient is a colour map of luma through stops (at 0..1, in order).
type stop struct {
	at      float64
	r, g, b float64
}

func gradientLUT(stops ...stop) (t [256][3]uint8) {
	for v := range 256 {
		x := float64(v) / 255
		k := 1
		for k < len(stops)-1 && x > stops[k].at {
			k++
		}
		a, b := stops[k-1], stops[k]
		u := 0.0
		if b.at > a.at {
			u = min(1, max(0, (x-a.at)/(b.at-a.at)))
		}
		t[v] = [3]uint8{uint8(a.r + (b.r-a.r)*u + 0.5), uint8(a.g + (b.g-a.g)*u + 0.5), uint8(a.b + (b.b-a.b)*u + 0.5)}
	}
	return
}

var (
	lutCyber = gradientLUT(
		stop{0, 12, 0, 28}, stop{0.3, 70, 0, 120}, stop{0.6, 230, 20, 120}, stop{1, 60, 255, 255})
	lutBlade = gradientLUT(
		stop{0, 2, 6, 30}, stop{0.45, 40, 30, 140}, stop{0.8, 255, 50, 170}, stop{1, 255, 210, 235})
	lutThermal = gradientLUT(
		stop{0, 0, 0, 0}, stop{0.2, 20, 20, 170}, stop{0.4, 140, 20, 170}, stop{0.62, 255, 110, 0},
		stop{0.82, 255, 230, 20}, stop{1, 255, 255, 255})
	// Four bands of luma in neon.
	posterColors = [4][3]uint8{{14, 0, 34}, {130, 0, 210}, {255, 20, 150}, {40, 255, 240}}
)

func lumaOf8(p []uint8) int { return (77*int(p[0]) + 150*int(p[1]) + 29*int(p[2])) >> 8 }

func clamp8(v float64) uint8 { return uint8(min(255, max(0, v+0.5))) }

// mapLUT colours every pixel by its luma.
func mapLUT(lut *[256][3]uint8) func(*filterState, *image.RGBA, *image.RGBA) {
	return func(_ *filterState, src, dst *image.RGBA) {
		for i := 0; i+3 < len(src.Pix); i += 4 {
			c := lut[lumaOf8(src.Pix[i:])]
			dst.Pix[i], dst.Pix[i+1], dst.Pix[i+2], dst.Pix[i+3] = c[0], c[1], c[2], 255
		}
	}
}

// postFilters are the window's menu, in its order.
var postFilters = []postFilter{
	{label: "Фильтр: нет"},
	{label: "Дуотон: фиолетовый → малиновый → циан", apply: mapLUT(&lutCyber)},
	{label: "Дуотон: тёмно-синий → неоново-розовый", apply: mapLUT(&lutBlade)},
	{label: "Тепловизор", apply: mapLUT(&lutThermal)},
	{label: "Постеризация в неоне", apply: posterize},
	{label: "Неоновые контуры (Трон)", apply: neonEdges},
	{label: "Голограмма", apply: hologram},
	{label: "Хроматическая аберрация", apply: aberration},
	{label: "ЭЛТ", apply: crt},
	{label: "Глитч", apply: glitch},
}

// filtered is im as the chosen filter draws it (im itself without one).
func filtered(im *image.RGBA) *image.RGBA {
	if filterChoice <= 0 || filterChoice >= len(postFilters) || im == nil {
		return im
	}
	f := filters
	f.n++
	if f.out == nil || f.out.Rect != im.Rect {
		f.out = image.NewRGBA(im.Rect)
	}
	src := im
	if im.Stride != 4*im.Rect.Dx() {
		src = image.NewRGBA(im.Rect)
		for y := range im.Rect.Dy() {
			copy(src.Pix[y*src.Stride:], im.Pix[y*im.Stride:y*im.Stride+4*im.Rect.Dx()])
		}
	}
	postFilters[filterChoice].apply(f, src, f.out)
	return f.out
}

func posterize(_ *filterState, src, dst *image.RGBA) {
	for i := 0; i+3 < len(src.Pix); i += 4 {
		c := posterColors[min(3, lumaOf8(src.Pix[i:])*4/256)]
		dst.Pix[i], dst.Pix[i+1], dst.Pix[i+2], dst.Pix[i+3] = c[0], c[1], c[2], 255
	}
}

// lumaPlane fills f.luma with src's luma (0..1).
func (f *filterState) lumaPlane(src *image.RGBA) []float64 {
	n := len(src.Pix) / 4
	if cap(f.luma) < n {
		f.luma, f.glow, f.tmp = make([]float64, n), make([]float64, n), make([]float64, n)
	}
	f.luma, f.glow, f.tmp = f.luma[:n], f.glow[:n], f.tmp[:n]
	for i := range n {
		f.luma[i] = float64(lumaOf8(src.Pix[4*i:])) / 255
	}
	return f.luma
}

// boxBlur blurs p (w x h) in place, radius r, twice each way (about a
// Gaussian), with f.tmp.
func (f *filterState) boxBlur(p []float64, w, h, r int) {
	for range 2 {
		for y := range h {
			row, out := p[y*w:(y+1)*w], f.tmp[y*w:(y+1)*w]
			s := 0.0
			for x := -r; x <= r; x++ {
				s += row[min(w-1, max(0, x))]
			}
			for x := range w {
				out[x] = s / float64(2*r+1)
				s += row[min(w-1, x+r+1)] - row[max(0, x-r)]
			}
		}
		for x := range w {
			s := 0.0
			for y := -r; y <= r; y++ {
				s += f.tmp[min(h-1, max(0, y))*w+x]
			}
			for y := range h {
				p[y*w+x] = s / float64(2*r+1)
				s += f.tmp[min(h-1, y+r+1)*w+x] - f.tmp[max(0, y-r)*w+x]
			}
		}
	}
}

// neonEdges: the edges (Sobel on luma) glowing, cyan to magenta by their
// direction, the rest black, a bloom around them.
func neonEdges(f *filterState, src, dst *image.RGBA) {
	w, h := src.Rect.Dx(), src.Rect.Dy()
	l := f.lumaPlane(src)
	at := func(x, y int) float64 { return l[min(h-1, max(0, y))*w+min(w-1, max(0, x))] }
	mag := f.glow
	hue := make([]float64, w*h)
	for y := range h {
		for x := range w {
			gx := at(x+1, y-1) + 2*at(x+1, y) + at(x+1, y+1) - at(x-1, y-1) - 2*at(x-1, y) - at(x-1, y+1)
			gy := at(x-1, y+1) + 2*at(x, y+1) + at(x+1, y+1) - at(x-1, y-1) - 2*at(x, y-1) - at(x+1, y-1)
			m := math.Sqrt(gx*gx + gy*gy)
			m = min(1, max(0, (m-0.12)*2.2)) // the weak ones (noise, skin) out
			mag[y*w+x] = m
			hue[y*w+x] = 0.5 + 0.5*math.Sin(math.Atan2(gy, gx)*2)
		}
	}
	glow := make([]float64, w*h)
	copy(glow, mag)
	f.boxBlur(glow, w, h, 4)
	for i := range w * h {
		e, g, u := mag[i], glow[i]*2.2, hue[i]
		// Edge colour between cyan (0, 1, 1) and magenta (1, 0.1, 0.9).
		r, gg, b := u, 1-0.9*u, 1-0.1*u
		v := e + g
		o := 4 * i
		dst.Pix[o] = clamp8(255 * (r*v + e*e*0.5))
		dst.Pix[o+1] = clamp8(255 * (gg*v + e*e*0.5))
		dst.Pix[o+2] = clamp8(255 * (b*v + e*e*0.5))
		dst.Pix[o+3] = 255
	}
}

// hologram: the picture's own colours at a strong contrast and bright, its red and blue
// split apart (chromatic aberration), scan lines, a flicker, a brighter band rolling
// down and a row now and then jumping aside.
func hologram(f *filterState, src, dst *image.RGBA) {
	w, h := src.Rect.Dx(), src.Rect.Dy()
	flick := 0.88 + 0.12*f.rng.Float64()
	if f.rng.IntN(12) == 0 {
		flick *= 0.7
	}
	band := (f.n * 3) % (h + 40)
	for y := range h {
		shift := 0
		if f.rng.IntN(60) == 0 {
			shift = f.rng.IntN(9) - 4
		}
		scan := 1.0
		if y%3 == 0 {
			scan = 0.45
		}
		roll := 1.0
		if d := y - band + 20; d >= 0 && d < 20 {
			roll = 1.25
		}
		k := flick * scan * roll
		row, out := src.Pix[y*src.Stride:], dst.Pix[y*dst.Stride:]
		at := func(x int) int { return 4 * min(w-1, max(0, x+shift)) }
		con := func(c uint8) float64 {
			return max(0, (float64(c)-128)*hologramContrast+128+hologramLift) * hologramGain * k
		}
		for x := range w {
			out[4*x] = clamp8(con(row[at(x+2)]))
			out[4*x+1] = clamp8(con(row[at(x)+1]))
			out[4*x+2] = clamp8(con(row[at(x-2)+2]))
			out[4*x+3] = 255
		}
	}
}

// The hologram's contrast (each channel stretched from the middle), then
// its brightness: lifted and amplified (the scan lines take some away).
const (
	hologramContrast = 1.8
	hologramLift     = 30
	hologramGain     = 1.2
)

// aberration: red two pixels right, blue two left.
func aberration(_ *filterState, src, dst *image.RGBA) {
	w, h := src.Rect.Dx(), src.Rect.Dy()
	for y := range h {
		row := src.Pix[y*src.Stride:]
		out := dst.Pix[y*dst.Stride:]
		for x := range w {
			out[4*x] = row[4*min(w-1, x+2)]
			out[4*x+1] = row[4*x+1]
			out[4*x+2] = row[4*max(0, x-2)+2]
			out[4*x+3] = 255
		}
	}
}

// crt: scan lines and a vignette.
func crt(_ *filterState, src, dst *image.RGBA) {
	w, h := src.Rect.Dx(), src.Rect.Dy()
	cx, cy := float64(w-1)/2, float64(h-1)/2
	for y := range h {
		scan := 1.0
		if y%2 == 1 {
			scan = 0.6
		}
		for x := range w {
			dx, dy := (float64(x)-cx)/cx, (float64(y)-cy)/cy
			k := scan * max(0, 1-0.45*(dx*dx+dy*dy))
			o := 4 * (y*w + x)
			dst.Pix[o] = clamp8(float64(src.Pix[o]) * k)
			dst.Pix[o+1] = clamp8(float64(src.Pix[o+1]) * k * 1.03)
			dst.Pix[o+2] = clamp8(float64(src.Pix[o+2]) * k)
			dst.Pix[o+3] = 255
		}
	}
}

// glitch: now and then, for a few frames, a band slides aside or breaks
// into blocks.
func glitch(f *filterState, src, dst *image.RGBA) {
	w, h := src.Rect.Dx(), src.Rect.Dy()
	copy(dst.Pix, src.Pix)
	if f.glitch == 0 && f.rng.IntN(25) == 0 {
		f.glitch = 2 + f.rng.IntN(4)
		f.gy0 = f.rng.IntN(h)
		f.gy1 = min(h, f.gy0+8+f.rng.IntN(48))
		f.gkind = f.rng.IntN(2)
		f.gshift = (f.rng.IntN(2)*2 - 1) * (10 + f.rng.IntN(60))
	}
	if f.glitch == 0 {
		return
	}
	f.glitch--
	switch f.gkind {
	case 0: // the band slides aside, its colours split
		for y := f.gy0; y < f.gy1; y++ {
			row, out := src.Pix[y*src.Stride:], dst.Pix[y*dst.Stride:]
			for x := range w {
				sx := ((x-f.gshift)%w + w) % w
				out[4*x] = row[4*(((sx+3)%w+w)%w)]
				out[4*x+1] = row[4*sx+1]
				out[4*x+2] = row[4*sx+2]
			}
		}
	default: // blocks of the band taken from elsewhere in it
		for bx := 0; bx < w; bx += 16 {
			if f.rng.IntN(3) != 0 {
				continue
			}
			from := (bx + (f.rng.IntN(2)*2-1)*16*(1+f.rng.IntN(4)) + w) % w
			for y := f.gy0; y < f.gy1; y++ {
				for x := 0; x < 16 && bx+x < w && from+x < w; x++ {
					copy(dst.Pix[y*dst.Stride+4*(bx+x):y*dst.Stride+4*(bx+x)+4], src.Pix[y*src.Stride+4*(from+x):])
				}
			}
		}
	}
}
