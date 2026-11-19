// Command classicscale measures the classic mode at sets of its parameters
// (classic.ClassicKnobs) on training pictures, for scripts/classic-scale.py
// to pick the scale from: each set's mean bits per pixel (log) and mean
// PSNR of Y, Cb and Cr weighted 6:1:1 (against the picture in RGB), the
// mean encode time.
//
// Camera frames (-frames, PNGs taken as 4:2:0 YCbCr) and photos (-photos,
// PNGs as RGB) are both training pictures. -grid coarse measures the main
// parameters with the smoothing and chroma solid tied to the luma step;
// -refine FILE measures the sets in FILE (one per line, as printed) with
// every smoothing and chroma solid.
//
//	go run ./cmd/classicscale -frames 'cam/*.png' -photos 'kodak/*.png' > grid.csv
package main

import (
	"bufio"
	"flag"
	"fmt"
	"image"
	"image/draw"
	"image/png"
	"math"
	"os"
	"path/filepath"
	"strings"
	"time"

	"github.com/svanichkin/Babe/classic"
)

type picture struct {
	img image.Image
	ref [3][]float64 // Y, Cb, Cr of the picture in RGB
	px  float64
}

func main() {
	frames := flag.String("frames", "", "glob of camera frames (4:2:0)")
	photos := flag.String("photos", "", "glob of photos (RGB)")
	refine := flag.String("refine", "", "file of knob sets to measure with every smoothing and chroma solid")
	list := flag.String("list", "", "file of whole sets (macro,ystep,cstep,spread,lumasmooth,chromasolid) to measure as they are, in order")
	path := flag.Bool("path", false, "the scale's path: from the coarsest set, each step the one parameter made one level finer that gains the most quality for its size")
	reps := flag.Int("reps", 1, "encodes per picture, the fastest timed")
	current := flag.Bool("current", false, "measure the classic mode's own scale at q0-q99 instead (the knobs columns are the quality)")
	flag.Parse()
	var pics []picture
	add := func(glob string, camera bool) {
		if glob == "" {
			return
		}
		paths, _ := filepath.Glob(glob)
		for _, p := range paths {
			rgba, err := loadRGBA(p)
			check(err)
			var img image.Image = rgba
			if camera {
				y := toYCbCr420(rgba)
				img, rgba = y, toRGBA(y)
			}
			pics = append(pics, picture{img: img, ref: planes(rgba), px: float64(rgba.Rect.Dx() * rgba.Rect.Dy())})
		}
	}
	add(*frames, true)
	add(*photos, false)
	if len(pics) == 0 {
		fmt.Fprintln(os.Stderr, "no pictures")
		os.Exit(2)
	}
	e, d := classic.NewEncoder(), classic.NewDecoder()
	fmt.Println("macro,ystep,cstep,spread,lumasmooth,chromasolid,logbpp,psnr,enc_ms")
	type point struct{ lb, ps, ms float64 }
	measure := func(k classic.ClassicKnobs) point {
		q := 50
		e.ClassicKnobs = &k
		if *current {
			q, e.ClassicKnobs = k.YStep, nil
		}
		var lb, ps, ms float64
		for _, p := range pics {
			var b []byte
			best := time.Hour
			for range max(1, *reps) {
				t := time.Now()
				var err error
				b, err = e.Encode(p.img, q, false)
				check(err)
				best = min(best, time.Since(t))
			}
			ms += best.Seconds() * 1000
			im, err := d.Decode(b, false)
			check(err)
			got := planes(im)
			var mse [3]float64
			for c := range 3 {
				for i, v := range got[c] {
					dv := v - p.ref[c][i]
					mse[c] += dv * dv
				}
				mse[c] /= p.px
			}
			m := (6*mse[0] + mse[1] + mse[2]) / 8
			ps += 10 * math.Log10(255*255/max(m, 1e-6))
			lb += math.Log2(float64(8*len(b)) / p.px)
		}
		n := float64(len(pics))
		return point{lb / n, ps / n, ms / n}
	}
	emit := func(k classic.ClassicKnobs, p point) {
		fmt.Printf("%d,%d,%d,%d,%d,%d,%.5f,%.4f,%.3f\n", k.Macro, k.YStep, k.CStep, k.Spread, k.LumaSmooth, k.ChromaSolid, p.lb, p.ps, p.ms)
	}
	if *list != "" {
		f, err := os.Open(*list)
		check(err)
		sc := bufio.NewScanner(f)
		for sc.Scan() {
			var k classic.ClassicKnobs
			if _, err := fmt.Sscanf(strings.TrimSpace(sc.Text()), "%d,%d,%d,%d,%d,%d", &k.Macro, &k.YStep, &k.CStep, &k.Spread, &k.LumaSmooth, &k.ChromaSolid); err != nil {
				continue
			}
			emit(k, measure(k))
		}
		return
	}
	if *path {
		walk(measure, emit)
		return
	}
	if *current {
		for q := range 100 {
			k := classic.ClassicKnobs{YStep: q}
			emit(k, measure(k))
		}
		return
	}
	if *refine != "" {
		f, err := os.Open(*refine)
		check(err)
		sc := bufio.NewScanner(f)
		for sc.Scan() {
			var k classic.ClassicKnobs
			if _, err := fmt.Sscanf(strings.TrimSpace(sc.Text()), "%d,%d,%d,%d", &k.Macro, &k.YStep, &k.CStep, &k.Spread); err != nil {
				continue
			}
			for _, ls := range []int{0, 24, 64, 255} {
				for _, cs := range []int{0, 96, 256} {
					k.LumaSmooth, k.ChromaSolid = ls, cs
					emit(k, measure(k))
				}
			}
		}
		return
	}
	for _, macro := range []int{8, 4, 2} {
		for _, ys := range []int{1, 2, 3, 4, 5, 6, 7, 8, 10, 12, 14, 16, 20, 24, 28, 32} {
			for _, cs := range []int{1, 2, 3, 4, 6, 8, 12, 16, 24, 32} {
				for _, sp := range []int32{256, 512, 1024, 2048, 4096, 8192, 16384, 65536} {
					// The smoothing and chroma solid as the first curve
					// ties them to the luma step: off from step 4.
					k := classic.ClassicKnobs{Macro: macro, YStep: ys, CStep: cs, Spread: sp}
					if ys > 4 {
						k.LumaSmooth = (ys - 4) * 255 / 28
						k.ChromaSolid = (ys - 4) * 256 / 28
					}
					emit(k, measure(k))
				}
			}
		}
	}
}

// The levels of the path, coarsest first: the blocks (each macroblock
// side from coarsest spread to finest: an 8x8 macroblock always split is
// about a 4x4 one never split), the steps, the smoothing, the chroma solid.
var (
	pathBlocks = func() (b [][2]int32) {
		for _, m := range []int32{8, 4, 2} {
			for i := 32; i >= 16; i-- { // spread 2^(i/2): 65536 down to 256
				b = append(b, [2]int32{m, int32(math.Round(math.Pow(2, float64(i)/2)))})
			}
		}
		return b
	}()
	pathSmooth = []int{255, 192, 144, 112, 88, 68, 52, 40, 30, 22, 16, 11, 7, 4, 2, 0}
	pathSolid  = []int{256, 224, 192, 168, 144, 120, 100, 80, 64, 50, 38, 28, 18, 10, 4, 0}
)

// walk goes from the coarsest set to the finest, one parameter one level
// finer at a time: a step that is smaller and no worse first, else the
// one with the most quality for its size.
func walk[P interface{ ~struct{ lb, ps, ms float64 } }](measure func(classic.ClassicKnobs) P, emit func(classic.ClassicKnobs, P)) {
	// position: block level, luma step, chroma step, smoothing, solid
	type pos [5]int
	knobs := func(p pos) classic.ClassicKnobs {
		b := pathBlocks[p[0]]
		return classic.ClassicKnobs{Macro: int(b[0]), Spread: b[1], YStep: 32 - p[1], CStep: 32 - p[2], LumaSmooth: pathSmooth[p[3]], ChromaSolid: pathSolid[p[4]]}
	}
	limit := pos{len(pathBlocks) - 1, 31, 31, len(pathSmooth) - 1, len(pathSolid) - 1}
	cache := map[pos]P{}
	at := func(p pos) P {
		if v, ok := cache[p]; ok {
			return v
		}
		v := measure(knobs(p))
		cache[p] = v
		return v
	}
	cur := pos{}
	emit(knobs(cur), at(cur))
	for cur != limit {
		best, bestScore := cur, math.Inf(-1)
		c := struct{ lb, ps, ms float64 }(at(cur))
		for i := range cur {
			if cur[i] == limit[i] {
				continue
			}
			n := cur
			n[i]++
			v := struct{ lb, ps, ms float64 }(at(n))
			dl, dp := v.lb-c.lb, v.ps-c.ps
			var score float64
			switch {
			case dl <= 0 && dp >= 0:
				score = math.Inf(1)
			case dl <= 0:
				score = dp * 1e6 // smaller and worse: last
			default:
				score = dp / dl
			}
			if score > bestScore {
				best, bestScore = n, score
			}
		}
		cur = best
		emit(knobs(cur), at(cur))
	}
}

func check(err error) {
	if err != nil {
		panic(err)
	}
}

func loadRGBA(p string) (*image.RGBA, error) {
	f, err := os.Open(p)
	if err != nil {
		return nil, err
	}
	defer f.Close()
	im, err := png.Decode(f)
	if err != nil {
		return nil, fmt.Errorf("%s: %w", p, err)
	}
	return toRGBA(im), nil
}

func toRGBA(im image.Image) *image.RGBA {
	if r, ok := im.(*image.RGBA); ok {
		return r
	}
	r := image.NewRGBA(image.Rect(0, 0, im.Bounds().Dx(), im.Bounds().Dy()))
	draw.Draw(r, r.Rect, im, im.Bounds().Min, draw.Src)
	return r
}

// toYCbCr420 is the picture as a camera's frame: 4:2:0, the chroma the mean
// of each 2x2.
func toYCbCr420(rgba *image.RGBA) *image.YCbCr {
	w, h := rgba.Rect.Dx(), rgba.Rect.Dy()
	y := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio420)
	px := func(i, j int) (r, g, b int32) {
		p := rgba.Pix[j*rgba.Stride+4*i:]
		return int32(p[0]), int32(p[1]), int32(p[2])
	}
	for j := range h {
		for i := range w {
			r, g, b := px(i, j)
			y.Y[y.YOffset(i, j)] = byte((19595*r + 38470*g + 7471*b + 1<<15) >> 16)
		}
	}
	for j := 0; j < (h+1)/2; j++ {
		for i := 0; i < (w+1)/2; i++ {
			var sb, sr, n int32
			for dj := range 2 {
				for di := range 2 {
					x, yy := 2*i+di, 2*j+dj
					if x >= w || yy >= h {
						continue
					}
					r, g, b := px(x, yy)
					sb += (-11056*r - 21712*g + 32768*b + 257<<15) >> 16
					sr += (32768*r - 27440*g - 5328*b + 257<<15) >> 16
					n++
				}
			}
			o := j*y.CStride + i
			y.Cb[o], y.Cr[o] = byte((sb+n/2)/n), byte((sr+n/2)/n)
		}
	}
	return y
}

// planes is the picture's Y, Cb and Cr (JFIF), unrounded.
func planes(im *image.RGBA) [3][]float64 {
	w, h := im.Rect.Dx(), im.Rect.Dy()
	var o [3][]float64
	for c := range o {
		o[c] = make([]float64, w*h)
	}
	for y := range h {
		p := im.Pix[y*im.Stride:]
		for x := range w {
			r, g, b := float64(p[4*x]), float64(p[4*x+1]), float64(p[4*x+2])
			i := y*w + x
			o[0][i] = 0.299*r + 0.587*g + 0.114*b
			o[1][i] = -0.168736*r - 0.331264*g + 0.5*b + 128
			o[2][i] = 0.5*r - 0.418688*g - 0.081312*b + 128
		}
	}
	return o
}
