// Command finetunetextmap continues the training of the text network from
// the installed weights: the synthetic scenes of cmd/traintextmap, real
// screens and photos labelled by tiles, and the codec's labels from
// cmd/labeltextmap.
package main

import (
	"bufio"
	"bytes"
	"crypto/sha256"
	"encoding/json"
	"flag"
	"fmt"
	"github.com/svanichkin/Babe/internal/textmap"
	"go/format"
	"image"
	"image/color"
	"image/jpeg"
	_ "image/png"
	"io"
	"io/fs"
	"math"
	"math/rand"
	"os"
	"path/filepath"
	"sort"
	"strings"
)

const I, H = textmap.Inputs, textmap.Hidden

// shapes adds scenes of icons (filled circles, play triangles, rings,
// rounded plates) and labels the insides of shapes and letters.
var shapes bool

// shapeEvery: one scene in shapeEvery is of icons.
var shapeEvery = 4

const P = I*H + H + H + 1
const b1 = I * H
const w2 = b1 + H
const b2 = w2 + H

type sample struct {
	x      [I]float64
	target float64
	skip   bool
}
type photo struct {
	p    []byte
	w, h int
	weak bool // may contain unknown text: do not call background cells negative
}

func must(e error) {
	if e != nil {
		panic(e)
	}
}
func loadPhotos(root string, valid bool) []photo {
	var out []photo
	for i := 1; i <= 24; i++ {
		if (i >= 17) != valid {
			continue
		}
		f, e := os.Open(filepath.Join(root, fmt.Sprintf("kodim%02d.png", i)))
		must(e)
		im, _, e := image.Decode(f)
		must(e)
		f.Close()
		b := im.Bounds()
		p := photo{p: make([]byte, b.Dx()*b.Dy()), w: b.Dx(), h: b.Dy()}
		for y := 0; y < p.h; y++ {
			for x := 0; x < p.w; x++ {
				c := color.GrayModel.Convert(im.At(b.Min.X+x, b.Min.Y+y)).(color.Gray)
				p.p[y*p.w+x] = c.Y
			}
		}
		out = append(out, p)
	}
	return out
}

// loadLocal uses whole-file SHA-256 for deduplication and partitioning;
// paths and pixels stay local and are never added to generated model/report.
func loadLocal(roots []string) [3][]photo {
	var out [3][]photo
	seen := make(map[[32]byte]bool)
	for _, root := range roots {
		var paths []string
		filepath.WalkDir(root, func(p string, d fs.DirEntry, err error) error {
			if err != nil {
				return nil
			}
			if d.IsDir() {
				if p != root && strings.HasPrefix(d.Name(), ".") {
					return filepath.SkipDir
				}
				return nil
			}
			ext := strings.ToLower(filepath.Ext(p))
			if ext == ".png" || ext == ".jpg" || ext == ".jpeg" {
				paths = append(paths, p)
			}
			return nil
		})
		// Deterministic random order avoids choosing only the first dates/names.
		sort.Strings(paths)
		rand.New(rand.NewSource(7683)).Shuffle(len(paths), func(i, j int) { paths[i], paths[j] = paths[j], paths[i] })
		var counts [3]int
		limits := [3]int{100, 20, 20}
		for _, path := range paths {
			if counts == limits {
				break
			}
			info, e := os.Stat(path)
			if e != nil || info.Size() > 32<<20 {
				continue
			}
			b, e := os.ReadFile(path)
			if e != nil {
				continue
			}
			hash := sha256.Sum256(b)
			if seen[hash] {
				continue
			}
			seen[hash] = true
			split := int(hash[0]) % 10
			if split >= 8 {
				split -= 7
			} else {
				split = 0
			}
			if counts[split] >= limits[split] {
				continue
			}
			cfg, _, e := image.DecodeConfig(bytes.NewReader(b))
			if e != nil || cfg.Width < 65 || cfg.Height < 65 || int64(cfg.Width)*int64(cfg.Height) > 30000000 {
				continue
			}
			im, _, e := image.Decode(bytes.NewReader(b))
			if e != nil {
				continue
			}
			bounds := im.Bounds()
			w, h := bounds.Dx(), bounds.Dy()
			scale := max(1, (max(w, h)+1023)/1024)
			w = (w + scale - 1) / scale
			h = (h + scale - 1) / scale
			if w < 64 || h < 64 {
				continue
			}
			p := photo{p: make([]byte, w*h), w: w, h: h, weak: true}
			for y := 0; y < h; y++ {
				for x := 0; x < w; x++ {
					p.p[y*w+x] = color.GrayModel.Convert(im.At(bounds.Min.X+x*scale, bounds.Min.Y+y*scale)).(color.Gray).Y
				}
			}
			out[split] = append(out[split], p)
			counts[split]++
		}
		fmt.Fprintf(os.Stderr, "Local source: training=%d validation=%d test=%d\n", counts[0], counts[1], counts[2])
	}
	return out
}

func data(photos []photo, masksPath string, valid bool, scenes int, augment bool) []sample {
	masks, e := os.ReadFile(masksPath)
	must(e)
	if len(masks)%4096 != 0 || len(masks) == 0 {
		panic("invalid mask bank")
	}
	seed := int64(20261117)
	if valid {
		seed += 991
	}
	r := rand.New(rand.NewSource(seed))
	var labelled, weak []photo
	for _, p := range photos {
		if p.weak {
			weak = append(weak, p)
		} else {
			labelled = append(labelled, p)
		}
	}
	var out []sample
	for scene := 0; scene < scenes; scene++ {
		var pix, truth [4096]byte
		bg := r.Intn(5)
		pool := labelled
		if len(weak) > 0 && (len(labelled) == 0 || r.Intn(2) == 0) {
			pool = weak
		}
		p := pool[r.Intn(len(pool))]
		sx, sy := r.Intn(p.w-63), r.Intn(p.h-63)
		a, dx, dy := r.Intn(256), r.Intn(65)-32, r.Intn(65)-32
		for y := 0; y < 64; y++ {
			for x := 0; x < 64; x++ {
				v := a
				if bg >= 2 {
					v = int(p.p[(sy+y)*p.w+sx+x])
				} else if bg == 1 {
					v = max(0, min(255, a+dx*x/64+dy*y/64))
				}
				pix[y*64+x] = byte(v)
			}
		}
		kind := r.Intn(6)
		if shapes && r.Intn(shapeEvery) == 0 {
			kind = 6
		}
		if kind >= 2 { // text or simple line graphics, both useful to the screen coder
			if kind == 6 {
				drawShapes(&truth, r)
			} else if kind == 5 {
				for k := 0; k < 2+r.Intn(5); k++ {
					x, y := r.Intn(60), r.Intn(60)
					ww, hh := 1+r.Intn(3), 1+r.Intn(3)
					if r.Intn(2) == 0 {
						ww = 6 + r.Intn(50)
					} else {
						hh = 6 + r.Intn(50)
					}
					for yy := y; yy < min(64, y+hh); yy++ {
						for xx := x; xx < min(64, x+ww); xx++ {
							truth[yy*64+xx] = 255
						}
					}
				}
			} else {
				j := r.Intn(len(masks)/4096) * 4096
				copy(truth[:], masks[j:j+4096])
			}
			if augment && r.Intn(3) != 0 {
				// 3x3 binomial PSF (sigma about 0.7px) applied to the alpha mask;
				// retain it as truth so labels track actual visible stroke support.
				var blurred [4096]byte
				weights := [3]int{1, 2, 1}
				for y := 0; y < 64; y++ {
					for x := 0; x < 64; x++ {
						n := 0
						for dy := -1; dy <= 1; dy++ {
							for dx := -1; dx <= 1; dx++ {
								n += int(truth[min(63, max(0, y+dy))*64+min(63, max(0, x+dx))]) * weights[dy+1] * weights[dx+1]
							}
						}
						blurred[y*64+x] = byte((n + 8) / 16)
					}
				}
				truth = blurred
			}
			if augment {
				opacity := 96 + r.Intn(160)
				for i := range truth {
					truth[i] = byte((int(truth[i])*opacity + 127) / 255)
				}
			}
			ink := r.Intn(256)
			// Include low contrast, inverse text, and text over photographic backgrounds.
			if abs(ink-int(pix[0])) < 20 {
				ink = (int(pix[0]) + 64) % 256
			}
			for i, m := range truth {
				pix[i] = byte((int(pix[i])*(255-int(m)) + ink*int(m) + 127) / 255)
			}
		}
		if augment && r.Intn(2) == 0 {
			amplitude := 1 + r.Intn(6)
			for i, v := range pix {
				pix[i] = byte(max(0, min(255, int(v)+r.Intn(2*amplitude+1)-amplitude)))
			}
		}
		if scene%4 == 0 { // JPEG artefacts occur in source photos as well as screenshots.
			im := &image.Gray{Pix: pix[:], Stride: 64, Rect: image.Rect(0, 0, 64, 64)}
			var b bytes.Buffer
			must(jpeg.Encode(&b, im, &jpeg.Options{Quality: 55 + r.Intn(41)}))
			im2, e := jpeg.Decode(&b)
			must(e)
			for y := 0; y < 64; y++ {
				for x := 0; x < 64; x++ {
					pix[y*64+x] = color.GrayModel.Convert(im2.At(x, y)).(color.Gray).Y
				}
			}
		}
		cells := make([]textmap.Cell, 64)
		for y := 0; y < 8; y++ {
			for x := 0; x < 8; x++ {
				cells[y*8+x] = textmap.Features(pix[:], 64, 64, 64, x*8, y*8)
			}
		}
		for cy := 1; cy < 7; cy++ {
			for cx := 1; cx < 7; cx++ {
				count, low, high := 0, 255, 0
				for y := cy * 8; y < cy*8+8; y++ {
					for x := cx * 8; x < cx*8+8; x++ {
						v := int(truth[y*64+x])
						if v >= 32 {
							count++
						}
						low = min(low, v)
						high = max(high, v)
					}
				}
				target := 0.0
				// Unknown existing text in local images is never labelled as
				// a negative: only synthetic stroke overlays have labels.
				if bg >= 2 && p.weak && count == 0 {
					continue
				}
				if high-low >= 40 && count >= 4 {
					target = 1
				} else if shapes && count == 64 && textmap.Scored(cells, 8, 8, cx, cy) {
					// The inside of a shape or of a large letter beside its
					// edge: ours too (left to the tree it took a smear).
					target = 1
				} else if count > 0 {
					continue
				}
				f := textmap.Input(cells, 8, 8, cx, cy)
				s := sample{target: target, skip: !textmap.Scored(cells, 8, 8, cx, cy)}
				for i, v := range f {
					s.x[i] = float64(v) / 127
				}
				out = append(out, s)
			}
		}
	}
	return out
}

// Mine negatives only from the pre-labelled photo corpus, never from the
// unlabelled local folders: screenshots and photos may contain actual text.
func hardPhotoNegatives(photos []photo, scenes int) []sample {
	var pool []photo
	for _, p := range photos {
		if !p.weak {
			pool = append(pool, p)
		}
	}
	if len(pool) == 0 {
		return nil
	}
	r := rand.New(rand.NewSource(872612))
	var out []sample
	for scene := 0; scene < scenes; scene++ {
		p := pool[r.Intn(len(pool))]
		var best [4096]byte
		bestEnergy := -1
		for trial := 0; trial < 6; trial++ {
			x0, y0 := r.Intn(p.w-63), r.Intn(p.h-63)
			energy := 0
			for y := 0; y < 64; y += 2 {
				for x := 2; x < 64; x += 2 {
					energy += abs(int(p.p[(y0+y)*p.w+x0+x]) - int(p.p[(y0+y)*p.w+x0+x-2]))
				}
			}
			if energy > bestEnergy {
				bestEnergy = energy
				for y := 0; y < 64; y++ {
					copy(best[y*64:y*64+64], p.p[(y0+y)*p.w+x0:(y0+y)*p.w+x0+64])
				}
			}
		}
		var cells [64]textmap.Cell
		for y := 0; y < 8; y++ {
			for x := 0; x < 8; x++ {
				cells[y*8+x] = textmap.Features(best[:], 64, 64, 64, x*8, y*8)
			}
		}
		for y := 1; y < 7; y++ {
			for x := 1; x < 7; x++ {
				f := textmap.Input(cells[:], 8, 8, x, y)
				s := sample{skip: !textmap.Scored(cells[:], 8, 8, x, y)}
				for k, v := range f {
					s.x[k] = float64(v) / 127
				}
				out = append(out, s)
			}
		}
	}
	return out
}

func abs(x int) int {
	if x < 0 {
		return -x
	}
	return x
}
func forward(w *[P]float64, x *[I]float64) (h [H]float64, z float64) {
	for j := 0; j < H; j++ {
		a := w[b1+j]
		for k, v := range x {
			a += w[j*I+k] * v
		}
		h[j] = min(1., max(0., a))
	}
	z = w[b2]
	for j, v := range h {
		z += w[w2+j] * v
	}
	return
}
func quant(w *[P]float64) textmap.Model {
	var m textmap.Model
	for j := 0; j < H; j++ {
		for k := 0; k < I; k++ {
			m.W1[j][k] = int8(max(-127, min(127, math.Round(w[j*I+k]*32))))
		}
		m.B1[j] = int32(math.Round(w[b1+j] * 127 * 32))
		m.W2[j] = int8(max(-127, min(127, math.Round(w[w2+j]*8))))
	}
	m.B2 = int32(math.Round(w[b2] * 127 * 8))
	return m
}
func score(m *textmap.Model, s sample) byte {
	var in [I]int8
	for k, v := range s.x {
		in[k] = int8(math.Round(v * 127))
	}
	z := m.B2
	for j := 0; j < H; j++ {
		a := m.B1[j]
		for k, v := range in {
			a += int32(v) * int32(m.W1[j][k])
		}
		h := min(int32(127), max(int32(0), (a+16)>>5))
		z += h * int32(m.W2[j])
	}
	idx := min(512, max(0, 256+int(z)*32/(127*8)))
	return byte(math.Round(255 / (1 + math.Exp(-float64(idx-256)/32))))
}
func metrics(predict func(sample) byte, ds []sample, threshold int, gate bool) map[string]any {
	tp, fp, tn, fn, skip, positives := 0, 0, 0, 0, 0, 0
	for _, s := range ds {
		v := predict(s)
		if s.skip {
			skip++
			if gate {
				v = 0
			}
		}
		pos := s.target == 1
		if pos {
			positives++
		}
		pred := int(v) >= threshold
		if pos && pred {
			tp++
		} else if pos {
			fn++
		} else if pred {
			fp++
		} else {
			tn++
		}
	}
	return map[string]any{"threshold": threshold, "gate": gate, "samples": len(ds), "positive": positives, "tp": tp, "fp": fp, "tn": tn, "fn": fn, "precision": float64(tp) / float64(max(1, tp+fp)), "recall": float64(tp) / float64(max(1, tp+fn)), "false_positive_rate": float64(fp) / float64(max(1, fp+tn)), "skipped_fraction": float64(skip) / float64(len(ds))}
}

// realImage is a luma plane of an image file (as Detector.RGBX computes it),
// optionally JPEG-compressed first at quality jq (0: as is).
func realImage(path string, jq int) (lum []byte, w, h int) {
	f, e := os.Open(path)
	must(e)
	im, _, e := image.Decode(f)
	f.Close()
	must(e)
	if jq > 0 {
		var b bytes.Buffer
		must(jpeg.Encode(&b, im, &jpeg.Options{Quality: jq}))
		im, e = jpeg.Decode(&b)
		must(e)
	}
	bd := im.Bounds()
	w, h = bd.Dx(), bd.Dy()
	lum = make([]byte, w*h)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			r, g, bb, _ := im.At(bd.Min.X+x, bd.Min.Y+y).RGBA()
			lum[y*w+x] = byte((19595*int(r>>8) + 38470*int(g>>8) + 7471*int(bb>>8) + 32768) >> 16)
		}
	}
	return
}

// cellKinds is per whole cell of a luma plane: 0 flat, 1 screen-like (at most
// four values or 64+ equal neighbour pairs), 2 photo-like.
func cellKinds(lum []byte, w, h int) ([]int, int, int) {
	cw, ch := w/8, h/8
	k := make([]int, cw*ch)
	for cy := 0; cy < ch; cy++ {
		for cx := 0; cx < cw; cx++ {
			seen := map[byte]bool{}
			eq := 0
			for py := 0; py < 8; py++ {
				for px := 0; px < 8; px++ {
					o := (cy*8+py)*w + cx*8 + px
					seen[lum[o]] = true
					if px > 0 && lum[o-1] == lum[o] {
						eq++
					}
					if py > 0 && lum[o-w] == lum[o] {
						eq++
					}
				}
			}
			switch {
			case len(seen) == 1:
				k[cy*cw+cx] = 0
			case len(seen) <= 4 || eq >= 64:
				k[cy*cw+cx] = 1
			default:
				k[cy*cw+cx] = 2
			}
		}
	}
	return k, cw, ch
}

// realSamples labels the non-skip cells of an image: photo, every cell 0;
// screen, the cells of tiles with under 25% photo-like cells 1, of tiles
// with 60% or more 0, the rest left out (labels from the source, features
// from the JPEG version when jq > 0). At most limit of each class, random.
func realSamples(path string, screen bool, jq, limit int, r *rand.Rand) []sample {
	return realSamplesX(path, screen, jq, limit, false, 0, r)
}

// realSamplesX is realSamples on the image inverted (255 - luma) and/or
// rotated by deg degrees about its centre (bilinear; the labels follow
// the source cell under each cell's centre, cells reaching outside are
// left out).
func realSamplesX(path string, screen bool, jq, limit int, invert bool, deg float64, r *rand.Rand) []sample {
	src, w, h := realImage(path, 0)
	lum := src
	if jq > 0 {
		lum, _, _ = realImage(path, jq)
	}
	if invert {
		inv := make([]byte, len(lum))
		for i, v := range lum {
			inv[i] = 255 - v
		}
		lum = inv
	}
	var back func(x, y float64) (float64, float64)
	if deg != 0 {
		a := deg * math.Pi / 180
		ca, sa := math.Cos(a), math.Sin(a)
		cx, cy := float64(w)/2, float64(h)/2
		back = func(x, y float64) (float64, float64) {
			dx, dy := x-cx, y-cy
			return cx + ca*dx + sa*dy, cy - sa*dx + ca*dy
		}
		rot := make([]byte, len(lum))
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				sx, sy := back(float64(x)+.5, float64(y)+.5)
				sx, sy = sx-.5, sy-.5
				x0, y0 := int(math.Floor(sx)), int(math.Floor(sy))
				fx, fy := sx-float64(x0), sy-float64(y0)
				at := func(xx, yy int) float64 {
					xx, yy = min(w-1, max(0, xx)), min(h-1, max(0, yy))
					return float64(lum[yy*w+xx])
				}
				v := at(x0, y0)*(1-fx)*(1-fy) + at(x0+1, y0)*fx*(1-fy) + at(x0, y0+1)*(1-fx)*fy + at(x0+1, y0+1)*fx*fy
				rot[y*w+x] = byte(math.Round(v))
			}
		}
		lum = rot
	}
	cw, ch := (w+7)/8, (h+7)/8
	cells := make([]textmap.Cell, cw*ch)
	for y := 0; y < ch; y++ {
		for x := 0; x < cw; x++ {
			cells[y*cw+x] = textmap.Features(lum, w, w, h, x*8, y*8)
		}
	}
	label := func(x, y int) float64 { return 0 }
	if screen {
		kind, kw, kh := cellKinds(src, w, h)
		label = func(x, y int) float64 {
			tx, ty := x/8, y/8
			n, np := 0, 0
			for j := ty * 8; j < min(kh, ty*8+8); j++ {
				for i := tx * 8; i < min(kw, tx*8+8); i++ {
					n++
					if kind[j*kw+i] == 2 {
						np++
					}
				}
			}
			switch {
			case n == 0:
				return -1
			case float64(np) < .25*float64(n):
				return 1
			case float64(np) >= .6*float64(n):
				return 0
			}
			return -1
		}
	}
	if back != nil {
		lab := label
		label = func(x, y int) float64 {
			// Every corner of the cell inside the source.
			for _, c := range [4][2]float64{{0, 0}, {8, 0}, {0, 8}, {8, 8}} {
				sx, sy := back(float64(x*8)+c[0], float64(y*8)+c[1])
				if sx < 0 || sy < 0 || sx >= float64(w) || sy >= float64(h) {
					return -1
				}
			}
			sx, sy := back(float64(x*8)+4, float64(y*8)+4)
			return lab(int(sx)/8, int(sy)/8)
		}
	}
	var pos, neg []sample
	for y := 0; y < ch; y++ {
		for x := 0; x < cw; x++ {
			if !textmap.Scored(cells, cw, ch, x, y) || x*8+8 > w || y*8+8 > h {
				continue
			}
			t := label(x, y)
			if t < 0 {
				continue
			}
			f := textmap.Input(cells, cw, ch, x, y)
			s := sample{target: t}
			for i, v := range f {
				s.x[i] = float64(v) / 127
			}
			if t == 1 {
				pos = append(pos, s)
			} else {
				neg = append(neg, s)
			}
		}
	}
	r.Shuffle(len(pos), func(i, j int) { pos[i], pos[j] = pos[j], pos[i] })
	r.Shuffle(len(neg), func(i, j int) { neg[i], neg[j] = neg[j], neg[i] })
	return append(pos[:min(limit, len(pos))], neg[:min(limit, len(neg))]...)
}

// labelKeep is the share of the label records loadLabels keeps (at random,
// the same each run).
var labelKeep = 1.0

// loadLabels reads cmd/labeltextmap's records: 32 int8 features, a label byte;
// several files comma-separated.
func loadLabels(path string) []sample {
	var out []sample
	r := rand.New(rand.NewSource(77))
	for _, p := range strings.Split(path, ",") {
		out = append(out, loadLabelFile(p, r)...)
	}
	return out
}

func loadLabelFile(path string, r *rand.Rand) []sample {
	f, e := os.Open(path)
	must(e)
	defer f.Close()
	br := bufio.NewReaderSize(f, 1<<20)
	var out []sample
	rec := make([]byte, I+1)
	for {
		if _, e := io.ReadFull(br, rec); e != nil {
			break
		}
		if labelKeep < 1 && r.Float64() >= labelKeep {
			continue
		}
		b := rec
		i := 0
		var s sample
		for k := 0; k < I; k++ {
			s.x[k] = float64(int8(b[i+k])) / 127
		}
		s.target = float64(b[i+I])
		out = append(out, s)
	}
	return out
}

func main() {
	bank := flag.String("masks", "/tmp/babe-textnn-data", "mask directory")
	dest := flag.String("out", "/tmp/textmap-weights.go", "Go model")
	epochs := flag.Int("epochs", 15, "epochs")
	lr0 := flag.Float64("lr", .001, "learning rate")
	realW := flag.Int("real", 1, "copies of the real samples (weight)")
	negW := flag.Int("neg", 1, "copies of the real negatives on top")
	minRecall := flag.Float64("recall", .9, "least real recall of the chosen model (at 160)")
	balanced := flag.Bool("balanced", false, "choose by the balanced error instead")
	augReal := flag.Bool("augreal", false, "real screens also inverted and slightly rotated")
	labDir := flag.String("lab", "", "directory of codec labels (train.bin, valid.bin from cmd/labeltextmap): they replace the real samples")
	synthN := flag.Int("synth", 3000, "synthetic training scenes")
	last := flag.Bool("last", false, "keep the last epoch instead of the best")
	labExtra := flag.String("labextra", "", "codec label records added to the real training samples")
	extraW := flag.Int("extraw", 1, "copies of the extra records")
	labValid := flag.String("labvalid", "", "codec label records added to the real validation samples")
	keep := flag.Float64("keep", 1, "share of the label records kept (training files)")
	flag.BoolVar(&shapes, "shapes", false, "icon scenes and the insides of shapes")
	flag.IntVar(&shapeEvery, "shapeevery", 4, "one scene in this many is of icons")
	flag.Parse()
	r := rand.New(rand.NewSource(99))
	kodak := func(i int) string { return fmt.Sprintf("dataset/kodak/kodim%02d.png", i) }
	gb82, _ := filepath.Glob("dataset/gb82/*.png")
	sort.Strings(gb82)
	scTrain := []string{"codec_wiki", "gmessages", "gui", "imac_dark", "imac_g3", "imessage", "windows", "windows95"}
	scValid := []string{"graph", "terminal"}
	var trainReal, validReal []sample
	for i := 1; i <= 24; i++ {
		ss := realSamples(kodak(i), false, 0, 600, r)
		if i <= 16 {
			trainReal = append(trainReal, ss...)
		} else {
			validReal = append(validReal, ss...)
		}
	}
	for i, p := range gb82 {
		ss := realSamples(p, false, 0, 600, r)
		if i < 20 {
			trainReal = append(trainReal, ss...)
		} else {
			validReal = append(validReal, ss...)
		}
	}
	for _, n := range scTrain {
		p := "dataset/gb82-sc/" + n + ".png"
		trainReal = append(trainReal, realSamples(p, true, 0, 2500, r)...)
		for _, q := range []int{55, 75, 90} {
			trainReal = append(trainReal, realSamples(p, true, q, 1200, r)...)
		}
		if *augReal {
			trainReal = append(trainReal, realSamplesX(p, true, 0, 1500, true, 0, r)...)
			trainReal = append(trainReal, realSamplesX(p, true, 75, 800, true, 0, r)...)
			for _, d := range []float64{-5, -2.5, -1, 1.5, 3, 6} {
				trainReal = append(trainReal, realSamplesX(p, true, 0, 600, r.Intn(2) == 0, d, r)...)
			}
		}
	}
	var validInv, validRot []sample
	for _, n := range scValid {
		p := "dataset/gb82-sc/" + n + ".png"
		validReal = append(validReal, realSamples(p, true, 0, 2500, r)...)
		validReal = append(validReal, realSamples(p, true, 70, 1200, r)...)
		validInv = append(validInv, realSamplesX(p, true, 0, 2500, true, 0, r)...)
		validRot = append(validRot, realSamplesX(p, true, 0, 1500, false, 4, r)...)
		validRot = append(validRot, realSamplesX(p, true, 0, 1500, false, -2, r)...)
	}
	if *labExtra != "" {
		labelKeep = *keep
		ex := loadLabels(*labExtra)
		labelKeep = 1
		for k := 0; k < *extraW; k++ {
			trainReal = append(trainReal, ex...)
		}
	}
	if *labValid != "" {
		validReal = append(validReal, loadLabels(*labValid)...)
	}
	if *labDir != "" {
		trainReal = loadLabels(filepath.Join(*labDir, "train.bin"))
		validReal = loadLabels(filepath.Join(*labDir, "valid.bin"))
	}
	trainPhotos, validPhotos := loadPhotos("dataset/kodak", false), loadPhotos("dataset/kodak", true)
	train := data(trainPhotos, filepath.Join(*bank, "train.masks"), false, *synthN, true)
	valid := data(validPhotos, filepath.Join(*bank, "valid.masks"), true, 900, true)
	synthValid := valid
	for k := 0; k < *realW; k++ {
		train = append(train, trainReal...)
	}
	for k := 1; k < *negW; k++ {
		for _, s := range trainReal {
			if s.target == 0 {
				train = append(train, s)
			}
		}
	}
	valid = append(valid, validReal...)
	np := 0
	for _, s := range trainReal {
		if s.target == 1 {
			np++
		}
	}
	fmt.Println("train", len(train), "real", len(trainReal), "real positives", np, "validation", len(valid))
	// Start from the installed model; dead hidden units (all weights 0) get
	// small random weights.
	var w, adamM, adamV [P]float64
	m0 := textmap.Default
	for j := 0; j < H; j++ {
		dead := m0.W2[j] == 0
		for k := 0; k < I; k++ {
			w[j*I+k] = float64(m0.W1[j][k]) / 32
			if m0.W1[j][k] != 0 {
				dead = false
			}
		}
		w[b1+j] = float64(m0.B1[j]) / (127 * 32)
		w[w2+j] = float64(m0.W2[j]) / 8
		if dead {
			for k := 0; k < I; k++ {
				w[j*I+k] = r.NormFloat64() * .22
			}
			w[b1+j] = .1
			w[w2+j] = r.NormFloat64() * .2
		}
	}
	w[b2] = float64(m0.B2) / (127 * 8)
	evalLoss := func(ds []sample) float64 {
		loss, n := 0., 0
		for _, s := range ds {
			if s.skip {
				continue
			}
			_, z := forward(&w, &s.x)
			loss += max(z, 0) - z*s.target + math.Log1p(math.Exp(-math.Abs(z)))
			n++
		}
		return loss / float64(max(1, n))
	}
	report := func(tag string) {
		m := quant(&w)
		a, _ := json.Marshal(metrics(func(s sample) byte { return score(&m, s) }, validReal, 160, true))
		b, _ := json.Marshal(metrics(func(s sample) byte { return score(&m, s) }, synthValid, 160, true))
		inv := metrics(func(s sample) byte { return score(&m, s) }, validInv, 160, true)
		rot := metrics(func(s sample) byte { return score(&m, s) }, validRot, 160, true)
		fmt.Println(tag, "loss", evalLoss(valid), "real", string(a), "synthetic", string(b))
		fmt.Printf("%s inverted recall %.3f rotated recall %.3f\n", tag, inv["recall"], rot["recall"])
	}
	report("start")
	best := w
	// The choice: the least real false-positive rate at 160 with at least
	// minRecall real recall.
	fpr := func() (float64, float64) {
		m := quant(&w)
		mt := metrics(func(s sample) byte { return score(&m, s) }, validReal, 160, true)
		f, rc := mt["false_positive_rate"].(float64), mt["recall"].(float64)
		if *balanced {
			// The balanced error: half the misses and half the false alarms.
			return (f + 1 - rc) / 2, 1
		}
		return f, rc
	}
	bestLoss, _ := fpr()
	step := 0
	for epoch := 0; epoch < *epochs; epoch++ {
		r.Shuffle(len(train), func(i, j int) { train[i], train[j] = train[j], train[i] })
		for base := 0; base < len(train); base += 64 {
			var g [P]float64
			n := 0
			for _, s := range train[base:min(len(train), base+64)] {
				if s.skip {
					continue
				}
				n++
				h, z := forward(&w, &s.x)
				dz := 1/(1+math.Exp(-z)) - s.target
				g[b2] += dz
				for j, v := range h {
					g[w2+j] += dz * v
					if v <= 0 || v >= 1 {
						continue
					}
					d := dz * w[w2+j]
					g[b1+j] += d
					for k, x := range s.x {
						g[j*I+k] += d * x
					}
				}
			}
			if n == 0 {
				continue
			}
			step++
			lr := *lr0 * math.Sqrt(1-float64(epoch)/float64(*epochs+1))
			a, b := 1-math.Pow(.9, float64(step)), 1-math.Pow(.999, float64(step))
			for k := range w {
				v := g[k]/float64(n) + .00005*w[k]
				adamM[k] = .9*adamM[k] + .1*v
				adamV[k] = .999*adamV[k] + .001*v*v
				w[k] -= lr * (adamM[k] / a) / (math.Sqrt(adamV[k]/b) + 1e-8)
				if k < b1 {
					w[k] = min(3.95, max(-3.95, w[k]))
				} else if k >= w2 && k < b2 {
					w[k] = min(15.8, max(-15.8, w[k]))
				}
			}
		}
		if f, rc := fpr(); rc >= *minRecall && f < bestLoss {
			bestLoss, best = f, w
		}
		report(fmt.Sprint("epoch ", epoch+1))
	}
	if *last {
		best = w
	}
	w = best
	report("best")
	m := quant(&best)
	var buf bytes.Buffer
	fmt.Fprintln(&buf, "// Code generated by cmd/traintextmap; DO NOT EDIT.\npackage textmap\n\nvar Default = Model{")
	fmt.Fprintf(&buf, "W1: %#v,\nB1: %#v,\nW2: %#v,\nB2: %d,\n}\n", m.W1, m.B1, m.W2, m.B2)
	var sig [513]byte
	for i := range sig {
		sig[i] = byte(math.Round(255 / (1 + math.Exp(-float64(i-256)/32))))
	}
	fmt.Fprintf(&buf, "var sigmoid = %#v\n", sig)
	source, e := format.Source(buf.Bytes())
	must(e)
	must(os.WriteFile(*dest, source, 0644))
}

// drawShapes draws one to three icons into truth (antialiased by 4x4
// supersampling): a filled circle, a play triangle, a ring, a rounded plate,
// or a ring with a play triangle inside.
func drawShapes(truth *[4096]byte, r *rand.Rand) {
	for n := 1 + r.Intn(3); n > 0; n-- {
		size := 12 + r.Float64()*44
		cx, cy := 4+r.Float64()*56, 4+r.Float64()*56
		kind := r.Intn(5)
		th := 1.5 + r.Float64()*3
		plate := .35 + r.Float64()*.5
		inside := func(x, y float64) bool {
			dx, dy := x-cx, y-cy
			rad := size / 2
			d := math.Hypot(dx, dy)
			tri := func(s float64) bool {
				// Pointing right, its height s, centred.
				h := s
				u, v := dx+h/3, dy
				return u >= 0 && u <= h && math.Abs(v) <= (h-u)*0.577
			}
			switch kind {
			case 0:
				return d <= rad
			case 1:
				return tri(size)
			case 2:
				return d <= rad && d >= rad-th
			case 3:
				hx, hy, cr := rad, rad*plate, rad*.3
				qx, qy := max(0, math.Abs(dx)-(hx-cr)), max(0, math.Abs(dy)-(hy-cr))
				return math.Hypot(qx, qy) <= cr
			default:
				return d <= rad && d >= rad-th || tri(size*.45)
			}
		}
		for y := 0; y < 64; y++ {
			for x := 0; x < 64; x++ {
				c := 0
				for sy := 0; sy < 4; sy++ {
					for sx := 0; sx < 4; sx++ {
						if inside(float64(x)+(float64(sx)+.5)/4, float64(y)+(float64(sy)+.5)/4) {
							c++
						}
					}
				}
				if v := byte(c * 255 / 16); v > truth[y*64+x] {
					truth[y*64+x] = v
				}
			}
		}
	}
}
