// Train the patch classifier on rendered text/graphics and held-out photo crops.
package main

import (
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
	"io/fs"
	"math"
	"math/rand"
	"os"
	"path/filepath"
	"sort"
	"strings"
)

const I, H = textmap.Inputs, textmap.Hidden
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
		if kind >= 2 { // text or simple line graphics, both useful to the screen coder
			if kind == 5 {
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
				} else if count > 0 {
					continue
				}
				f := textmap.Input(cells, 8, 8, cx, cy)
				s := sample{target: target, skip: cells[cy*8+cx].Skip}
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
				s := sample{skip: cells[y*8+x].Skip}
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
func main() {
	root := flag.String("photos", "dataset/kodak", "Kodak directory (1-16 train, 17-24 validation)")
	bank := flag.String("masks", "/tmp/babe-textnn-data", "mask directory")
	dest := flag.String("out", "internal/textmap/weights.go", "Go model")
	report := flag.String("report", "/tmp/babe-textnn-training.json", "metrics JSON")
	local := flag.String("local", "", "comma-separated local image directories")
	hardScenes := flag.Int("hard", 0, "number of extra high-detail photo crops for training")
	augment := flag.Bool("augment", false, "blur, attenuate and add noise to synthetic strokes")
	epochs := flag.Int("epochs", 35, "epochs")
	flag.Parse()
	trainPhotos, validPhotos := loadPhotos(*root, false), loadPhotos(*root, true)
	var localCounts [3]int
	var testPhotos []photo
	if *local != "" {
		local := loadLocal(strings.Split(*local, ","))
		for i := range local {
			localCounts[i] = len(local[i])
		}
		trainPhotos = append(trainPhotos, local[0]...)
		validPhotos = append(validPhotos, local[1]...)
		testPhotos = local[2]
	}
	train := data(trainPhotos, filepath.Join(*bank, "train.masks"), false, 3000, *augment)
	train = append(train, hardPhotoNegatives(trainPhotos, *hardScenes)...)
	valid := data(validPhotos, filepath.Join(*bank, "valid.masks"), true, 900, *augment)
	fmt.Println("train", len(train), "validation", len(valid))
	r := rand.New(rand.NewSource(513))
	var w, adamM, adamV [P]float64
	for j := 0; j < H; j++ {
		for k := 0; k < I; k++ {
			w[j*I+k] = r.NormFloat64() * .22
		}
		w[b1+j] = .1
		w[w2+j] = r.NormFloat64() * .2
	}
	var best [P]float64
	bestLoss := math.Inf(1)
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
			lr := .002 * math.Sqrt(1-float64(epoch)/float64(*epochs+1))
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
		loss := 0.
		n := 0
		for _, s := range valid {
			if s.skip {
				continue
			}
			_, z := forward(&w, &s.x)
			loss += max(z, 0) - z*s.target + math.Log1p(math.Exp(-math.Abs(z)))
			n++
		}
		loss /= float64(n)
		if loss < bestLoss {
			bestLoss = loss
			best = w
		}
		if epoch%5 == 0 || epoch == *epochs-1 {
			m := quant(&w)
			b, _ := json.Marshal(metrics(func(s sample) byte { return score(&m, s) }, valid, 160, true))
			fmt.Println("epoch", epoch+1, "loss", loss, string(b))
		}
	}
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
	var rows []map[string]any
	for _, t := range []int{128, 160, 192, 224} {
		rows = append(rows, metrics(func(s sample) byte { return score(&m, s) }, valid, t, true))
	}
	var testResults []map[string]any
	if len(testPhotos) > 0 {
		test := data(testPhotos, filepath.Join(*bank, "valid.masks"), true, 900, *augment)
		for _, t := range []int{128, 160, 192, 224} {
			previous := metrics(func(s sample) byte { return score(&baseline16, s) }, test, t, true)
			previous["model"] = "previous_16"
			testResults = append(testResults, previous)
			old := metrics(baselineScore, test, t, true)
			old["model"] = "previous_32"
			now := metrics(func(s sample) byte { return score(&m, s) }, test, t, true)
			now["model"] = "new_16"
			testResults = append(testResults, old, now)
		}
	}
	result := map[string]any{"test_metrics": testResults, "augment": *augment, "hard_negative_photo_crops": *hardScenes, "test_note": "held-out input-image hashes with synthetically rendered strokes; existing unlabelled real screenshot text excluded from negative examples; valid fonts reused", "seed": 20261117, "training_samples": len(train), "validation_samples": len(valid), "epochs": *epochs, "validation_loss": bestLoss, "validation": "synthetic overlay labels; held-out fonts and source-image hashes, including Kodak 17-24 and local images; not real-world text annotations", "local_image_counts": localCounts, "metrics": rows}
	b, e := json.MarshalIndent(result, "", "  ")
	must(e)
	must(os.WriteFile(*report, b, 0644))
}
