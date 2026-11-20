// trainplannet trains the planner's network (docs/BSM4_BACKLOG.md, item
// 18) on cmd/planlog's records: will the full search split this node? The
// network is the text network's shape (internal/textmap: 32 inputs in
// [0, 127], 16 clipped-ReLU hidden, one output, int8 weights), so it runs
// on the same NEON and SSE2 kernels. The pictures are split by number:
// every seventh validates.
//
//	go run ./cmd/trainplannet -in plan.bin -out classic/bsm4_plannet_weights.go
package main

import (
	"bytes"
	"encoding/binary"
	"flag"
	"fmt"
	"go/format"
	"math"
	"math/rand"
	"os"
	"sort"
	"strconv"
	"strings"

	"github.com/svanichkin/Babe/classic"
	"github.com/svanichkin/Babe/internal/textmap"
)

const I, H = textmap.Inputs, textmap.Hidden
const P = I*H + H + H + 1
const b1 = I * H
const w2 = b1 + H
const b2 = w2 + H
const NF = classic.PlanFeatures
const recSize = 4 + 6 + 4*NF

type sample struct {
	x      [I]float64
	split  bool
	area   float64
	video  bool
	q      int
	pic    uint32
	logW   int
	logH   int
	rawVec [NF]float32
}

func main() {
	in := flag.String("in", "plan.bin", "cmd/planlog's records (comma-separated files)")
	out := flag.String("out", "", "generated Go weights (none: report only)")
	epochs := flag.Int("epochs", 20, "epochs")
	maxTrain := flag.Int("max", 2000000, "training samples at most (at random)")
	valIDs := flag.String("val", "", "comma-separated picture numbers also validating (a recording)")
	only := flag.String("only", "", "comma-separated picture numbers and ranges (a-b) kept (none: all)")
	flag.Parse()

	val := map[uint32]bool{}
	for _, f := range strings.Split(*valIDs, ",") {
		if v, err := strconv.Atoi(strings.TrimSpace(f)); err == nil {
			val[uint32(v)] = true
		}
	}
	keepID := func(id uint32) bool { return true }
	if *only != "" {
		type span struct{ a, b uint32 }
		var spans []span
		for _, f := range strings.Split(*only, ",") {
			a, b, ok := strings.Cut(strings.TrimSpace(f), "-")
			x, _ := strconv.Atoi(a)
			y := x
			if ok {
				y, _ = strconv.Atoi(b)
			}
			spans = append(spans, span{uint32(x), uint32(y)})
		}
		keepID = func(id uint32) bool {
			for _, s := range spans {
				if id >= s.a && id <= s.b {
					return true
				}
			}
			return false
		}
	}
	var data []byte
	for _, path := range strings.Split(*in, ",") {
		d, err := os.ReadFile(path)
		if err != nil {
			panic(err)
		}
		data = append(data, d...)
	}
	isVal := func(id uint32) bool { return id%7 == 3 || val[id] }
	// Thinned while read, so memory stays bounded.
	var nT, nV int
	for o := 0; o+recSize <= len(data); o += recSize {
		id := binary.LittleEndian.Uint32(data[o:])
		if keepID(id) {
			if isVal(id) {
				nV++
			} else {
				nT++
			}
		}
	}
	pT, pV := min(1, float64(*maxTrain)/float64(max(1, nT))), min(1, 400000/float64(max(1, nV)))
	thin := rand.New(rand.NewSource(7))
	var train, valid []sample
	for o := 0; o+recSize <= len(data); o += recSize {
		r := data[o : o+recSize]
		s := sample{pic: binary.LittleEndian.Uint32(r), q: int(r[4]), video: r[5] != 0, split: r[6]&1 != 0}
		if !keepID(s.pic) {
			continue
		}
		if p := pT; isVal(s.pic) && thin.Float64() >= pV || !isVal(s.pic) && thin.Float64() >= p {
			continue
		}
		s.logW, s.logH = int(r[7]), int(r[8])
		s.area = float64(int(1)<<s.logW) * float64(int(1)<<s.logH)
		for i := 0; i < NF; i++ {
			s.rawVec[i] = math.Float32frombits(binary.LittleEndian.Uint32(r[10+4*i:]))
		}
		if isVal(s.pic) {
			valid = append(valid, s)
		} else {
			train = append(train, s)
		}
	}
	data = nil
	rng := rand.New(rand.NewSource(18))
	fmt.Println("train", len(train), "validation", len(valid))

	// Each feature to [0, 1] by its 0.5% and 99.5% points on the training set.
	var lo, scale [NF]float64
	for k := 0; k < NF; k++ {
		v := make([]float64, 0, min(len(train), 200000))
		for i := 0; i < len(train) && len(v) < cap(v); i += max(1, len(train)/cap(v)) {
			v = append(v, float64(train[i].rawVec[k]))
		}
		sort.Float64s(v)
		a, b := v[len(v)/200], v[len(v)-1-len(v)/200]
		if b <= a {
			b = a + 1
		}
		lo[k], scale[k] = a, 1/(b-a)
	}
	norm := func(s *sample) {
		for k := 0; k < NF; k++ {
			s.x[k] = min(1, max(0, (float64(s.rawVec[k])-lo[k])*scale[k]))
		}
		// Inputs past NF stay 0 (video shows in the copy's error, feature 22).
		// Quantize as the coder will.
		for k := range s.x {
			s.x[k] = math.Round(s.x[k]*127) / 127
		}
	}
	for i := range train {
		norm(&train[i])
	}
	for i := range valid {
		norm(&valid[i])
	}
	splits := 0
	for _, s := range train {
		if s.split {
			splits++
		}
	}
	fmt.Printf("split %.1f%% of the training nodes\n", 100*float64(splits)/float64(len(train)))

	var w, am, av [P]float64
	for j := 0; j < H; j++ {
		for k := 0; k < I; k++ {
			w[j*I+k] = rng.NormFloat64() * .22
		}
		w[b1+j] = .1
		w[w2+j] = rng.NormFloat64() * .2
	}
	best, bestLoss, step := w, math.Inf(1), 0
	for epoch := 0; epoch < *epochs; epoch++ {
		rng.Shuffle(len(train), func(i, j int) { train[i], train[j] = train[j], train[i] })
		for base := 0; base < len(train); base += 256 {
			var g [P]float64
			batch := train[base:min(len(train), base+256)]
			for i := range batch {
				s := &batch[i]
				h, z := forward(&w, &s.x)
				t := 0.0
				if s.split {
					t = 1
				}
				dz := 1/(1+math.Exp(-z)) - t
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
			step++
			lr := .002 * math.Sqrt(1-float64(epoch)/float64(*epochs+1))
			a, b := 1-math.Pow(.9, float64(step)), 1-math.Pow(.999, float64(step))
			for k := range w {
				v := g[k]/float64(len(batch)) + .00002*w[k]
				am[k] = .9*am[k] + .1*v
				av[k] = .999*av[k] + .001*v*v
				w[k] -= lr * (am[k] / a) / (math.Sqrt(av[k]/b) + 1e-8)
				if k < b1 {
					w[k] = min(3.95, max(-3.95, w[k]))
				} else if k >= w2 && k < b2 {
					w[k] = min(15.8, max(-15.8, w[k]))
				}
			}
		}
		loss := 0.0
		for i := range valid {
			_, z := forward(&w, &valid[i].x)
			t := 0.0
			if valid[i].split {
				t = 1
			}
			loss += max(z, 0) - z*t + math.Log1p(math.Exp(-math.Abs(z)))
		}
		loss /= float64(max(1, len(valid)))
		if loss < bestLoss {
			bestLoss, best = loss, w
		}
		fmt.Printf("epoch %d validation loss %.4f\n", epoch+1, loss)
	}

	m := quant(&best)
	// What skipping the search below a score would do on the validation
	// set: the share of leaves skipped (time saved) and of split nodes
	// skipped (bytes lost), by count and by area.
	fmt.Println("threshold  leaves skipped  splits skipped  (by area: leaves, splits)")
	for _, t := range []int{8, 16, 24, 32, 48, 64, 96, 128} {
		var nl, ns, sl, ss, al, as, asl, ass float64
		for _, s := range valid {
			skip := int(m.Score(in8(&s.x))) < t
			if s.split {
				ns++
				as += s.area
				if skip {
					ss++
					ass += s.area
				}
			} else {
				nl++
				al += s.area
				if skip {
					sl++
					asl += s.area
				}
			}
		}
		fmt.Printf("%9d  %13.1f%%  %13.2f%%  (%.1f%%, %.2f%%)\n", t, 100*sl/max(1, nl), 100*ss/max(1, ns), 100*asl/max(1, al), 100*ass/max(1, as))
	}
	if *out == "" {
		return
	}
	var buf bytes.Buffer
	fmt.Fprint(&buf, "// Code generated by cmd/trainplannet; DO NOT EDIT.\n\npackage classic\n\nimport \"github.com/svanichkin/Babe/internal/textmap\"\n\n")
	fmt.Fprintf(&buf, "// planNet tells whether the planner's full search will split a node.\nvar planNet = textmap.Model{\nW1: %#v,\nB1: %#v,\nW2: %#v,\nB2: %d,\n}\n\n", m.W1, m.B1, m.W2, m.B2)
	var l32, s32 [NF]float32
	for k := range lo {
		l32[k], s32[k] = float32(lo[k]), float32(scale[k]*127)
	}
	fmt.Fprintf(&buf, "// planNorm maps feature k to an input: (f - lo) * scale, clamped to [0, 127].\nvar planNormLo = %#v\n\nvar planNormScale = %#v\n", l32, s32)
	src, err := format.Source(buf.Bytes())
	if err != nil {
		panic(err)
	}
	if err := os.WriteFile(*out, src, 0o644); err != nil {
		panic(err)
	}
}

func in8(x *[I]float64) *[I]int8 {
	var v [I]int8
	for k, f := range x {
		v[k] = int8(math.Round(f * 127))
	}
	return &v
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
