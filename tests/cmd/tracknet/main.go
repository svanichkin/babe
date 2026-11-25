// tracknet: a network that says whether two 8 x 8 blocks are the same
// block, taught on tracks (private recordings stay out of the repository: only weights and tables).
//
//	tracknet pairs OUT FROM TO file.frames...  pairs of the frames [FROM, TO)
//	tracknet train OUT.weights TRAIN.pairs... -- CHECK.pairs...
//	tracknet tune OUT.txt BASE.txt TRAIN.pairs... -- CHECK.pairs...
//	tracknet points OUT FROM TO file.frames...  pairs of rigidly tracked points
//	VIS=1 tracknet points ...                    the same by what the eye sees
//	tracknet train32 OUT.bin TRAIN.pairs... -- CHECK.pairs...  a 32-bit hash
//
// points: a point on every 8 x 8 block follows its best shift every frame
// (the least luma error near where it was, or near where its speed, up to
// 8 a frame, takes it when clearly better there), with no threshold; it
// ends off the picture, lost (the best shift's mean error beyond LOST, 12),
// or jumping (tracked back from where it went it does not come back within
// a pixel). Against the drift of whole-pixel steps a point keeps an anchor,
// its block when it began: each frame its place is set within a pixel of
// the step by the anchor; when the anchor is no longer found there (mean
// luma error beyond ANCHOR, 8) the block there becomes the new anchor. The
// anchors in turn are the point's chain of changes. New points every 4 frames where none
// are. The same: a point's block now and earlier (up to 64 frames back; the
// unchanged ones seldom); not: another point's block (looking alike: left out).
//
// tune goes on teaching pyr's 12-bit hash (BASE: its weights as
// region_hash_weights.go writes them): the same pair within 1 bit, the
// others further; a step moves weight between two inputs of a neuron (the
// sum stays 0, as scripts/pyr/train_hash.py), kept when the error falls.
//
// A track: a block of frame n found in frame n-1 shifted (up to R, within
// pyr's threshold t) goes on its source's track; a track keeps a state when
// the block differs (beyond t) from all its states. A pair: a block and
// another state of its track (the same), or a state of a neighbour's or a
// random track (not). Features: Y 8 x 8, Cb and Cr 4 x 4 (96 bytes).
// The network: 96 -> 32 (tanh) -> 16; the same when the distance is below 1.
package main

import (
	"bufio"
	"encoding/binary"
	"fmt"
	"io"
	"math"
	"math/bits"
	"math/rand"
	"image"
	"image/color"
	"image/png"
	"os"
	"path/filepath"
	"regexp"
	"sort"
	"strconv"
	"strings"
)

const (
	B     = 8
	F     = 96
	Hid   = 32
	Emb   = 16
	State = 3 * B * B
)

var W, H, T, peak int

type plane3 [3][]byte
type blk [State]byte

func delta(a, b byte) int {
	if a > b {
		return int(a - b)
	}
	return int(b - a)
}
func abs(v int) int {
	if v < 0 {
		return -v
	}
	return v
}
func get(p plane3, x, y int) (b blk) {
	for k := 0; k < 3; k++ {
		for j := 0; j < B; j++ {
			copy(b[k*B*B+j*B:][:B], p[k][(y+j)*W+x:][:B])
		}
	}
	return
}
func match(a, b *blk) bool {
	for k := 0; k < 3; k++ {
		for y := 0; y < B; y += 4 {
			for x := 0; x < B; x += 4 {
				sum := 0
				for j := 0; j < 4; j++ {
					o := k*B*B + (y+j)*B + x
					for i := 0; i < 4; i++ {
						e := delta(a[o+i], b[o+i])
						if e > peak {
							return false
						}
						sum += e
					}
				}
				if sum > T*16 {
					return false
				}
			}
		}
	}
	return true
}

// Features is a block's network input: Y 8 x 8, then Cb and Cr 4 x 4.
func Features(b *blk) (f [F]byte) {
	copy(f[:64], b[:64])
	for k := 1; k < 3; k++ {
		for y := 0; y < 4; y++ {
			for x := 0; x < 4; x++ {
				o := k*64 + 2*y*8 + 2*x
				f[64+(k-1)*16+4*y+x] = byte((int(b[o]) + int(b[o+1]) + int(b[o+8]) + int(b[o+9]) + 2) / 4)
			}
		}
	}
	return
}

func readFrames(path string, from, to int, each func(n int, p plane3)) {
	f, err := os.Open(path)
	if err != nil {
		panic(err)
	}
	defer f.Close()
	r := bufio.NewReaderSize(f, 1<<20)
	var hdr [4]byte
	for n := 0; n < to; n++ {
		if _, err := io.ReadFull(r, hdr[:]); err != nil {
			return
		}
		W, H = int(binary.LittleEndian.Uint16(hdr[:])), int(binary.LittleEndian.Uint16(hdr[2:]))
		raw := make([]byte, 3*W*H)
		if _, err := io.ReadFull(r, raw); err != nil {
			return
		}
		if n < from {
			continue
		}
		var p plane3
		for k := range p {
			p[k] = make([]byte, W*H)
		}
		for i := 0; i < W*H; i++ {
			p[0][i], p[1][i], p[2][i] = raw[3*i], raw[3*i+1], raw[3*i+2]
		}
		each(n, p)
	}
}

type track struct {
	states []blk
	where  []string // where and when each state was made
}

// pairs writes (a, b, same) of the frames [from, to) of each file.
func pairs(out string, from, to int, files []string) {
	f, err := os.Create(out)
	if err != nil {
		panic(err)
	}
	w := bufio.NewWriter(f)
	rng := rand.New(rand.NewSource(1))
	R, maxStates := 8, 64
	var nPos, nNeg int
	for _, path := range files {
		var tracks []*track
		var trackOf, stateOf []int
		var prev plane3
		readFrames(path, from, to, func(n int, cur plane3) {
			bw, bh := W/B, H/B
			nb := bw * bh
			if prev[0] == nil {
				trackOf, stateOf = make([]int, nb), make([]int, nb)
				for i := range nb {
					b := get(cur, i%bw*B, i/bw*B)
					tracks = append(tracks, &track{states: []blk{b}, where: []string{fmt.Sprintf("f%d (%d,%d) first", n, i%bw*B, i/bw*B)}})
					trackOf[i] = len(tracks) - 1
				}
				prev = cur
				return
			}
			nTrack, nState := append([]int(nil), trackOf...), append([]int(nil), stateOf...)
			emit := func(a, b *blk, same bool) {
				fa, fb := Features(a), Features(b)
				w.Write(fa[:])
				w.Write(fb[:])
				if same {
					w.WriteByte(1)
					nPos++
				} else {
					w.WriteByte(0)
					nNeg++
				}
			}
			for bi := range nb {
				x, y := bi%bw*B, bi/bw*B
				c := get(cur, x, y)
				old := get(prev, x, y)
				if match(&c, &old) {
					continue
				}
				// A shifted copy of the frame before: its source's track.
				ot, os := -1, 0
			search:
				for d := 1; d <= R; d++ {
					for dy := -d; dy <= d; dy++ {
						for dx := -d; dx <= d; dx++ {
							if max(abs(dx), abs(dy)) != d {
								continue
							}
							sx, sy := x+dx, y+dy
							if sx < 0 || sy < 0 || sx+B > W || sy+B > H {
								continue
							}
							s := get(prev, sx, sy)
							if match(&c, &s) {
								sb := min(bh-1, (sy+B/2)/B)*bw + min(bw-1, (sx+B/2)/B)
								ot, os = trackOf[sb], stateOf[sb]
								break search
							}
						}
					}
				}
				if ot < 0 {
					// Lost: a new track.
					tracks = append(tracks, &track{states: []blk{c}, where: []string{fmt.Sprintf("f%d (%d,%d) lost: new track", n, x, y)}})
					nTrack[bi], nState[bi] = len(tracks)-1, 0
					continue
				}
				tr := tracks[ot]
				found := -1
				if match(&c, &tr.states[os]) {
					found = os
				} else {
					for s := range tr.states {
						if match(&c, &tr.states[s]) {
							found = s
							break
						}
					}
				}
				if found < 0 && len(tr.states) < maxStates {
					tr.states = append(tr.states, c)
					tr.where = append(tr.where, fmt.Sprintf("f%d (%d,%d) from state %d", n, x, y, os))
					found = len(tr.states) - 1
				} else if found < 0 {
					found = os
				}
				nTrack[bi], nState[bi] = ot, found
				// The same: another state of its track (the strongly changed too).
				if len(tr.states) > 1 {
					s := rng.Intn(len(tr.states) - 1)
					if s >= found {
						s++
					}
					emit(&c, &tr.states[s], true)
					// Not: a neighbour's track (the hard case), or any track.
					var t2 int
					if rng.Intn(2) == 0 {
						nx := min(bw-1, max(0, bi%bw+rng.Intn(5)-2))
						ny := min(bh-1, max(0, bi/bw+rng.Intn(5)-2))
						t2 = trackOf[ny*bw+nx]
					} else {
						t2 = rng.Intn(len(tracks))
					}
					if t2 != ot {
						o := tracks[t2]
						emit(&c, &o.states[rng.Intn(len(o.states))], false)
					}
				}
			}
			trackOf, stateOf, prev = nTrack, nState, cur
		})
		fmt.Fprintf(os.Stderr, "%s frames %d-%d: %d tracks; pairs so far %d same, %d not\n", path, from, to, len(tracks), nPos, nNeg)
		if dir := os.Getenv("SHOW"); dir != "" {
			// The tracks with the most states: their states in the order made.
			order := make([]int, len(tracks))
			for i := range order {
				order[i] = i
			}
			sort.Slice(order, func(a, b int) bool { return len(tracks[order[a]].states) > len(tracks[order[b]].states) })
			for _, t := range order[:6] {
				name := filepath.Join(dir, fmt.Sprintf("oldtrack_%s_%d.png", filepath.Base(path), t))
				saveStrip(name, tracks[t].states)
				fmt.Printf("%s: %d states\n", name, len(tracks[t].states))
				for i, wh := range tracks[t].where {
					fmt.Printf("  state %2d: %s\n", i, wh)
				}
			}
		}
	}
	w.Flush()
	f.Close()
}

// Net is the embedding: 96 -> 32 (tanh) -> 16.
type Net struct {
	W1 [Hid][F]float32
	B1 [Hid]float32
	W2 [Emb][Hid]float32
	B2 [Emb]float32
}

func input(f []byte) (x [F]float32) {
	for i, v := range f {
		x[i] = (float32(v) - 128) / 64
	}
	return
}

func (n *Net) Embed(x *[F]float32, h *[Hid]float32) (e [Emb]float32) {
	for j := range Hid {
		s := n.B1[j]
		for i, v := range x {
			s += n.W1[j][i] * v
		}
		h[j] = float32(math.Tanh(float64(s)))
	}
	for k := range Emb {
		s := n.B2[k]
		for j, v := range h {
			s += n.W2[k][j] * v
		}
		e[k] = s
	}
	return
}

func dist(a, b *[Emb]float32) float32 {
	s := float32(0)
	for i := range a {
		d := a[i] - b[i]
		s += d * d
	}
	return float32(math.Sqrt(float64(s)))
}

type pair struct {
	a, b  [F]byte
	same  bool
	label byte // 1 the same, 0 another block, 2 the same point changed so the eye sees it
}

func load(paths []string) (ps []pair) {
	for _, p := range paths {
		data, err := os.ReadFile(p)
		if err != nil {
			panic(err)
		}
		for len(data) >= 2*F+1 {
			var q pair
			copy(q.a[:], data[:F])
			copy(q.b[:], data[F:2*F])
			q.same = data[2*F] == 1
			q.label = data[2*F]
			ps = append(ps, q)
			data = data[2*F+1:]
		}
	}
	return
}

const margin = 2

func check(n *Net, ps []pair) (tp, tn float64) {
	var pos, neg, okP, okN int
	var h [Hid]float32
	for _, p := range ps {
		xa, xb := input(p.a[:]), input(p.b[:])
		ea := n.Embed(&xa, &h)
		eb := n.Embed(&xb, &h)
		same := dist(&ea, &eb) < 1
		if p.same {
			pos++
			if same {
				okP++
			}
		} else {
			neg++
			if !same {
				okN++
			}
		}
	}
	return float64(okP) / float64(max(1, pos)), float64(okN) / float64(max(1, neg))
}

// train fits the network by Adam on a contrastive loss: the same pulled
// together, the others pushed past the margin.
func train(out string, trainPaths, checkPaths []string) {
	ps := load(trainPaths)
	cs := load(checkPaths)
	var pos, neg []pair
	for _, p := range ps {
		if p.same {
			pos = append(pos, p)
		} else {
			neg = append(neg, p)
		}
	}
	fmt.Printf("train: %d same, %d not; check: %d pairs\n", len(pos), len(neg), len(cs))
	rng := rand.New(rand.NewSource(7))
	n := new(Net)
	for j := range Hid {
		for i := range F {
			n.W1[j][i] = float32(rng.NormFloat64() / math.Sqrt(F))
		}
	}
	for k := range Emb {
		for j := range Hid {
			n.W2[k][j] = float32(rng.NormFloat64() / math.Sqrt(Hid))
		}
	}
	params := func(n *Net) []float32 {
		var s []float32
		for j := range Hid {
			s = append(s, n.W1[j][:]...)
		}
		s = append(s, n.B1[:]...)
		for k := range Emb {
			s = append(s, n.W2[k][:]...)
		}
		return append(s, n.B2[:]...)
	}
	set := func(n *Net, s []float32) {
		for j := range Hid {
			s = s[copy(n.W1[j][:], s):]
		}
		s = s[copy(n.B1[:], s):]
		for k := range Emb {
			s = s[copy(n.W2[k][:], s):]
		}
		copy(n.B2[:], s)
	}
	np := len(params(n))
	m, v := make([]float32, np), make([]float32, np)
	lr, b1, b2 := 0.003, 0.9, 0.999
	step := 0
	epochs, _ := strconv.Atoi(os.Getenv("EPOCHS"))
	if epochs == 0 {
		epochs = 6
	}
	batch := 256
	steps := epochs * 2 * min(len(pos), len(neg)) / batch
	for it := 0; it < steps; it++ {
		g := new(Net)
		loss := 0.0
		for bi := 0; bi < batch; bi++ {
			var p pair
			if bi&1 == 0 {
				p = pos[rng.Intn(len(pos))]
			} else {
				p = neg[rng.Intn(len(neg))]
			}
			xa, xb := input(p.a[:]), input(p.b[:])
			var ha, hb [Hid]float32
			ea, eb := n.Embed(&xa, &ha), n.Embed(&xb, &hb)
			d := dist(&ea, &eb)
			var de [Emb]float32 // dL/dea; dL/deb = -de
			if p.same {
				loss += float64(d * d)
				for k := range de {
					de[k] = 2 * (ea[k] - eb[k])
				}
			} else if d < margin {
				loss += float64((margin - d) * (margin - d))
				c := -2 * (margin - d) / max(d, 1e-6)
				for k := range de {
					de[k] = c * (ea[k] - eb[k])
				}
			} else {
				continue
			}
			for side := 0; side < 2; side++ {
				x, h, sg := &xa, &ha, float32(1)
				if side == 1 {
					x, h, sg = &xb, &hb, -1
				}
				var dh [Hid]float32
				for k := range Emb {
					gk := sg * de[k]
					g.B2[k] += gk
					for j := range Hid {
						g.W2[k][j] += gk * h[j]
						dh[j] += gk * n.W2[k][j]
					}
				}
				for j := range Hid {
					dz := dh[j] * (1 - h[j]*h[j])
					g.B1[j] += dz
					for i := range F {
						g.W1[j][i] += dz * x[i]
					}
				}
			}
		}
		step++
		w, gr := params(n), params(g)
		c1, c2 := 1-math.Pow(b1, float64(step)), 1-math.Pow(b2, float64(step))
		for i := range w {
			gi := gr[i] / float32(batch)
			m[i] = float32(b1)*m[i] + float32(1-b1)*gi
			v[i] = float32(b2)*v[i] + float32(1-b2)*gi*gi
			w[i] -= float32(lr) * (m[i] / float32(c1)) / (float32(math.Sqrt(float64(v[i]/float32(c2)))) + 1e-8)
		}
		set(n, w)
		if it%2000 == 0 || it == steps-1 {
			tp, tn := check(n, cs)
			fmt.Printf("step %d/%d loss %.3f; check: the same said same %.1f%%, the others said not %.1f%%\n", it, steps, loss/float64(batch), 100*tp, 100*tn)
		}
	}
	f, err := os.Create(out)
	if err != nil {
		panic(err)
	}
	binary.Write(f, binary.LittleEndian, n)
	f.Close()
}

func main() {
	q := 20
	if v, err := strconv.Atoi(os.Getenv("Q")); err == nil {
		q = v
	}
	T = max(4, (100-q)*16/100)
	peak = max(8, 2*T)
	switch os.Args[1] {
	case "pairs":
		from, _ := strconv.Atoi(os.Args[3])
		to, _ := strconv.Atoi(os.Args[4])
		pairs(os.Args[2], from, to, os.Args[5:])
	case "points":
		from, _ := strconv.Atoi(os.Args[3])
		to, _ := strconv.Atoi(os.Args[4])
		points(os.Args[2], from, to, os.Args[5:])
	case "eval32":
		var n Hash32
		f, err := os.Open(os.Args[2])
		if err != nil {
			panic(err)
		}
		binary.Read(f, binary.LittleEndian, &n)
		f.Close()
		for _, label := range []byte{1, 2, 0} {
			var ps []pair
			for _, p := range relabel(load(os.Args[3:])) {
				if p.label == label {
					ps = append(ps, p)
				}
			}
			name := map[byte]string{1: "the same under the noise", 2: "the same point, changed (the eye sees it)", 0: "another point's block"}[label]
			fmt.Printf("%s (%d pairs), within r bits:", name, len(ps))
			for r := 0; r <= 4; r++ {
				in := 0
				for _, p := range ps {
					if bits.OnesCount32(n.bits(p.a[:])^n.bits(p.b[:])) <= r {
						in++
					}
				}
				fmt.Printf(" r%d %.1f%%", r, 100*float64(in)/float64(max(1, len(ps))))
			}
			fmt.Println()
		}
		// The same pairs, one side under another light.
		rng := rand.New(rand.NewSource(5))
		var ps []pair
		for _, p := range relabel(load(os.Args[3:])) {
			if p.label == 1 {
				p.b = lit(p.b, rng)
				ps = append(ps, p)
			}
		}
		fmt.Printf("the same under another light (%d pairs), within r bits:", len(ps))
		for r := 0; r <= 4; r++ {
			in := 0
			for _, p := range ps {
				if bits.OnesCount32(n.bits(p.a[:])^n.bits(p.b[:])) <= r {
					in++
				}
			}
			fmt.Printf(" r%d %.1f%%", r, 100*float64(in)/float64(max(1, len(ps))))
		}
		fmt.Println()
	case "train32":
		var tr, ck []string
		dst := &tr
		for _, a := range os.Args[3:] {
			if a == "--" {
				dst = &ck
				continue
			}
			*dst = append(*dst, a)
		}
		train32(os.Args[2], tr, ck)
	case "tune":
		var tr, ck []string
		dst := &tr
		for _, a := range os.Args[4:] {
			if a == "--" {
				dst = &ck
				continue
			}
			*dst = append(*dst, a)
		}
		tune(os.Args[2], os.Args[3], tr, ck)
	case "train":
		var tr, ck []string
		dst := &tr
		for _, a := range os.Args[3:] {
			if a == "--" {
				dst = &ck
				continue
			}
			*dst = append(*dst, a)
		}
		train(os.Args[2], tr, ck)
	}
}

type hashW [12][16]int

func readHash(path string) (w hashW) {
	text, err := os.ReadFile(path)
	if err != nil {
		panic(err)
	}
	rows := regexp.MustCompile(`\{([0-9, ]+)\}`).FindAllStringSubmatch(string(text), -1)
	if len(rows) != 12 {
		panic("hash: 12 rows expected")
	}
	for i, r := range rows {
		for j, v := range regexp.MustCompile(`\d+`).FindAllString(r[1], -1) {
			n, _ := strconv.Atoi(v)
			w[i][j] = n - 128
		}
	}
	return
}

func writeHash(path string, w hashW) {
	var b strings.Builder
	b.WriteString("// Code generated by scripts/pyr/train_hash.py. DO NOT EDIT.\npackage pyr\n\nvar regionHashWeights = [12][16]uint8{\n")
	for _, n := range w {
		b.WriteString("\t{")
		for j, v := range n {
			if j > 0 {
				b.WriteString(", ")
			}
			b.WriteString(strconv.Itoa(v + 128))
		}
		b.WriteString("},\n")
	}
	b.WriteString("}\n")
	if err := os.WriteFile(path, []byte(b.String()), 0o644); err != nil {
		panic(err)
	}
}

// hashInput is regionHash's input for an 8 x 8 block: the luma's 2 x 2 means,
// flat below a contrast of 12.
func hashInput(f []byte) (in [16]int) {
	lo, hi := 255, 0
	for y := 0; y < 4; y++ {
		for x := 0; x < 4; x++ {
			o := 2*y*8 + 2*x
			v := (int(f[o]) + int(f[o+1]) + int(f[o+8]) + int(f[o+9]) + 2) / 4
			in[4*y+x] = v - 128
			lo, hi = min(lo, v), max(hi, v)
		}
	}
	if hi-lo < 12 {
		in = [16]int{-128, -128, -128, -128, -128, -128, -128, -128, -128, -128, -128, -128, -128, -128, -128, -128}
	}
	return
}

type hpair struct {
	a, b [16]int
	same bool
}

func hpairs(paths []string) (ps []hpair) {
	for _, p := range load(paths) {
		ps = append(ps, hpair{hashInput(p.a[:]), hashInput(p.b[:]), p.same})
	}
	return
}

func neuronBit(w *[16]int, in *[16]int) uint16 {
	s := 0
	for j, v := range w {
		s += v * in[j]
	}
	if s >= 0 {
		return 1
	}
	return 0
}

// hashErr is the balanced error: the same further than 1 bit, the others within 1.
func hashErr(w *hashW, ps []hpair) (sameFar, otherNear float64) {
	var ns, no, sf, on int
	for i := range ps {
		var ha, hb uint16
		for k := range w {
			ha |= neuronBit(&w[k], &ps[i].a) << k
			hb |= neuronBit(&w[k], &ps[i].b) << k
		}
		near := bits.OnesCount16(ha^hb) <= 1
		if ps[i].same {
			ns++
			if !near {
				sf++
			}
		} else {
			no++
			if near {
				on++
			}
		}
	}
	return float64(sf) / float64(max(1, ns)), float64(on) / float64(max(1, no))
}

func tune(out, base string, trainPaths, checkPaths []string) {
	w := readHash(base)
	all := hpairs(trainPaths)
	cs := hpairs(checkPaths)
	rng := rand.New(rand.NewSource(11))
	rng.Shuffle(len(all), func(i, j int) { all[i], all[j] = all[j], all[i] })
	ps := all[:min(len(all), 120000)]
	report := func(label string) {
		a, b := hashErr(&w, ps)
		c, d := hashErr(&w, cs)
		fmt.Printf("%s: train: the same further than 1 bit %.1f%%, the others within 1 bit %.1f%%; check: %.1f%%, %.1f%%\n", label, 100*a, 100*b, 100*c, 100*d)
	}
	report("before (v1)")
	// Each pair's bits per neuron, so a step re-counts one neuron only.
	n := len(ps)
	bitA, bitB := make([][]uint16, 12), make([][]uint16, 12)
	ham := make([]int, n)
	for k := range w {
		bitA[k], bitB[k] = make([]uint16, n), make([]uint16, n)
		for i := range ps {
			bitA[k][i], bitB[k][i] = neuronBit(&w[k], &ps[i].a), neuronBit(&w[k], &ps[i].b)
			ham[i] += int(bitA[k][i] ^ bitB[k][i])
		}
	}
	var ns, no int
	for _, p := range ps {
		if p.same {
			ns++
		} else {
			no++
		}
	}
	errOf := func(k int, na, nb []uint16) float64 {
		sf, on := 0, 0
		for i := range ps {
			h := ham[i] - int(bitA[k][i]^bitB[k][i]) + int(na[i]^nb[i])
			if ps[i].same {
				if h > 1 {
					sf++
				}
			} else if h <= 1 {
				on++
			}
		}
		return (float64(sf)/float64(ns) + float64(on)/float64(no)) / 2
	}
	cur := errOf(0, bitA[0], bitB[0])
	na, nb := make([]uint16, n), make([]uint16, n)
	rounds, _ := strconv.Atoi(os.Getenv("ROUNDS"))
	if rounds == 0 {
		rounds = 4
	}
	for r := 0; r < rounds; r++ {
		for k := range w {
			for t := 0; t < 150; t++ {
				a, b := rng.Intn(16), rng.Intn(16)
				if a == b {
					continue
				}
				step := []int{-3, -1, 1, 3}[rng.Intn(4)]
				trial := w[k]
				trial[a] += step
				trial[b] -= step
				if abs(trial[a]) > 63 || abs(trial[b]) > 63 {
					continue
				}
				for i := range ps {
					na[i], nb[i] = neuronBit(&trial, &ps[i].a), neuronBit(&trial, &ps[i].b)
				}
				if e := errOf(k, na, nb); e < cur {
					cur = e
					w[k] = trial
					for i := range ps {
						ham[i] += int(na[i]^nb[i]) - int(bitA[k][i]^bitB[k][i])
					}
					bitA[k], na = na, bitA[k]
					bitB[k], nb = nb, bitB[k]
				}
			}
		}
		report(fmt.Sprintf("round %d", r+1))
	}
	writeHash(out, w)
}

type point struct {
	x, y, vx, vy int
	born         int
	hist         []blk // its blocks, oldest first (up to 64)
	path         []image.Point
	all          []blk // every block (SHOW only, first 96)
	anchor       blk
	anchors      []blk // the anchors in turn (SHOW only)
	anchorAt     []int // the frame each anchor began
}

// anchorSAD is the luma error of the block at (x, y) of p against a.
func anchorSAD(p plane3, x, y int, a *blk, limit int) int {
	s := 0
	for j := 0; j < B; j++ {
		row := p[0][(y+j)*W+x:][:B]
		for i, v := range row {
			s += delta(v, a[j*B+i])
		}
		if s > limit {
			return s
		}
	}
	return s
}

func lumaSAD(a plane3, ax, ay int, b plane3, bx, by, limit int) int {
	s := 0
	for j := 0; j < B; j++ {
		l := a[0][(ay+j)*W+ax:][:B]
		r := b[0][(by+j)*W+bx:][:B]
		for i, v := range l {
			s += delta(v, r[i])
		}
		if s > limit {
			return s
		}
	}
	return s
}

func points(out string, from, to int, files []string) {
	f, err := os.Create(out)
	if err != nil {
		panic(err)
	}
	w := bufio.NewWriter(f)
	rng := rand.New(rand.NewSource(3))
	const S, keep = 4, 64
	lost := 12
	anchorMax := 8
	if v, err := strconv.Atoi(os.Getenv("ANCHOR")); err == nil {
		anchorMax = v
	}
	var anchorMoves, anchorNew int
	if v, err := strconv.Atoi(os.Getenv("LOST")); err == nil {
		lost = v
	}
	var nPos, nNeg, nPosHard int
	show := os.Getenv("SHOW") != ""
	vis := os.Getenv("VIS") == "1" // labels by what the eye sees (vispairs)
	var shown []*point // the points ended or alive, for SHOW
	emit := func(a, b *blk, same bool) {
		fa, fb := Features(a), Features(b)
		w.Write(fa[:])
		w.Write(fb[:])
		if same {
			w.WriteByte(1)
			nPos++
		} else {
			w.WriteByte(0)
			nNeg++
		}
	}
	// emitLabel writes a pair labelled 2: the same point changed so the eye sees it (not the same).
	emitLabel := func(a, b *blk, label byte) {
		fa, fb := Features(a), Features(b)
		w.Write(fa[:])
		w.Write(fb[:])
		w.WriteByte(label)
		nNeg++
	}
	for _, path := range files {
		var pts []*point
		var prev plane3
		var lives []int
		var moved, steps, jumps int
		readFrames(path, from, to, func(n int, cur plane3) {
			// Follow: each point to its best shift.
			if prev[0] != nil {
				alive := pts[:0]
				for _, p := range pts {
					// The best shift of the block at (fx, fy) of a, in b near (cx, cy).
					find := func(a plane3, fx, fy int, b plane3, cx, cy int) (int, int, int) {
						bx, by, bs := cx, cy, math.MaxInt
						for dy := -S; dy <= S; dy++ {
							for dx := -S; dx <= S; dx++ {
								x, y := cx+dx, cy+dy
								if x < 0 || y < 0 || x+B > W || y+B > H {
									continue
								}
								if v := lumaSAD(b, x, y, a, fx, fy, bs); v < bs || v == bs && abs(dx)+abs(dy) < abs(bx-cx)+abs(by-cy) {
									bx, by, bs = x, y, v
								}
							}
						}
						return bx, by, bs
					}
					bx, by, bs := find(prev, p.x, p.y, cur, p.x, p.y)
					if p.vx != 0 || p.vy != 0 {
						// Where its speed takes it: only when clearly better.
						if x, y, v := find(prev, p.x, p.y, cur, p.x+p.vx, p.y+p.vy); v*10 < bs*9 && abs(x-p.x) <= 8 && abs(y-p.y) <= 8 {
							bx, by, bs = x, y, v
						}
					}
					jumped := false
					if bs != math.MaxInt {
						// Back: from where it went, into the frame before.
						x, y, _ := find(cur, bx, by, prev, p.x, p.y)
						jumped = abs(x-p.x) > 1 || abs(y-p.y) > 1
					}
					if bs == math.MaxInt || bs > lost*B*B || jumped {
						lives = append(lives, n-p.born)
						if jumped {
							jumps++
						}
						if show {
							shown = append(shown, p)
						}
						continue
					}
					// The anchor sets the place within a pixel of the step, or is renewed.
					ax, ay, as := bx, by, math.MaxInt
					for dy := -1; dy <= 1; dy++ {
						for dx := -1; dx <= 1; dx++ {
							x, y := bx+dx, by+dy
							if x < 0 || y < 0 || x+B > W || y+B > H {
								continue
							}
							if v := anchorSAD(cur, x, y, &p.anchor, as); v < as || v == as && abs(dx)+abs(dy) < abs(ax-bx)+abs(ay-by) {
								ax, ay, as = x, y, v
							}
						}
					}
					if as <= anchorMax*B*B {
						if ax != bx || ay != by {
							anchorMoves++
						}
						bx, by = ax, ay
					} else {
						p.anchor = get(cur, bx, by)
						anchorNew++
						if show {
							p.anchors = append(p.anchors, p.anchor)
							p.anchorAt = append(p.anchorAt, n)
						}
					}
					p.vx, p.vy = bx-p.x, by-p.y
					if p.vx != 0 || p.vy != 0 {
						moved++
					}
					steps++
					p.x, p.y = bx, by
					b := get(cur, p.x, p.y)
					if show && len(p.all) < 96 {
						p.all = append(p.all, b)
						p.path = append(p.path, image.Pt(bx, by))
					}
					if len(p.hist) == keep {
						p.hist = p.hist[1:]
					}
					p.hist = append(p.hist, b)
					alive = append(alive, p)
				}
				pts = alive
			}
			// New points where none are (every 4 frames).
			if prev[0] == nil || n%4 == 0 {
				bw, bh := W/B, H/B
				taken := make([]bool, bw*bh)
				for _, p := range pts {
					taken[min(bh-1, (p.y+B/2)/B)*bw+min(bw-1, (p.x+B/2)/B)] = true
				}
				for i, t := range taken {
					if !t {
						x, y := i%bw*B, i/bw*B
						b := get(cur, x, y)
						p := &point{x: x, y: y, born: n, hist: []blk{b}, anchor: b}
						if show {
							p.all, p.path = []blk{b}, []image.Point{{x, y}}
							p.anchors, p.anchorAt = []blk{b}, []int{n}
						}
						pts = append(pts, p)
					}
				}
			}
			prev = cur
			// Pairs: a third of the points a frame.
			for i, p := range pts {
				if len(p.hist) < 2 || rng.Intn(3) != 0 {
					continue
				}
				if vis {
					// The same block 1-8 frames back: the same under the
					// noise (its 2 x 2 means within 10 everywhere) or a
					// change the eye sees (one 28 or more); between: no label.
					now := &p.hist[len(p.hist)-1]
					then := &p.hist[len(p.hist)-1-1-rng.Intn(min(8, len(p.hist)-1))]
					switch d := visDiff(now, then); {
					case d <= 10:
						emit(now, then, true)
					case d >= 28:
						emitLabel(now, then, 2)
						nPosHard++
					}
					// Another point's block (not looking alike): not.
					if rng.Intn(2) == 0 {
						if j := rng.Intn(len(pts)); j != i {
							other := &pts[j].hist[len(pts[j].hist)-1]
							if visDiff(now, other) >= 28 {
								emit(now, other, false)
							}
						}
					}
					continue
				}
				now := &p.hist[len(p.hist)-1]
				then := &p.hist[rng.Intn(len(p.hist)-1)]
				hard := !match(now, then)
				if !hard && rng.Intn(5) != 0 {
					continue
				}
				// Not: a neighbour (within 32) or any point.
				var o *point
				if rng.Intn(2) == 0 {
					for try := 0; try < 8 && o == nil; try++ {
						q := pts[rng.Intn(len(pts))]
						if q != p && abs(q.x-p.x) <= 32 && abs(q.y-p.y) <= 32 {
							o = q
						}
					}
				}
				if o == nil {
					if j := rng.Intn(len(pts)); j != i {
						o = pts[j]
					}
				}
				if o == nil {
					continue
				}
				other := &o.hist[len(o.hist)-1]
				if match(now, other) {
					continue // looking alike: no label
				}
				emit(now, then, true)
				if hard {
					nPosHard++
				}
				emit(now, other, false)
			}
		})
		if show {
			// The points that moved most over their first 96 frames: every block, and the path.
			shown = append(shown, pts...)
			travel := func(p *point) (d int) {
				for i := 1; i < len(p.path); i++ {
					d += abs(p.path[i].X-p.path[i-1].X) + abs(p.path[i].Y-p.path[i-1].Y)
				}
				return
			}
			sort.Slice(shown, func(a, b int) bool { return travel(shown[a]) > travel(shown[b]) })
			for k, p := range shown[:min(6, len(shown))] {
				name := filepath.Join(os.Getenv("SHOW"), fmt.Sprintf("point_%s_%d.png", filepath.Base(path), k))
				saveStrip(name, p.all)
				saveStrip(name[:len(name)-4]+"_anchors.png", p.anchors)
				fmt.Printf("%s: born f%d, %d frames shown, travelled %d px; %d anchors, begun at %v; path:", name, p.born, len(p.all), travel(p), len(p.anchors), p.anchorAt)
				for i, q := range p.path {
					if i > 0 {
						fmt.Printf(" %+d,%+d", q.X-p.path[i-1].X, q.Y-p.path[i-1].Y)
					} else {
						fmt.Printf(" (%d,%d)", q.X, q.Y)
					}
				}
				fmt.Println()
			}
		}
		sum := 0
		for _, l := range lives {
			sum += l
		}
		fmt.Fprintf(os.Stderr, "anchors: %d places set by one (a pixel off the step), %d renewed\n", anchorMoves, anchorNew)
		fmt.Fprintf(os.Stderr, "%s frames %d-%d: %d points ended (%d by a jump; lived %.1f frames on average), %d live; moved %.0f%% of steps; pairs so far %d same (%d changed), %d not\n",
			path, from, to, len(lives), jumps, float64(sum)/float64(max(1, len(lives))), len(pts), 100*float64(moved)/float64(max(1, steps)), nPos, nPosHard, nNeg)
	}
	w.Flush()
	f.Close()
}

// saveStrip draws blocks in rows of 8 (x8, 4 px apart), in order.
func saveStrip(path string, bs []blk) {
	const sc, gap = 8, 4
	rows := (len(bs) + 7) / 8
	im := image.NewRGBA(image.Rect(0, 0, 8*(B*sc+gap), max(1, rows)*(B*sc+gap)))
	for i := range im.Pix {
		im.Pix[i] = 255
	}
	for n := range bs {
		b := &bs[n]
		ox, oy := n%8*(B*sc+gap), n/8*(B*sc+gap)
		for y := 0; y < B; y++ {
			for x := 0; x < B; x++ {
				i := y*B + x
				r, g, bb := color.YCbCrToRGB(b[i], b[64+i], b[128+i])
				for j := 0; j < sc; j++ {
					for k := 0; k < sc; k++ {
						im.SetRGBA(ox+x*sc+k, oy+y*sc+j, color.RGBA{r, g, bb, 255})
					}
				}
			}
		}
	}
	f, err := os.Create(path)
	if err != nil {
		panic(err)
	}
	png.Encode(f, im)
	f.Close()
}

// visDiff is the largest difference of two blocks' 2 x 2 means, over Y, Cb
// and Cr: the noise averaged down, a change the eye sees kept.
func visDiff(a, b *blk) int {
	d := 0
	for k := 0; k < 3; k++ {
		for y := 0; y < B; y += 2 {
			for x := 0; x < B; x += 2 {
				o := k*B*B + y*B + x
				ma := int(a[o]) + int(a[o+1]) + int(a[o+B]) + int(a[o+B+1])
				mb := int(b[o]) + int(b[o+1]) + int(b[o+B]) + int(b[o+B+1])
				d = max(d, abs(ma-mb)/4)
			}
		}
	}
	return d
}

// Hash32: 96 -> 64 (tanh) -> 32 (tanh while taught; the signs are the bits).
const (
	H32Hid  = 64
	H32Bits = 32
)

type Hash32 struct {
	W1 [H32Hid][F]float32
	B1 [H32Hid]float32
	W2 [H32Bits][H32Hid]float32
	B2 [H32Bits]float32
}

func (n *Hash32) forward(x *[F]float32, h *[H32Hid]float32, o *[H32Bits]float32) {
	for j := range H32Hid {
		s := n.B1[j]
		for i, v := range x {
			s += n.W1[j][i] * v
		}
		h[j] = float32(math.Tanh(float64(s)))
	}
	for k := range H32Bits {
		s := n.B2[k]
		for j, v := range h {
			s += n.W2[k][j] * v
		}
		o[k] = float32(math.Tanh(float64(s)))
	}
}

func (n *Hash32) bits(f []byte) uint32 {
	x := shape(f)
	var h [H32Hid]float32
	var o [H32Bits]float32
	n.forward(&x, &h, &o)
	var b uint32
	for k, v := range o {
		if v >= 0 {
			b |= 1 << k
		}
	}
	return b
}

// check32 is, by the bits' distance r = 0..6: the same said same, the others said not.
func check32(n *Hash32, ps []pair) (same, other [7]float64) {
	var ns, no int
	for _, p := range ps {
		d := bits.OnesCount32(n.bits(p.a[:]) ^ n.bits(p.b[:]))
		if p.same {
			ns++
		} else {
			no++
		}
		for r := range same {
			if p.same && d <= r {
				same[r]++
			}
			if !p.same && d > r {
				other[r]++
			}
		}
	}
	for r := range same {
		same[r] /= float64(max(1, ns))
		other[r] /= float64(max(1, no))
	}
	return
}

// train32 teaches Hash32 by Adam: the same pairs' codes pulled together,
// the others pushed past a margin (8 bits apart in tanh codes).
func train32(out string, trainPaths, checkPaths []string) {
	ps := relabel(load(trainPaths))
	cs := relabel(load(checkPaths))
	var pos, neg, vis []pair
	for _, p := range ps {
		switch {
		case p.same:
			pos = append(pos, p)
		case p.label == 2:
			vis = append(vis, p)
		default:
			neg = append(neg, p)
		}
	}
	fmt.Printf("train: %d same, %d the same point changed (the eye sees it), %d another block; check: %d pairs\n", len(pos), len(vis), len(neg), len(cs))
	rng := rand.New(rand.NewSource(9))
	n := new(Hash32)
	if init := os.Getenv("INIT"); init != "" {
		// Go on from these weights (to teach it further).
		f, err := os.Open(init)
		if err != nil {
			panic(err)
		}
		binary.Read(f, binary.LittleEndian, n)
		f.Close()
	} else {
		for j := range H32Hid {
			for i := range F {
				n.W1[j][i] = float32(rng.NormFloat64() / math.Sqrt(F))
			}
		}
		for k := range H32Bits {
			for j := range H32Hid {
				n.W2[k][j] = float32(rng.NormFloat64() / math.Sqrt(H32Hid))
			}
		}
	}
	flat := func(n *Hash32) []float32 {
		var s []float32
		for j := range H32Hid {
			s = append(s, n.W1[j][:]...)
		}
		s = append(s, n.B1[:]...)
		for k := range H32Bits {
			s = append(s, n.W2[k][:]...)
		}
		return append(s, n.B2[:]...)
	}
	set := func(n *Hash32, s []float32) {
		for j := range H32Hid {
			s = s[copy(n.W1[j][:], s):]
		}
		s = s[copy(n.B1[:], s):]
		for k := range H32Bits {
			s = s[copy(n.W2[k][:], s):]
		}
		copy(n.B2[:], s)
	}
	np := len(flat(n))
	m, v := make([]float32, np), make([]float32, np)
	lr, b1, b2 := 0.002, 0.9, 0.999
	if os.Getenv("INIT") != "" {
		lr = 0.0005 // going on: smaller steps
	}
	margin := float32(math.Sqrt(4 * 8))
	epochs := 4
	if e, err := strconv.Atoi(os.Getenv("EPOCHS")); err == nil {
		epochs = e
	}
	batch := 256
	steps := epochs * 2 * min(len(pos), len(neg)+len(vis)) / batch
	report := func(it int, loss float64) {
		sm, ot := check32(n, cs)
		fmt.Printf("step %d/%d loss %.3f; check, by the bits apart r: ", it, steps, loss)
		for r := 0; r <= 6; r += 2 {
			fmt.Printf("r%d same %.1f%% not %.1f%%  ", r, 100*sm[r], 100*ot[r])
		}
		fmt.Println()
	}
	for it := 0; it < steps; it++ {
		g := new(Hash32)
		loss := 0.0
		for bi := 0; bi < batch; bi++ {
			// Half the same, a quarter the same point changed (the eye sees
			// it: the blink, the mouth), a quarter another block.
			var p pair
			switch {
			case bi&1 == 0:
				p = pos[rng.Intn(len(pos))]
				if rng.Intn(2) == 0 {
					p.b = lit(p.b, rng) // the same under another light
				}
			case bi&2 == 0 && len(vis) > 0:
				p = vis[rng.Intn(len(vis))]
			default:
				p = neg[rng.Intn(len(neg))]
			}
			xa, xb := shape(p.a[:]), shape(p.b[:])
			var ha, hb [H32Hid]float32
			var oa, ob [H32Bits]float32
			n.forward(&xa, &ha, &oa)
			n.forward(&xb, &hb, &ob)
			d2 := float32(0)
			for k := range oa {
				d := oa[k] - ob[k]
				d2 += d * d
			}
			d := float32(math.Sqrt(float64(d2)))
			var do [H32Bits]float32 // dL/doa; dL/dob = -do
			// Codes pushed off zero too (bits that hold under noise).
			quant := float32(0.05)
			if p.same {
				loss += float64(d2)
				for k := range do {
					do[k] = 2 * (oa[k] - ob[k])
				}
			} else if d < margin {
				loss += float64((margin - d) * (margin - d))
				c := -2 * (margin - d) / max(d, 1e-6)
				for k := range do {
					do[k] = c * (oa[k] - ob[k])
				}
			}
			for side := 0; side < 2; side++ {
				x, h, o, sg := &xa, &ha, &oa, float32(1)
				if side == 1 {
					x, h, o, sg = &xb, &hb, &ob, -1
				}
				var dh [H32Hid]float32
				for k := range H32Bits {
					// d/d(o) of quant*(1-o^2): -2*quant*o
					gk := (sg*do[k] - 2*quant*o[k]) * (1 - o[k]*o[k])
					g.B2[k] += gk
					for j := range H32Hid {
						g.W2[k][j] += gk * h[j]
						dh[j] += gk * n.W2[k][j]
					}
				}
				for j := range H32Hid {
					dz := dh[j] * (1 - h[j]*h[j])
					g.B1[j] += dz
					for i := range F {
						g.W1[j][i] += dz * x[i]
					}
				}
			}
		}
		w, gr := flat(n), flat(g)
		c1, c2 := 1-math.Pow(b1, float64(it+1)), 1-math.Pow(b2, float64(it+1))
		for i := range w {
			gi := gr[i] / float32(batch)
			m[i] = float32(b1)*m[i] + float32(1-b1)*gi
			v[i] = float32(b2)*v[i] + float32(1-b2)*gi*gi
			w[i] -= float32(lr) * (m[i] / float32(c1)) / (float32(math.Sqrt(float64(v[i]/float32(c2)))) + 1e-8)
		}
		set(n, w)
		if it%3000 == 0 || it == steps-1 {
			report(it, loss/float64(batch))
		}
	}
	f, err := os.Create(out)
	if err != nil {
		panic(err)
	}
	binary.Write(f, binary.LittleEndian, n)
	f.Close()
}

// shape is a block's input for the hash without its brightness or colour:
// Y 8 x 8 less its mean, Cb and Cr 4 x 4 less theirs (the light does not
// make another look; the mean is sent apart, as an offset).
func shape(f []byte) (x [F]float32) {
	part := func(from, to int) {
		m := 0
		for _, v := range f[from:to] {
			m += int(v)
		}
		mean := float32(m) / float32(to-from)
		for i := from; i < to; i++ {
			x[i] = (float32(f[i]) - mean) / 64
		}
	}
	part(0, 64)
	part(64, 80)
	part(80, 96)
	return
}

// shapeDiff is visDiff on the features less their means: the largest
// difference of the 2 x 2 means of Y (and of the Cb, Cr cells).
func shapeDiff(a, b []byte) int {
	means := func(f []byte, from, to int) int {
		m := 0
		for _, v := range f[from:to] {
			m += int(v)
		}
		return m / (to - from)
	}
	ya, yb := means(a, 0, 64), means(b, 0, 64)
	d := 0
	for y := 0; y < 8; y += 2 {
		for x := 0; x < 8; x += 2 {
			o := y*8 + x
			va := (int(a[o])+int(a[o+1])+int(a[o+8])+int(a[o+9]))/4 - ya
			vb := (int(b[o])+int(b[o+1])+int(b[o+8])+int(b[o+9]))/4 - yb
			d = max(d, abs(va-vb))
		}
	}
	for _, ch := range [][2]int{{64, 80}, {80, 96}} {
		ma, mb := means(a, ch[0], ch[1]), means(b, ch[0], ch[1])
		for i := ch[0]; i < ch[1]; i++ {
			d = max(d, abs((int(a[i])-ma)-(int(b[i])-mb)))
		}
	}
	return d
}

// relabel is the pairs labelled by their shape (the light left out): the
// same point within 10: the same; 28 or more: changed (2); between: out.
// Another point's block looking alike in shape (under 28): out.
func relabel(ps []pair) []pair {
	out := ps[:0]
	for _, p := range ps {
		d := shapeDiff(p.a[:], p.b[:])
		switch {
		case p.label == 0:
			if d < 28 {
				continue
			}
		case d <= 10:
			p.label, p.same = 1, true
		case d >= 28:
			p.label, p.same = 2, false
		default:
			continue
		}
		out = append(out, p)
	}
	return out
}

// lit is the block under another light: its Y's contrast scaled (0.85-1.15)
// about its mean and moved (up to 40), its colour moved a little.
func lit(f [F]byte, rng *rand.Rand) [F]byte {
	gain := 0.85 + 0.3*rng.Float64()
	off := rng.Intn(81) - 40
	m := 0
	for _, v := range f[:64] {
		m += int(v)
	}
	mean := float64(m) / 64
	for i := 0; i < 64; i++ {
		f[i] = byte(min(255, max(0, int(mean+(float64(f[i])-mean)*gain+float64(off)+0.5))))
	}
	for i := 64; i < 96; i++ {
		f[i] = byte(min(255, max(0, int(f[i])+rng.Intn(21)-10)))
	}
	return f
}
