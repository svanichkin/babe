package brushpaint

import (
	"math"
	"math/bits"
	"sync"
)

// TriTex (experiment): a picture a triangle of the blue-noise points'
// mesh, warped with it, with a cache (tests/tmp/tritex's scheme live):
// a triangle keeps its texture of the frame before (same corners' ids),
// a new one takes the shown picture's under it (free); within Tol nothing
// is sent, else the cheaper of a cache entry (its number, a colour offset)
// and a new texture (its difference quantised, exp-Golomb). Bytes: an
// estimate.
type TriTex struct {
	Tol    float64
	NoFlat bool // the experiment's switch: no one-colour cuts
	NoDead bool // the experiment's switch: no cache of the gone triangles' cuts
	// ChromaHalf: a cut's colour (Cb, Cr) sent by 2x2 blocks, its luma by pixels
	ChromaHalf bool
	// NoInherit: the experiment's switch: a new triangle gets a cut sent
	// (else it takes the picture the screen shows under it, nothing sent)
	NoInherit bool
	// this frame: the new triangles that took the picture under them
	Inherit int
	// TexStill: a new triangle's texture (it took the picture under it)
	// comes once it has stood still TexStill frames (no corner farther
	// than ttStillEps from where it stopped); the decoder sees the corners
	TexStill int
	// this frame: the textures sent so (and their bits), the triangles
	// waiting for theirs
	DueSent, Waiting int
	DueBits          float64
	CacheMax         int

	have    map[[3]uint32]ttex
	corners map[[3]uint32][3][2]float64 // the corners the texture was taken at
	prevY   []byte
	// the cache: entries by number; two hash tables (6 neurons each) of
	// their numbers; the oldest go first
	entries map[int]centry
	tables  [2]map[int][]int
	order   []int
	nextE   int
	// the last frame's counts
	Tris, Keep, Hit, Fresh int
	Offset, Born           int // a colour offset only; triangles new this frame
	// what the textures' bits went to this frame: new triangles' cuts,
	// living triangles' new cuts, cache numbers, which triangle (6 bits a
	// sent one); and the new triangles' cuts as sent (for a look)
	BornBits, RefreshBits, HitBits, WhichBits float64
	OffBits                                   float64 // the kept triangles' brightness corrections
	BornSent, RefreshSent                     int
	Flat                                      int      // the new cuts sent as one colour
	BornFlat, RefreshFlat                     int      // of them for new triangles, for living ones
	BornFlatBits, RefreshFlatBits             float64  // their bits
	Dump                                      [][2]Cut // the cut taken from the frame and the one sent (new triangles)

	pic  [3][]byte
	orig map[[3]uint32]*otex // the triangles' original cuts (pixels as they were)
	// the cuts of triangles gone lately, DeadAge frames (by their corners' ids, the frame
	// they went): one coming back takes its cut again if it still holds
	dead   map[[3]uint32]deadCut
	fno    int
	Bytes  int
	Marked []TriMark // the triangles sent this frame (from the cache or new) and their pixels
}

// TriMark: a triangle sent this frame.
type TriMark struct {
	Fresh  bool
	Flat   bool // sent as one colour
	Pixels []int
}

// ttCacheExact: a cache entry stands for a triangle's new picture only
// within this mean squared error a sample (about 3 levels).
const ttCacheExact = 9.0

type ttex struct {
	s    int
	v    [3][]float64
	area float64 // the triangle's area when its picture was taken
}

var ttWt = [3]float64{1, 0.5, 0.5}

// shownCut: the picture the screen shows inside triangle c, as a cut.
func shownCut(pic [3][]byte, c [3][2]float64, w, h int) *otex {
	x0, y0, x1, y1 := triBox(c, w, h)
	o := &otex{c0: c, x0: x0, y0: y0, bw: x1 - x0 + 1, bh: y1 - y0 + 1}
	o.in = make([]bool, o.bw*o.bh)
	for k := 0; k < 3; k++ {
		o.v[k] = make([]float64, o.bw*o.bh)
	}
	for y := y0; y <= y1; y++ {
		for x := x0; x <= x1; x++ {
			if _, _, _, in := bary(c, float64(x), float64(y)); in {
				i := (y-y0)*o.bw + x - x0
				o.in[i] = true
				for k := 0; k < 3; k++ {
					o.v[k][i] = float64(pic[k][y*w+x])
				}
			}
		}
	}
	return o
}

func b2f(v bool) float64 {
	if v {
		return 1
	}
	return 0
}

// ttFlat: the least contrast (std, levels) a cut is evened by, so that a
// flat triangle's noise is not blown up into a pattern
const ttFlat = 4.0

// ttStillEps: a waiting triangle stands still while no corner is this far (pixels) from where it stopped
const ttStillEps = 1.0

// TtNoise: the least contrast a cut is evened by in the pattern check (below it the noise would read as a pattern)
var TtNoise = 12.0

// stretch: how much the triangle cut at c0 is drawn larger at c, at most
// in any direction (the largest singular value of the map between them).
func stretch(c0, c [3][2]float64) float64 {
	a0, b0 := c0[1][0]-c0[0][0], c0[2][0]-c0[0][0]
	c0y, d0 := c0[1][1]-c0[0][1], c0[2][1]-c0[0][1]
	det0 := a0*d0 - b0*c0y
	if math.Abs(det0) < 1e-9 {
		return math.Inf(1)
	}
	a1, b1 := c[1][0]-c[0][0], c[2][0]-c[0][0]
	c1, d1 := c[1][1]-c[0][1], c[2][1]-c[0][1]
	// M = E · E0⁻¹
	ia, ib, ic, id := d0/det0, -b0/det0, -c0y/det0, a0/det0
	m00, m01 := a1*ia+b1*ic, a1*ib+b1*id
	m10, m11 := c1*ia+d1*ic, c1*ib+d1*id
	s := m00*m00 + m01*m01 + m10*m10 + m11*m11
	det := m00*m11 - m01*m10
	return math.Sqrt((s + math.Sqrt(math.Max(0, s*s-4*det*det))) / 2)
}

// ttSide: the samples a side of a triangle's cut: about one a pixel along
// its longest edge (4 to 24).
func ttSide(c [3][2]float64) int {
	m := 0.0
	for e := 0; e < 3; e++ {
		m = math.Max(m, math.Hypot(c[(e+1)%3][0]-c[e][0], c[(e+1)%3][1]-c[e][1]))
	}
	return max(4, min(24, int(math.Ceil(m))))
}

var ttSamples = map[int][][3]float64{}

// ttTablesOnce: the samples' and the turns' tables made before any thread
// reads them.
var ttTablesOnce sync.Once

func ttTables() {
	for s := 4; s <= 24; s++ {
		ttSamplesMake(s)
		ttPermsMake(s)
	}
}

func ttSamplesOf(s int) [][3]float64 { ttTablesOnce.Do(ttTables); return ttSamples[s] }

func ttSamplesMake(s int) [][3]float64 {
	if v, ok := ttSamples[s]; ok {
		return v
	}
	var out [][3]float64
	for j := 0; j < s; j++ {
		for i := 0; i < s-j; i++ {
			u, v := (float64(i)+1.0/3)/float64(s), (float64(j)+1.0/3)/float64(s)
			out = append(out, [3]float64{1 - u - v, u, v})
		}
	}
	ttSamples[s] = out
	return out
}

// Frame: the textures for the points' triangles of this frame (b after its
// Frame), src the camera's frame, shown the points' picture; returns the
// picture drawn from the textures.
func (tt *TriTex) Frame(b *Blue, src, shown [3][]byte, w, h int) [3][]byte {
	return tt.frameOrig(b, src, shown, w, h)
}

// frameStd: the earlier way (cuts resampled to the standard triangle, a
// cache by the learned hash): not used.
func (tt *TriTex) frameStd(b *Blue, src, shown [3][]byte, w, h int) [3][]byte {
	if tt.have == nil {
		tt.have, tt.entries = map[[3]uint32]ttex{}, map[int]centry{}
		tt.tables = [2]map[int][]int{{}, {}}
	}
	qstep := [3]float64{4, 8, 8}
	at := func(pl []byte, x, y float64) float64 {
		x = math.Max(0, math.Min(float64(w-1), x))
		y = math.Max(0, math.Min(float64(h-1), y))
		x0, y0 := int(x), int(y)
		x1, y1 := min(w-1, x0+1), min(h-1, y0+1)
		fx, fy := x-float64(x0), y-float64(y0)
		return (1-fy)*((1-fx)*float64(pl[y0*w+x0])+fx*float64(pl[y0*w+x1])) + fy*((1-fx)*float64(pl[y1*w+x0])+fx*float64(pl[y1*w+x1]))
	}
	cut := func(pl [3][]byte, c [3][2]float64, s int) ttex {
		t := ttex{s: s}
		for k := 0; k < 3; k++ {
			for _, wv := range ttSamplesOf(s) {
				x := wv[0]*c[0][0] + wv[1]*c[1][0] + wv[2]*c[2][0]
				y := wv[0]*c[0][1] + wv[1]*c[1][1] + wv[2]*c[2][1]
				t.v[k] = append(t.v[k], at(pl[k], x, y))
			}
		}
		return t
	}
	mse := func(a, c ttex, off [3]float64) float64 {
		var e float64
		for k := 0; k < 3; k++ {
			for i := range a.v[k] {
				d := a.v[k][i] - c.v[k][i] - off[k]
				e += ttWt[k] * d * d
			}
		}
		return e / float64(len(a.v[0]))
	}
	mean := func(t ttex) [3]float64 {
		var m [3]float64
		for k := 0; k < 3; k++ {
			for _, x := range t.v[k] {
				m[k] += x
			}
			m[k] /= float64(len(t.v[k]))
		}
		return m
	}
	idxBits := float64(bits.Len(uint(tt.CacheMax - 1)))
	corners, ids := b.Triangles()
	next := map[[3]uint32]ttex{}
	tt.Tris, tt.Keep, tt.Hit, tt.Fresh, tt.Offset, tt.Born = len(corners), 0, 0, 0, 0, 0
	tt.BornBits, tt.RefreshBits, tt.HitBits, tt.WhichBits, tt.BornSent, tt.RefreshSent = 0, 0, 0, 0, 0, 0
	tt.Dump = tt.Dump[:0]
	// a new triangle's free picture: what the decoder shows (the textures'
	// picture of the frame before), the points' canvas on the first
	if tt.pic[0] != nil && len(tt.pic[0]) == w*h {
		shown = tt.pic
	}
	areaOf := func(c [3][2]float64) float64 {
		return math.Abs((c[1][0]-c[0][0])*(c[2][1]-c[0][1])-(c[1][1]-c[0][1])*(c[2][0]-c[0][0])) / 2
	}
	sent := map[[3]uint32]bool{} // true: new
	tt.Marked = tt.Marked[:0]
	var fb float64
	var e0 [3]float64
	// each triangle's target (in parallel); a triangle whose corners stood
	// and whose picture under it did not change keeps what it had
	n := len(corners)
	targets := make([]ttex, n)
	same := make([]bool, n)
	sides := make([]int, n)
	parallel(n, func(t int) {
		c := corners[t]
		// a living triangle is seen at its stored cut's sampling (the cut
		// never resampled); a new one at about a sample a pixel
		s := ttSide(c)
		if d, ok := tt.have[ids[t]]; ok {
			s = d.s
		}
		sides[t] = s
		if pc, ok := tt.corners[ids[t]]; ok && pc == c && tt.prevY != nil {
			if d, ok := tt.have[ids[t]]; ok && d.s == s {
				x0, x1 := max(0, int(math.Floor(min(c[0][0], c[1][0], c[2][0])))), min(w-1, int(math.Ceil(max(c[0][0], c[1][0], c[2][0]))))
				y0, y1 := max(0, int(math.Floor(min(c[0][1], c[1][1], c[2][1])))), min(h-1, int(math.Ceil(max(c[0][1], c[1][1], c[2][1]))))
				var sum, cnt float64
				for y := y0; y <= y1; y++ {
					for x := x0; x <= x1; x++ {
						sum += math.Abs(float64(src[0][y*w+x]) - float64(tt.prevY[y*w+x]))
						cnt++
					}
				}
				if sum <= 0.5*cnt {
					same[t] = true
					return
				}
			}
		}
		targets[t] = cut(src, c, s)
	})
	newCorners := make(map[[3]uint32][3][2]float64, n)
	put := func(t ttex) {
		keys, perms := ttHashes(t)
		id := tt.nextE
		tt.nextE++
		tt.entries[id] = centry{t: t, perm: perms}
		for k := range tt.tables {
			tt.tables[k][keys[k]] = append(tt.tables[k][keys[k]], id)
		}
		tt.order = append(tt.order, id)
		if len(tt.order) > tt.CacheMax {
			delete(tt.entries, tt.order[0])
			tt.order = tt.order[1:]
		}
	}
	for t, c := range corners {
		key := ids[t]
		newCorners[key] = c
		s := sides[t]
		if same[t] {
			tt.Keep++
			next[key] = tt.have[key]
			continue
		}
		target := targets[t]
		d, ok := tt.have[key]
		born := !ok
		if born {
			// a new triangle (a point came or went): its own cut is sent;
			// what the screen shows under it is only what the difference
			// is coded against
			tt.Born++
			d = cut(shown, c, s)
			d.area = 0 // never kept as it is: sent below
		}
		// the stored cut, warped by the three corners, against the frame:
		// still like it (and not stretched or squeezed past twice since it
		// was cut) - nothing sent; else a new cut
		ar := areaOf(c) / math.Max(1, d.area)
		if !born && ar <= 2 && ar >= 0.5 && mse(target, d, e0) <= tt.Tol {
			tt.Keep++
			next[key] = d
			continue
		}
		// a new cut at the triangle's sampling now (about a sample a pixel)
		if ns := ttSide(c); ns != s {
			s = ns
			target = cut(src, c, s)
			d = cut(shown, c, s)
		}
		// the cache by the learned hash (its bucket and those a bit away);
		// a candidate laid on the target by the turn that puts each corner
		// to corner (the hash's own: brightest third first), the luma by
		// its mean
		best, bestE := -1, math.Inf(1)
		var bestMap []int
		var bestOff [3]float64
		tm := mean(target)
		tkeys, tperms := ttHashes(target)
		// candidates: in either table, its bucket and those a bit away
		// (the last 16 of each); laid by that table's corner orders
		type cand struct {
			t  ttex
			mp []int
		}
		var cands []cand
		seen := map[int]bool{}
		for k := range tt.tables {
			for _, key := range ttNear(tkeys[k]) {
				ids := tt.tables[k][key]
				for _, id := range ids[max(0, len(ids)-16):] {
					en, ok := tt.entries[id]
					if !ok || seen[id] || en.t.s != s {
						continue
					}
					seen[id] = true
					cands = append(cands, cand{en.t, ttAlign(s, tperms[k], en.perm[k])})
				}
			}
		}
		for i, cd := range cands {
			cand, mp := cd.t, cd.mp
			cm := mean(cand)
			var off [3]float64
			off[0] = qstep[0] * math.Round((tm[0]-cm[0])/qstep[0])
			var e float64
			for k := 0; k < 3; k++ {
				for j, src := range mp {
					dd := target.v[k][j] - cand.v[k][src] - off[k]
					e += ttWt[k] * dd * dd
				}
			}
			if e /= float64(len(mp)); e < bestE {
				best, bestE, bestOff, bestMap = i, e, off, mp
			}
		}
		var newBits float64
		nt := ttex{s: s, area: areaOf(c)}
		for k := 0; k < 3; k++ {
			for i := range target.v[k] {
				r := int(math.Round((target.v[k][i] - d.v[k][i]) / qstep[k]))
				newBits += float64(sgolomb(r))
				nt.v[k] = append(nt.v[k], d.v[k][i]+float64(r)*qstep[k])
			}
		}
		hitBits := idxBits + 4 // the number, the luma's offset
		// the cache only when nearly the same (else a lookalike within the
		// tolerance); otherwise the picture itself, at full quality
		if best >= 0 && bestE <= ttCacheExact && hitBits < newBits {
			sent[key] = false
			tt.Hit++
			fb += 6 + hitBits
			tt.HitBits += hitBits
			tt.WhichBits += 6
			ct := cands[best].t
			nd := ttex{s: s, area: areaOf(c)}
			for k := 0; k < 3; k++ {
				nd.v[k] = make([]float64, len(bestMap))
				for j, src := range bestMap {
					nd.v[k][j] = ct.v[k][src] + bestOff[k]
				}
			}
			next[key] = nd
		} else {
			sent[key] = true
			tt.Fresh++
			fb += 6 + newBits
			tt.WhichBits += 6
			if born {
				tt.BornBits += newBits
				tt.BornSent++
				if len(tt.Dump) < 40 {
					_ = target // the old dump (standard triangle) dropped
				}
			} else {
				tt.RefreshBits += newBits
				tt.RefreshSent++
			}
			next[key] = nt
			put(nt) // the cut, kept unchanged at both ends
		}
	}
	tt.corners = newCorners
	tt.prevY = append(tt.prevY[:0], src[0]...)
	tt.have = next
	tt.Bytes = int(fb/8) + 2
	// the picture: each pixel its triangle's nearest sample
	var out [3][]byte
	for k := 0; k < 3; k++ {
		out[k] = append([]byte(nil), shown[k]...)
	}
	for t, c := range corners {
		tx := next[ids[t]]
		fresh, wasSent := sent[ids[t]]
		var mark *TriMark
		if wasSent {
			tt.Marked = append(tt.Marked, TriMark{Fresh: fresh})
			mark = &tt.Marked[len(tt.Marked)-1]
		}
		s := tx.s
		d := (c[1][0]-c[0][0])*(c[2][1]-c[0][1]) - (c[1][1]-c[0][1])*(c[2][0]-c[0][0])
		if math.Abs(d) < 1e-9 {
			continue
		}
		x0, x1 := max(0, int(math.Floor(min(c[0][0], c[1][0], c[2][0])))), min(w-1, int(math.Ceil(max(c[0][0], c[1][0], c[2][0]))))
		y0, y1 := max(0, int(math.Floor(min(c[0][1], c[1][1], c[2][1])))), min(h-1, int(math.Ceil(max(c[0][1], c[1][1], c[2][1]))))
		for y := y0; y <= y1; y++ {
			for x := x0; x <= x1; x++ {
				fx, fy := float64(x), float64(y)
				wb := ((fx-c[0][0])*(c[2][1]-c[0][1]) - (fy-c[0][1])*(c[2][0]-c[0][0])) / d
				wc := ((c[1][0]-c[0][0])*(fy-c[0][1]) - (c[1][1]-c[0][1])*(fx-c[0][0])) / d
				if wb < -1e-6 || wc < -1e-6 || wb+wc > 1+1e-6 {
					continue
				}
				if mark != nil {
					mark.Pixels = append(mark.Pixels, y*w+x)
				}
				// smoothed: bilinear over the samples (nearest gave steps)
				u, v := wb*float64(s)-1.0/3, wc*float64(s)-1.0/3
				i0, j0 := int(math.Floor(u)), int(math.Floor(v))
				fu, fv := u-float64(i0), v-float64(j0)
				get := func(i, j, ch int) float64 {
					i, j = max(0, min(s-1, i)), max(0, min(s-1, j))
					if i+j > s-1 {
						i = s - 1 - j
					}
					return tx.v[ch][j*s-j*(j-1)/2+i]
				}
				for ch := 0; ch < 3; ch++ {
					val := (1-fv)*((1-fu)*get(i0, j0, ch)+fu*get(i0+1, j0, ch)) + fv*((1-fu)*get(i0, j0+1, ch)+fu*get(i0+1, j0+1, ch))
					out[ch][y*w+x] = uint8(math.Max(0, math.Min(255, math.Round(val))))
				}
			}
		}
	}
	tt.pic = out
	return out
}

// ttPerms: for each of the 6 turns (and mirrors) of a triangle's corners,
// the sample of the texture each sample takes (the samples sit at
// (k, i, j) + 1/3 over the side, k + i + j = side - 1: a turn maps them onto
// themselves).
var ttPermCache = map[int][][]int{}

func ttPerms(s int) [][]int { ttTablesOnce.Do(ttTables); return ttPermCache[s] }

func ttPermsMake(s int) [][]int {
	if p, ok := ttPermCache[s]; ok {
		return p
	}
	idx := func(i, j int) int { return j*s - j*(j-1)/2 + i }
	var out [][]int
	for _, pm := range [6][3]int{{0, 1, 2}, {1, 2, 0}, {2, 0, 1}, {0, 2, 1}, {2, 1, 0}, {1, 0, 2}} {
		var p []int
		for j := 0; j < s; j++ {
			for i := 0; i < s-j; i++ {
				kij := [3]int{s - 1 - i - j, i, j}
				p = append(p, idx(kij[pm[1]], kij[pm[2]]))
			}
		}
		out = append(out, p)
	}
	ttPermCache[s] = out
	return out
}

type centry struct {
	t    ttex
	perm [2]int // the corner order each table's hash came by
}

// ttNear: a key and the keys a bit of its hash away (same side).
func ttNear(k int) []int {
	out := []int{k}
	for b := 0; b < triTableBits; b++ {
		out = append(out, k^(1<<b))
	}
	return out
}

const triTableBits = 6

// ttHashes: the straightened triangle's two hashes (tests/tmp/trihash):
// the texture resampled to side 5 (15 samples and their mean); neurons 0-5
// and 6-11 of the learned net each a hash, the least over the 6 corner
// orders (the same for any order); each with the side above it (the
// tables' key) and the order that gave it.
func ttHashes(t ttex) ([2]int, [2]int) {
	const s5 = 5
	var v [16]float64
	var sum float64
	n := 0
	s := t.s
	get := func(i, j int) float64 {
		i, j = max(0, min(s-1, i)), max(0, min(s-1, j))
		if i+j > s-1 {
			i = s - 1 - j
		}
		return t.v[0][j*s-j*(j-1)/2+i]
	}
	for j := 0; j < s5; j++ {
		for i := 0; i < s5-j; i++ {
			u, w := (float64(i)+1.0/3)/s5*float64(s)-1.0/3, (float64(j)+1.0/3)/s5*float64(s)-1.0/3
			i0, j0 := int(math.Floor(u)), int(math.Floor(w))
			fu, fv := u-float64(i0), w-float64(j0)
			v[n] = math.Round((1-fv)*((1-fu)*get(i0, j0)+fu*get(i0+1, j0)) + fv*((1-fu)*get(i0, j0+1)+fu*get(i0+1, j0+1)))
			sum += v[n]
			n++
		}
	}
	v[15] = math.Round(sum / 15)
	var keys, perms [2]int
	for tb := 0; tb < 2; tb++ {
		best, bestP := -1, 0
		for p, perm := range ttPerms(s5) {
			h := 0
			for b := 0; b < triTableBits; b++ {
				wts := triHashWeights[tb*triTableBits+b]
				acc := float64(wts[15]) * v[15]
				for i := 0; i < 15; i++ {
					acc += float64(wts[i]) * v[perm[i]]
				}
				if acc >= 0 {
					h |= 1 << b
				}
			}
			if best < 0 || h < best {
				best, bestP = h, p
			}
		}
		keys[tb], perms[tb] = t.s<<triTableBits|best, bestP
	}
	return keys, perms
}

// ttAlign: for each sample of a texture turned by tp, the sample of one
// turned by cp that lies on it once both are canonical.
func ttAlign(s, tp, cp int) []int {
	pt, pc := ttPerms(s)[tp], ttPerms(s)[cp]
	out := make([]int, len(pt))
	for q := range pt {
		out[pt[q]] = pc[q]
	}
	return out
}

// Cut (for tests): a triangle's luma as cut: its box W x H, the pixels in
// the triangle (In) and their values.
type Cut struct {
	W, H int
	V    []float64
	In   []bool
}

// otex: a triangle's original cut: the frame's pixels inside the triangle
// as it was then (its corners c0), in its box, kept unchanged; both ends
// know which pixels are inside from the corners (no mask sent).
type deadCut struct {
	o  *otex
	at int
}

type otex struct {
	c0     [3][2]float64
	x0, y0 int
	bw, bh int
	v      [3][]float64
	in     []bool
	off    [3]float64 // the brightness correction on it (each channel), as the decoder has it
	flat   bool       // sent as one colour
	// a new triangle's picture taken from the screen, waiting for its
	// texture: where its corners stopped, the frames it has stood there
	pending bool
	stop    [3][2]float64
	still   int
}

func triBox(c [3][2]float64, w, h int) (int, int, int, int) {
	x0 := max(0, int(math.Floor(min(c[0][0], c[1][0], c[2][0]))))
	x1 := min(w-1, int(math.Ceil(max(c[0][0], c[1][0], c[2][0]))))
	y0 := max(0, int(math.Floor(min(c[0][1], c[1][1], c[2][1]))))
	y1 := min(h-1, int(math.Ceil(max(c[0][1], c[1][1], c[2][1]))))
	return x0, y0, x1, y1
}

// bary: the weights of (x, y) on triangle c (ok: inside).
func bary(c [3][2]float64, x, y float64) (float64, float64, float64, bool) {
	d := (c[1][0]-c[0][0])*(c[2][1]-c[0][1]) - (c[1][1]-c[0][1])*(c[2][0]-c[0][0])
	if math.Abs(d) < 1e-9 {
		return 0, 0, 0, false
	}
	wb := ((x-c[0][0])*(c[2][1]-c[0][1]) - (y-c[0][1])*(c[2][0]-c[0][0])) / d
	wc := ((c[1][0]-c[0][0])*(y-c[0][1]) - (c[1][1]-c[0][1])*(x-c[0][0])) / d
	wa := 1 - wb - wc
	return wa, wb, wc, wa >= -1e-6 && wb >= -1e-6 && wc >= -1e-6
}

// sample: the original cut at (x, y) of its frame: bilinear over the pixels
// inside it (the weights of those outside left out).
func (o *otex) sample(k int, x, y float64) (float64, bool) {
	fx, fy := x-float64(o.x0), y-float64(o.y0)
	i0, j0 := int(math.Floor(fx)), int(math.Floor(fy))
	tx, ty := fx-float64(i0), fy-float64(j0)
	var s, sw float64
	for _, q := range [4][3]float64{{0, 0, (1 - tx) * (1 - ty)}, {1, 0, tx * (1 - ty)}, {0, 1, (1 - tx) * ty}, {1, 1, tx * ty}} {
		i, j := i0+int(q[0]), j0+int(q[1])
		if i < 0 || j < 0 || i >= o.bw || j >= o.bh || !o.in[j*o.bw+i] || q[2] <= 0 {
			continue
		}
		s += q[2] * o.v[k][j*o.bw+i]
		sw += q[2]
	}
	if sw <= 0 {
		// the nearest pixel inside
		best, bd := -1, math.Inf(1)
		for j := 0; j < o.bh; j++ {
			for i := 0; i < o.bw; i++ {
				if o.in[j*o.bw+i] {
					if d := (float64(i)-fx)*(float64(i)-fx) + (float64(j)-fy)*(float64(j)-fy); d < bd {
						best, bd = j*o.bw+i, d
					}
				}
			}
		}
		if best < 0 {
			return 0, false
		}
		return o.v[k][best], true
	}
	return s / sw, true
}

// frameOrig: the triangles' original cuts (the user's way): a triangle new
// (the mesh changed round a point come or gone) gets its cut: the frame's
// pixels inside it, as they are, sent as their difference from what the
// screen shows there (quantised 4 / 8 / 8, exp-Golomb); both ends keep the
// cut unchanged and draw it on the triangle as it moves, each pixel taking
// its place in the cut by the three corners (affine). The coder draws the
// same and checks it against the frame: within the tolerance (a mean
// squared error a pixel, chroma weighed half) and not stretched past twice,
// nothing is sent; else a new cut. Plus 6 bits which triangle a living
// triangle's new cut.
func (tt *TriTex) frameOrig(b *Blue, src, shown [3][]byte, w, h int) [3][]byte {
	if tt.orig == nil {
		tt.orig = map[[3]uint32]*otex{}
	}
	if tt.pic[0] != nil && len(tt.pic[0]) == w*h {
		shown = tt.pic // what the decoder shows: the cuts' picture before
	}
	qstep := [3]float64{4, 8, 8}
	corners, ids := b.Triangles()
	tt.Tris, tt.Keep, tt.Hit, tt.Fresh, tt.Offset, tt.Born = len(corners), 0, 0, 0, 0, 0
	tt.BornBits, tt.RefreshBits, tt.HitBits, tt.WhichBits, tt.BornSent, tt.RefreshSent = 0, 0, 0, 0, 0, 0
	tt.Dump = tt.Dump[:0]
	tt.Marked = tt.Marked[:0]
	tt.Flat, tt.OffBits = 0, 0
	tt.Inherit, tt.DueSent, tt.Waiting, tt.DueBits = 0, 0, 0, 0
	tt.BornFlat, tt.RefreshFlat, tt.BornFlatBits, tt.RefreshFlatBits = 0, 0, 0, 0
	n := len(corners)
	// each triangle (in parallel): its stored cut drawn where it is now
	// against the frame; a new cut where it is new or off
	type res struct {
		cut          *otex
		keep, born   bool
		flat         bool // sent as one colour
		offChanged   bool // kept, its brightness correction changed
		revived      bool // kept: a gone triangle's cut taken again
		inherit      bool // new: took the picture the screen shows under it
		due          bool // its texture now (it stood still)
		bits         float64
		dumpF, dumpS Cut
	}
	rs := make([]res, n)
	parallel(n, func(t int) {
		c := corners[t]
		o := tt.orig[ids[t]]
		born := o == nil
		// a new triangle that was here before: its cut from then, checked
		// as a living one's (one bit says whether it is taken)
		revived := false
		if born && !tt.NoDead {
			if d, ok := tt.dead[ids[t]]; ok {
				o, revived = d.o, true
			}
		}
		// a new triangle (a point came or went): the picture the screen
		// shows under it now, as its cut; nothing sent (the decoder does
		// the same); from the next frame a living one
		if born && !tt.NoInherit {
			sc := shownCut(shown, c, w, h)
			sc.pending, sc.stop = tt.TexStill > 0, c
			rs[t] = res{cut: sc, keep: true, born: true, inherit: true}
			return
		}
		// waiting for its texture: none of the checks below; its texture
		// once it has stood still
		var stop [3][2]float64
		still := 0
		if o != nil && o.pending {
			mv := 0.0
			for e := 0; e < 3; e++ {
				mv = math.Max(mv, math.Hypot(c[e][0]-o.stop[e][0], c[e][1]-o.stop[e][1]))
			}
			if stop = o.stop; mv < ttStillEps {
				still = o.still + 1
			} else {
				stop = c
			}
		}
		due := o != nil && o.pending && still >= tt.TexStill
		x0, y0, x1, y1 := triBox(c, w, h)
		// point 5: the stored cut is drawn larger than it was cut (its
		// strongest stretch in any direction over 2): blurred, a new one;
		// smaller is no loss
		if o != nil && !due && (o.pending || stretch(o.c0, c) <= 2) {
			// point 3: the stored cut drawn where the triangle is now
			// against the frame there, by their pattern alone: each one's
			// mean taken off and its contrast evened (std, at least
			// ttFlat so flat ones stay flat), then 1 - their likeness
			// (0 the same pattern, 1 none, 2 the opposite)
			var sf, sv, sff, svv, sfv [3]float64
			cnt := 0
			for y := y0; y <= y1; y++ {
				for x := x0; x <= x1; x++ {
					wa, wb, wc, in := bary(c, float64(x), float64(y))
					if !in {
						continue
					}
					px := wa*o.c0[0][0] + wb*o.c0[1][0] + wc*o.c0[2][0]
					py := wa*o.c0[0][1] + wb*o.c0[1][1] + wc*o.c0[2][1]
					for k := 0; k < 3; k++ {
						v, _ := o.sample(k, px, py)
						f := float64(src[k][y*w+x])
						sf[k] += f
						sv[k] += v
						sff[k] += f * f
						svv[k] += v * v
						sfv[k] += f * v
					}
					cnt++
				}
			}
			var dist, wsum float64
			if cnt > 0 {
				nn := float64(cnt)
				// a flat cut where the frame is still flat: the same (its
				// noise is no pattern); the colour is the brightness's
				frameFlat := o.flat
				for k := 0; k < 3; k++ {
					mf, mv := sf[k]/nn, sv[k]/nn
					vf := math.Max(0, sff[k]/nn-mf*mf)
					frameFlat = frameFlat && vf <= ttFlat*ttFlat
					vv := math.Max(0, svv[k]/nn-mv*mv)
					cfv := sfv[k]/nn - mf*mv
					df := math.Max(math.Sqrt(vf), TtNoise)
					dv := math.Max(math.Sqrt(vv), TtNoise)
					// the mean square of the evened difference, halved
					d := (vf/(df*df) + vv/(dv*dv) - 2*cfv/(df*dv)) / 2
					dist += ttWt[k] * d
					wsum += ttWt[k]
				}
				dist /= wsum
				if frameFlat {
					dist = 0
				}
			}
			if cnt == 0 || dist <= tt.Tol || o.pending {
				// kept: its brightness put right only when it is off by a
				// quantisation step or more in some channel; then which
				// triangle (6 bits) and each channel's change, quantised
				var r [3]int
				off := false
				for k := 0; k < 3 && cnt > 0; k++ {
					d := (sf[k]-sv[k])/float64(cnt) - o.off[k]
					r[k] = int(math.Round(d / qstep[k]))
					off = off || math.Abs(d) >= qstep[k]
				}
				if !off {
					if o.pending {
						no := *o
						no.stop, no.still = stop, still
						rs[t] = res{cut: &no, keep: true, born: born, revived: revived, bits: b2f(revived)}
						return
					}
					rs[t] = res{cut: o, keep: true, born: born, revived: revived, bits: b2f(revived)}
					return
				}
				no := *o
				no.stop, no.still = stop, still
				bits := 6.0
				for k := 0; k < 3; k++ {
					bits += float64(sgolomb(r[k]))
					no.off[k] = o.off[k] + float64(r[k])*qstep[k]
				}
				rs[t] = res{cut: &no, keep: true, born: born, revived: revived, bits: bits + b2f(revived), offChanged: true}
				return
			}
		}
		// a new cut: the pixels inside it now, as they are (quantised as
		// their difference from what the screen shows); a flat one (each
		// channel's std within ttFlat) as one colour only. One bit says
		// which.
		nc := &otex{c0: c, x0: x0, y0: y0, bw: x1 - x0 + 1, bh: y1 - y0 + 1}
		nc.in = make([]bool, nc.bw*nc.bh)
		for k := 0; k < 3; k++ {
			nc.v[k] = make([]float64, nc.bw*nc.bh)
		}
		bits := 1.0
		var s1, s2, sp [3]float64
		cnt := 0
		for y := y0; y <= y1; y++ {
			for x := x0; x <= x1; x++ {
				if _, _, _, in := bary(c, float64(x), float64(y)); !in {
					continue
				}
				nc.in[(y-y0)*nc.bw+x-x0] = true
				for k := 0; k < 3; k++ {
					f := float64(src[k][y*w+x])
					s1[k] += f
					s2[k] += f * f
					sp[k] += float64(shown[k][y*w+x])
				}
				cnt++
			}
		}
		flat := cnt > 0 && !tt.NoFlat
		for k := 0; k < 3 && flat; k++ {
			m := s1[k] / float64(cnt)
			flat = s2[k]/float64(cnt)-m*m <= ttFlat*ttFlat
		}
		if flat {
			nc.flat = true
			// the colour: its difference from the mean the screen shows there
			for k := 0; k < 3; k++ {
				pr := sp[k] / float64(cnt)
				r := int(math.Round((s1[k]/float64(cnt) - pr) / qstep[k]))
				bits += float64(sgolomb(r))
				col := math.Max(0, math.Min(255, pr+float64(r)*qstep[k]))
				for i, in := range nc.in {
					if in {
						nc.v[k][i] = col
					}
				}
			}
		}
		for y := y0; y <= y1 && !flat; y++ {
			for x := x0; x <= x1; x++ {
				_, _, _, in := bary(c, float64(x), float64(y))
				i := (y-y0)*nc.bw + x - x0
				if !in {
					continue
				}
				nc.in[i] = true
				for k := 0; k < 3; k++ {
					if k > 0 && tt.ChromaHalf {
						break // the colour by 2x2 blocks below
					}
					pr := float64(shown[k][y*w+x])
					r := int(math.Round((float64(src[k][y*w+x]) - pr) / qstep[k]))
					bits += float64(sgolomb(r))
					nc.v[k][i] = math.Max(0, math.Min(255, pr+float64(r)*qstep[k]))
				}
			}
		}
		// the colour (Cb, Cr) at half the resolution: a block of 2x2 frame
		// pixels (its ones inside) one difference of the means, put on the
		// screen's pixels there
		if !flat && tt.ChromaHalf {
			for by := y0 &^ 1; by <= y1; by += 2 {
				for bx := x0 &^ 1; bx <= x1; bx += 2 {
					var sf, sp [3]float64
					m := 0
					for y := max(by, y0); y <= min(by+1, y1); y++ {
						for x := max(bx, x0); x <= min(bx+1, x1); x++ {
							if nc.in[(y-y0)*nc.bw+x-x0] {
								for k := 1; k < 3; k++ {
									sf[k] += float64(src[k][y*w+x])
									sp[k] += float64(shown[k][y*w+x])
								}
								m++
							}
						}
					}
					if m == 0 {
						continue
					}
					for k := 1; k < 3; k++ {
						r := int(math.Round((sf[k] - sp[k]) / float64(m) / qstep[k]))
						bits += float64(sgolomb(r))
						for y := max(by, y0); y <= min(by+1, y1); y++ {
							for x := max(bx, x0); x <= min(bx+1, x1); x++ {
								if i := (y-y0)*nc.bw + x - x0; nc.in[i] {
									nc.v[k][i] = math.Max(0, math.Min(255, float64(shown[k][y*w+x])+float64(r)*qstep[k]))
								}
							}
						}
					}
				}
			}
		}
		r := res{cut: nc, born: born, bits: bits + b2f(revived), flat: flat, due: due}
		if born {
			fv := make([]float64, nc.bw*nc.bh)
			for y := y0; y <= y1; y++ {
				for x := x0; x <= x1; x++ {
					fv[(y-y0)*nc.bw+x-x0] = float64(src[0][y*w+x])
				}
			}
			r.dumpF = Cut{nc.bw, nc.bh, fv, nc.in}
			r.dumpS = Cut{nc.bw, nc.bh, nc.v[0], nc.in}
		}
		rs[t] = r
	})
	next := make(map[[3]uint32]*otex, n)
	var fb float64
	for t := range rs {
		r := rs[t]
		next[ids[t]] = r.cut
		if r.born {
			tt.Born++
		}
		if r.flat {
			tt.Flat++
		}
		if r.cut.pending {
			tt.Waiting++
		}
		switch {
		case r.keep && r.inherit:
			tt.Inherit++
		case r.keep && r.revived:
			tt.Hit++
			tt.HitBits += r.bits
			fb += r.bits
			if r.offChanged {
				tt.Offset++
			}
		case r.keep:
			tt.Keep++
			tt.OffBits += r.bits
			fb += r.bits
			if r.offChanged {
				tt.Offset++
			}
		case r.born:
			tt.Fresh++
			tt.BornSent++
			tt.BornBits += r.bits
			if r.flat {
				tt.BornFlat++
				tt.BornFlatBits += r.bits
			}
			fb += r.bits // a new triangle: known to be new, no which
			if len(tt.Dump) < 40 {
				tt.Dump = append(tt.Dump, [2]Cut{r.dumpF, r.dumpS})
			}
		case r.due:
			// the decoder knows whose it is: no which
			tt.Fresh++
			tt.DueSent++
			tt.DueBits += r.bits
			fb += r.bits
		default:
			tt.Fresh++
			tt.RefreshSent++
			tt.RefreshBits += r.bits
			if r.flat {
				tt.RefreshFlat++
				tt.RefreshFlatBits += r.bits
			}
			tt.WhichBits += 6
			fb += 6 + r.bits
		}
	}
	// the gone triangles' cuts kept a while; the ones back out of it
	tt.fno++
	if tt.dead == nil {
		tt.dead = map[[3]uint32]deadCut{}
	}
	for id, o := range tt.orig {
		if _, ok := next[id]; !ok {
			tt.dead[id] = deadCut{o, tt.fno}
		}
	}
	for id, d := range tt.dead {
		if _, ok := next[id]; ok || tt.fno-d.at > DeadAge {
			delete(tt.dead, id)
		}
	}
	tt.orig = next
	tt.Bytes = int(fb/8) + 2
	// the picture: each pixel of each triangle from its cut
	var out [3][]byte
	for k := 0; k < 3; k++ {
		out[k] = append([]byte(nil), shown[k]...)
	}
	for t, c := range corners {
		o := next[ids[t]]
		var mark *TriMark
		if !rs[t].keep {
			tt.Marked = append(tt.Marked, TriMark{Fresh: true, Flat: rs[t].flat})
			mark = &tt.Marked[len(tt.Marked)-1]
		}
		x0, y0, x1, y1 := triBox(c, w, h)
		for y := y0; y <= y1; y++ {
			for x := x0; x <= x1; x++ {
				wa, wb, wc, in := bary(c, float64(x), float64(y))
				if !in {
					continue
				}
				px := wa*o.c0[0][0] + wb*o.c0[1][0] + wc*o.c0[2][0]
				py := wa*o.c0[0][1] + wb*o.c0[1][1] + wc*o.c0[2][1]
				for k := 0; k < 3; k++ {
					if v, ok := o.sample(k, px, py); ok {
						out[k][y*w+x] = uint8(math.Max(0, math.Min(255, math.Round(v+o.off[k]))))
					}
				}
				if mark != nil {
					mark.Pixels = append(mark.Pixels, y*w+x)
				}
			}
		}
	}
	tt.pic = out
	return out
}

// Picture: the picture shown after the last frame (YCbCr planes).
func (tt *TriTex) Picture() [3][]byte { return tt.pic }
