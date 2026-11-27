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
	Tol      float64
	CacheMax int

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
	Bytes                  int
	Marked                 []TriMark // the triangles sent this frame (from the cache or new) and their pixels
}

// TriMark: a triangle sent this frame.
type TriMark struct {
	Fresh  bool
	Pixels []int
}

type ttex struct {
	s int
	v [3][]float64
}

var ttWt = [3]float64{1, 0.5, 0.5}

func ttSide(area float64) int {
	switch {
	case area < 24:
		return 4
	case area < 120:
		return 8
	}
	return 16
}

var ttSamples = map[int][][3]float64{}

// ttTablesOnce: the samples' and the turns' tables made before any thread
// reads them.
var ttTablesOnce sync.Once

func ttTables() {
	for _, s := range []int{4, 5, 8, 16} {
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
	tt.Tris, tt.Keep, tt.Hit, tt.Fresh = len(corners), 0, 0, 0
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
		area := math.Abs((c[1][0]-c[0][0])*(c[2][1]-c[0][1])-(c[1][1]-c[0][1])*(c[2][0]-c[0][0])) / 2
		s := ttSide(area)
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
		if !ok || d.s != s {
			d = cut(shown, c, s) // a new triangle: the picture under it, free
			put(d)               // both ends have it: the cache too
		}
		if mse(target, d, e0) <= tt.Tol {
			tt.Keep++
			next[key] = d
			continue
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
		nt := ttex{s: s}
		for k := 0; k < 3; k++ {
			for i := range target.v[k] {
				r := int(math.Round((target.v[k][i] - d.v[k][i]) / qstep[k]))
				newBits += float64(sgolomb(r))
				nt.v[k] = append(nt.v[k], d.v[k][i]+float64(r)*qstep[k])
			}
		}
		hitBits := idxBits + 4 // the number, the luma's offset
		if best >= 0 && bestE <= tt.Tol && hitBits < newBits {
			sent[key] = false
			tt.Hit++
			fb += 6 + hitBits
			ct := cands[best].t
			nd := ttex{s: s}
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
			next[key] = nt
			put(nt)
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
