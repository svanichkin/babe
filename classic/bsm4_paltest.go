package classic

import (
	"fmt"
	"math/bits"
	"os"
	"strconv"
	"strings"
	"time"
)

// The palette test (Encoder.PalTest, -paltest, measurements only: the file
// is unchanged). After the classic cells of the hybrid layer are drawn, the
// same pixels (Y, Cb, Cr) are coded without loss three more ways and the
// sizes printed beside the layer's own, so the ways of coding the colours
// compare at one quality:
//
//   - webp: as WebP lossless: the left or the top colour again, else a hit
//     in a cache of recent colours by hash (64 slots), else the colour as
//     differences from the left one.
//   - scc: as the palette mode of HEVC SCC (HEIC's screen tools): a cell of
//     at most 8 colours codes its palette (each entry of a predictor list of
//     the last 63 palette colours reused or not, then the new colours) and
//     an index map (the index above again, the left one again, or the
//     index); other cells as webp without the cache.
//   - pal: an adaptive short palette of 64 colours: every pixel the index
//     of the nearest entry (the left or the top pixel's index again, or the
//     index) and its difference from it (mostly none); the entry then
//     becomes the colour, so the palette follows the picture.
//
// Every way codes in the context coder with adaptive models, as the layer.

// palTreeCode codes v (0 to 2^n-1) through a binary tree of models.
func palTreeCode(s *symCoder, m []bitModel, v, n int) {
	node := 1
	for i := n - 1; i >= 0; i-- {
		b := uint32(v>>i) & 1
		s.bit(&m[node], b)
		node = node<<1 | int(b)
	}
}

// palResidual codes the colour c as channel differences from p.
type palResidual struct {
	z, s [3]bitModel
	mag  [3]uintModel
	all  [1]bitModel // all channels equal
}

func newPalResidual() *palResidual {
	r := &palResidual{}
	resetBitModels(r.z[:])
	resetBitModels(r.s[:])
	for k := range r.mag {
		resetBitModels(r.mag[k][:])
	}
	resetBitModels(r.all[:])
	return r
}

func (r *palResidual) code(s *symCoder, c, p [3]byte, n int, zeroFlag bool) {
	if zeroFlag {
		var nz uint32
		if c != p {
			nz = 1
		}
		if s.bit(&r.all[0], nz) == 0 {
			return
		}
	}
	for k := 0; k < n; k++ {
		d := int(c[k]) - int(p[k])
		s.signed(&r.z[k], &r.s[k], &r.mag[k], d)
	}
}

// palTest codes the classic cells' pixels of recs (luma, then chroma when
// present) the three ways and returns their sizes in bytes.
func palTest(masks []uint64, recs [][]byte, w, h int) (webp, scc, ours int) {
	n := len(recs)
	tilesX := (w + bsm3Tile - 1) / bsm3Tile
	const cn = bsm3Tile / bsm4HybridSide
	inCell := func(x, y int) bool {
		if x < 0 || y < 0 {
			return false
		}
		m := masks[(y/bsm3Tile)*tilesX+x/bsm3Tile]
		return m>>(((y%bsm3Tile)/bsm4HybridSide)*cn+(x%bsm3Tile)/bsm4HybridSide)&1 != 0
	}
	col := func(x, y int) (c [3]byte) {
		for k := 0; k < n; k++ {
			c[k] = recs[k][y*w+x]
		}
		return
	}
	key := func(c [3]byte) uint32 { return uint32(c[0])<<16 | uint32(c[1])<<8 | uint32(c[2]) }
	var cells [][2]int
	for cy := 0; cy+bsm4HybridSide <= h; cy += bsm4HybridSide {
		for cx := 0; cx+bsm4HybridSide <= w; cx += bsm4HybridSide {
			if inCell(cx, cy) {
				cells = append(cells, [2]int{cx, cy})
			}
		}
	}
	const S = bsm4HybridSide

	// webp
	{
		e := newCtxEncoder(nil)
		s := &symCoder{e: e}
		var eqL, eqT [4]bitModel
		var hit [2]bitModel
		resetBitModels(eqL[:])
		resetBitModels(eqT[:])
		resetBitModels(hit[:])
		idxM := make([]bitModel, 128)
		resetBitModels(idxM)
		res := newPalResidual()
		var cache [64]uint32
		cacheOK := [64]bool{}
		var prev [3]byte
		for _, cl := range cells {
			for y := cl[1]; y < cl[1]+S; y++ {
				for x := cl[0]; x < cl[0]+S; x++ {
					c := col(x, y)
					lok, tok := inCell(x-1, y), inCell(x, y-1)
					var l, t [3]byte
					if lok {
						l = col(x-1, y)
					}
					if tok {
						t = col(x, y-1)
					}
					ctx := 0
					if lok && tok && l == t {
						ctx = 1
					}
					done := false
					if lok {
						v := uint32(0)
						if c == l {
							v = 1
						}
						done = s.bit(&eqL[ctx], v) == 1
					}
					if !done && tok && !(lok && l == t) {
						v := uint32(0)
						if c == t {
							v = 1
						}
						done = s.bit(&eqT[ctx], v) == 1
					}
					hk := key(c) * 0x1e35a7bd >> 26
					if !done {
						v := uint32(0)
						if cacheOK[hk] && cache[hk] == key(c) {
							v = 1
						}
						if s.bit(&hit[0], v) == 1 {
							palTreeCode(s, idxM, int(hk), 6)
							done = true
						}
					}
					if !done {
						p := prev
						if lok {
							p = l
						} else if tok {
							p = t
						}
						res.code(s, c, p, n, false)
					}
					cache[hk], cacheOK[hk] = key(c), true
					prev = c
				}
			}
		}
		webp = len(e.finishShort())
	}

	// scc
	{
		e := newCtxEncoder(nil)
		s := &symCoder{e: e}
		var isPal, reuse, eqL, eqT, copyUp [4]bitModel
		resetBitModels(isPal[:])
		resetBitModels(reuse[:])
		resetBitModels(eqL[:])
		resetBitModels(eqT[:])
		resetBitModels(copyUp[:])
		var nNew uintModel
		resetBitModels(nNew[:])
		idxM := make([]bitModel, 16)
		resetBitModels(idxM)
		resNew, resLit := newPalResidual(), newPalResidual()
		var pred [][3]byte
		var prev [3]byte
		lastPal := 0
		for _, cl := range cells {
			var pal [][3]byte
			many := false
			for y := cl[1]; y < cl[1]+S && !many; y++ {
				for x := cl[0]; x < cl[0]+S; x++ {
					c := col(x, y)
					found := false
					for _, p := range pal {
						if p == c {
							found = true
							break
						}
					}
					if !found {
						if len(pal) == 8 {
							many = true
							break
						}
						pal = append(pal, c)
					}
				}
			}
			if many {
				s.bit(&isPal[lastPal], 0)
				lastPal = 0
				// The pixels as webp without the cache.
				for y := cl[1]; y < cl[1]+S; y++ {
					for x := cl[0]; x < cl[0]+S; x++ {
						c := col(x, y)
						lok, tok := inCell(x-1, y), inCell(x, y-1)
						var l, t [3]byte
						if lok {
							l = col(x-1, y)
						}
						if tok {
							t = col(x, y-1)
						}
						done := false
						if lok {
							v := uint32(0)
							if c == l {
								v = 1
							}
							done = s.bit(&eqL[2], v) == 1
						}
						if !done && tok && !(lok && l == t) {
							v := uint32(0)
							if c == t {
								v = 1
							}
							done = s.bit(&eqT[2], v) == 1
						}
						if !done {
							p := prev
							if lok {
								p = l
							} else if tok {
								p = t
							}
							resLit.code(s, c, p, n, false)
						}
						prev = c
					}
				}
				continue
			}
			s.bit(&isPal[lastPal], 1)
			lastPal = 1
			// The palette: reused predictor entries, then the new colours.
			var order [][3]byte
			inPal := func(c [3]byte) bool {
				for _, p := range pal {
					if p == c {
						return true
					}
				}
				return false
			}
			for _, p := range pred {
				v := uint32(0)
				if inPal(p) {
					v = 1
					order = append(order, p)
				}
				s.bit(&reuse[0], v)
				if len(order) == len(pal) {
					break
				}
			}
			var fresh [][3]byte
			for _, c := range pal {
				in := false
				for _, o := range order {
					if o == c {
						in = true
						break
					}
				}
				if !in {
					fresh = append(fresh, c)
				}
			}
			if len(order) < len(pal) {
				s.uint(&nNew, uint32(len(fresh)))
			}
			p := prev
			for _, c := range fresh {
				resNew.code(s, c, p, n, false)
				p = c
				order = append(order, c)
			}
			nb := bits.Len(uint(len(order) - 1))
			idxOf := func(c [3]byte) int {
				for i, o := range order {
					if o == c {
						return i
					}
				}
				return 0
			}
			var im [S][S]int
			for j := 0; j < S; j++ {
				for i := 0; i < S; i++ {
					k := idxOf(col(cl[0]+i, cl[1]+j))
					im[j][i] = k
					if len(order) == 1 {
						continue
					}
					if j > 0 {
						v := uint32(0)
						if k == im[j-1][i] {
							v = 1
						}
						if s.bit(&copyUp[0], v) == 1 {
							continue
						}
					}
					if i > 0 && !(j > 0 && im[j][i-1] == im[j-1][i]) {
						v := uint32(0)
						if k == im[j][i-1] {
							v = 1
						}
						if s.bit(&eqL[0], v) == 1 {
							continue
						}
					}
					palTreeCode(s, idxM, k, max(1, nb))
				}
			}
			prev = col(cl[0]+S-1, cl[1]+S-1)
			// The predictor list: this palette first, then the rest.
			np := append([][3]byte{}, order...)
			for _, q := range pred {
				if !inPal(q) && len(np) < 63 {
					np = append(np, q)
				}
			}
			pred = np
		}
		scc = len(e.finishShort())
	}

	// ours
	{
		const N = 64
		e := newCtxEncoder(nil)
		s := &symCoder{e: e}
		var eqL, eqT [3]bitModel
		resetBitModels(eqL[:])
		resetBitModels(eqT[:])
		idxM := make([]bitModel, 2*N)
		resetBitModels(idxM)
		res := newPalResidual()
		var pal [N][3]byte
		for i := range pal {
			v := byte(i * 255 / (N - 1))
			pal[i] = [3]byte{v, 128, 128}
			if n == 1 {
				pal[i] = [3]byte{v}
			}
		}
		idx := make([]int16, w*h)
		for _, cl := range cells {
			for y := cl[1]; y < cl[1]+S; y++ {
				for x := cl[0]; x < cl[0]+S; x++ {
					c := col(x, y)
					best, bd := 0, 1<<30
					for i, p := range pal {
						d := 0
						for k := 0; k < n; k++ {
							d += absInt(int(c[k]) - int(p[k]))
						}
						if d < bd {
							best, bd = i, d
							if d == 0 {
								break
							}
						}
					}
					lok, tok := inCell(x-1, y), inCell(x, y-1)
					li, ti := -1, -1
					if lok {
						li = int(idx[y*w+x-1])
					}
					if tok {
						ti = int(idx[(y-1)*w+x])
					}
					// Prefer the neighbours' entries when as near.
					if li >= 0 && best != li {
						d := 0
						for k := 0; k < n; k++ {
							d += absInt(int(c[k]) - int(pal[li][k]))
						}
						if d == bd {
							best = li
						}
					}
					if ti >= 0 && best != ti && best != li {
						d := 0
						for k := 0; k < n; k++ {
							d += absInt(int(c[k]) - int(pal[ti][k]))
						}
						if d == bd {
							best = ti
						}
					}
					ctx := 0
					if li >= 0 && li == ti {
						ctx = 1
					}
					done := false
					if li >= 0 {
						v := uint32(0)
						if best == li {
							v = 1
						}
						done = s.bit(&eqL[ctx], v) == 1
					}
					if !done && ti >= 0 && ti != li {
						v := uint32(0)
						if best == ti {
							v = 1
						}
						done = s.bit(&eqT[ctx], v) == 1
					}
					if !done {
						palTreeCode(s, idxM, best, 6)
					}
					res.code(s, c, pal[best], n, true)
					pal[best] = c
					idx[y*w+x] = int16(best)
				}
			}
		}
		ours = len(e.finishShort())
	}
	return
}

// palTestCells is our coder of the cells' colours (it started from webp): the cells' pixels in the image's raster
// order (the left, top, top-left and top-right neighbours known more
// often), the candidates left, top, top-right, top-left and the 8 most
// recent colours as flags in contexts of which neighbours agree, a cache
// of 1<<cacheBits colours, the rest as differences from the JPEG-LS median
// prediction per channel, chroma in the context of whether luma's was 0.
// palLZMin is the shortest backward reference (measurements).
var palLZMin = 8

// palLZHard is how many pixels of a backward reference the neighbours must
// miss for it to be taken (measurements).
var palLZHard = 3

func palTestCells(masks []uint64, recs [][]byte, w, h, cacheBits int, lz bool) int {
	n := len(recs)
	tilesX := (w + bsm3Tile - 1) / bsm3Tile
	const cn = bsm3Tile / bsm4HybridSide
	inCell := func(x, y int) bool {
		if x < 0 || y < 0 || x >= w {
			return false
		}
		m := masks[(y/bsm3Tile)*tilesX+x/bsm3Tile]
		return m>>(((y%bsm3Tile)/bsm4HybridSide)*cn+(x%bsm3Tile)/bsm4HybridSide)&1 != 0
	}
	col := func(x, y int) (c [3]byte) {
		for k := 0; k < n; k++ {
			c[k] = recs[k][y*w+x]
		}
		return
	}
	key := func(c [3]byte) uint32 { return uint32(c[0])<<16 | uint32(c[1])<<8 | uint32(c[2]) }
	e := newCtxEncoder(nil)
	s := &symCoder{e: e}
	const nc = 5 // candidates: left, top, top-right, top-left, recent
	var cand [nc][16]bitModel
	for k := range cand {
		resetBitModels(cand[k][:])
	}
	var hit [4]bitModel
	resetBitModels(hit[:])
	recentM := make([]bitModel, 16)
	resetBitModels(recentM)
	idxM := make([]bitModel, 2<<cacheBits)
	resetBitModels(idxM)
	var z, sg [3][3]bitModel
	var mag [3][3]uintModel
	for k := 0; k < 3; k++ {
		resetBitModels(z[k][:])
		resetBitModels(sg[k][:])
		for j := range mag[k] {
			resetBitModels(mag[k][j][:])
		}
	}
	cache := make([]uint32, 1<<cacheBits)
	cacheOK := make([]bool, 1<<cacheBits)
	var recent [8][3]byte
	nRecent := 0
	lastHit := 0
	var prev [3]byte
	update := func(c [3]byte) {
		hk := key(c) * 0x1e35a7bd >> (32 - cacheBits)
		cache[hk], cacheOK[hk] = key(c), true
		// Recent colours: move to front.
		at := nRecent
		for i := 0; i < nRecent; i++ {
			if recent[i] == c {
				at = i
				break
			}
		}
		if at == nRecent && nRecent < len(recent) {
			nRecent++
		}
		if at >= len(recent) {
			at = len(recent) - 1
		}
		copy(recent[1:at+1], recent[:at])
		recent[0] = c
		prev = c
	}
	// The cells' pixels in raster order, for the backward references.
	var seq []uint32
	var pos [][2]int32
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			if inCell(x, y) {
				seq = append(seq, key(col(x, y)))
				pos = append(pos, [2]int32{int32(x), int32(y)})
			}
		}
	}
	minLen, chainMax := palLZMin, 32
	head := map[uint64]int32{}
	link := make([]int32, len(seq))
	h3 := func(i int) uint64 {
		return uint64(seq[i])<<40 ^ uint64(seq[i+1])<<20 ^ uint64(seq[i+2])
	}
	var lzFlag [8]bitModel
	var lzRep [1]bitModel
	resetBitModels(lzFlag[:])
	resetBitModels(lzRep[:])
	var lzLen, lzDist uintModel
	resetBitModels(lzLen[:])
	resetBitModels(lzDist[:])
	matchLeft, lastDist, wasMatch := 0, 0, 0
	for i := range seq {
		x, y := int(pos[i][0]), int(pos[i][1])
		c := col(x, y)
		if lz && matchLeft == 0 {
			bestL, bestD := 0, 0
			run := func(j int) int {
				l := 0
				for i+l < len(seq) && seq[j+l] == seq[i+l] && l < 1<<16 {
					l++
				}
				return l
			}
			if i+3 <= len(seq) {
				j, ok := head[h3(i)]
				for k := 0; ok && k < chainMax && j >= 0; k++ {
					if l := run(int(j)); l > bestL {
						bestL, bestD = l, i-int(j)
					}
					j = link[j]
				}
			}
			rep := false
			if lastDist > 0 && i-lastDist >= 0 {
				if l := run(i - lastDist); l >= minLen && l+2 >= bestL {
					bestL, bestD, rep = l, lastDist, true
				}
			}
			// Worth it only over pixels the candidates would not give.
			hard := 0
			for k := i; k < i+bestL && hard < palLZHard; k++ {
				px, py := int(pos[k][0]), int(pos[k][1])
				pc := seq[k]
				if !(inCell(px-1, py) && key(col(px-1, py)) == pc) && !(inCell(px, py-1) && key(col(px, py-1)) == pc) {
					hard++
				}
			}
			v := uint32(0)
			if bestL >= minLen && hard >= palLZHard {
				v = 1
			}
			lc := 0
			if x > 0 && inCell(x-1, y) && col(x-1, y) == c {
				lc = 0
			}
			if inCell(x-1, y) && inCell(x, y-1) && col(x-1, y) == col(x, y-1) {
				lc = 1
			}
			if inCell(x-1, y) && inCell(x, y-1) && col(x-1, y) != col(x, y-1) {
				lc = 2
			}
			s.bit(&lzFlag[wasMatch*4+lc], v)
			wasMatch = int(v)
			if v == 1 {
				r := uint32(0)
				if rep {
					r = 1
				}
				s.bit(&lzRep[0], r)
				if !rep {
					s.uint(&lzDist, uint32(bestD-1)>>12)
					s.direct(uint32(bestD-1)&4095, 12)
				}
				s.uint(&lzLen, uint32(bestL-minLen))
				matchLeft, lastDist = bestL, bestD
			}
		}
		if lz && i+3 <= len(seq) {
			k := h3(i)
			if j, ok := head[k]; ok {
				link[i] = j
			} else {
				link[i] = -1
			}
			head[k] = int32(i)
		}
		if matchLeft > 0 {
			matchLeft--
			update(c)
			continue
		}
		{
			var nb [4][3]byte
			var ok [4]bool
			for k, d := range [4][2]int{{-1, 0}, {0, -1}, {1, -1}, {-1, -1}} {
				if inCell(x+d[0], y+d[1]) {
					ok[k], nb[k] = true, col(x+d[0], y+d[1])
				}
			}
			// Context: which known neighbours agree.
			ctx := 0
			if ok[0] && ok[1] && nb[0] == nb[1] {
				ctx |= 1
			}
			if ok[1] && ok[2] && nb[1] == nb[2] {
				ctx |= 2
			}
			if ok[0] && ok[3] && nb[0] == nb[3] {
				ctx |= 4
			}
			if ok[1] && ok[3] && nb[1] == nb[3] {
				ctx |= 8
			}
			done := false
			var tried [][3]byte
			isTried := func(v [3]byte) bool {
				for _, t := range tried {
					if t == v {
						return true
					}
				}
				return false
			}
			for k := 0; k < 4 && !done; k++ {
				if !ok[k] || isTried(nb[k]) {
					continue
				}
				tried = append(tried, nb[k])
				v := uint32(0)
				if c == nb[k] {
					v = 1
				}
				done = s.bit(&cand[k][ctx], v) == 1
			}
			if !done && nRecent > 0 {
				// The recent colours not yet tried, by recency.
				var list [][3]byte
				for i := 0; i < nRecent; i++ {
					if !isTried(recent[i]) {
						list = append(list, recent[i])
					}
				}
				if len(list) > 0 {
					at := -1
					for i, r := range list {
						if r == c {
							at = i
							break
						}
					}
					v := uint32(0)
					if at >= 0 {
						v = 1
					}
					if s.bit(&cand[4][min(ctx, 15)], v) == 1 {
						palTreeCode(s, recentM, at, 3)
						done = true
					}
				}
			}
			hk := key(c) * 0x1e35a7bd >> (32 - cacheBits)
			if !done {
				v := uint32(0)
				if cacheOK[hk] && cache[hk] == key(c) {
					v = 1
				}
				if s.bit(&hit[lastHit], v) == 1 {
					palTreeCode(s, idxM, int(hk), cacheBits)
					done = true
					lastHit = 1
				} else {
					lastHit = 0
				}
			}
			if !done {
				var yz int
				for k := 0; k < n; k++ {
					var p int
					switch {
					case ok[0] && ok[1] && ok[3]:
						l, t, d := int(nb[0][k]), int(nb[1][k]), int(nb[3][k])
						switch {
						case d >= max(l, t):
							p = min(l, t)
						case d <= min(l, t):
							p = max(l, t)
						default:
							p = l + t - d
						}
					case ok[0]:
						p = int(nb[0][k])
					case ok[1]:
						p = int(nb[1][k])
					default:
						p = int(prev[k])
					}
					cx := 0
					if k > 0 {
						cx = 1 + min(1, yz)
					}
					d := int(c[k]) - p
					s.signed(&z[k][cx], &sg[k][cx], &mag[k][cx], d)
					if k == 0 {
						yz = absInt(d)
					}
				}
			}
			update(c)
		}
	}
	return len(e.finishShort())
}

// reportPalTest prints the palette test of the layer.
func reportPalTest(masks []uint64, recs, srcs [][]byte, w, h, layer int) {
	cells := 0
	for _, m := range masks {
		cells += bits.OnesCount64(m)
	}
	cm := len(encodeCellFlags(masks, w, h))
	wb, sc, ou := palTest(masks, recs, w, h)
	w2 := palTestCells(masks, recs, w, h, 8, false)
	if v, err := strconv.Atoi(os.Getenv("PALHARD")); err == nil {
		palLZHard = v
	}
	if v, err := strconv.Atoi(os.Getenv("PALMIN")); err == nil {
		palLZMin = v
	}
	w3 := palTestCells(masks, recs, w, h, 8, true)
	fmt.Fprintf(os.Stderr, "paltest cells %d layer %d webp %d scc %d pal %d cc %d cclz %d\n", cells, layer, wb+cm, sc+cm, ou+cm, w2+cm, w3+cm)
	tols := os.Getenv("PALTOL")
	if tols == "" {
		tols = "0"
	}
	for _, t := range strings.Split(tols, ",") {
		tol, _ := strconv.Atoi(t)
		b, d, dt := palTestCellsNear(masks, recs, srcs, w, h, tol, 8)
		fmt.Fprintf(os.Stderr, "paltest near tol %d bytes %d dsse %.0f ms %.1f\n", tol, b+cm, d, float64(dt.Microseconds())/1000)
	}
}

// palTestCellsNear is palTestCells with backward references by 2D offsets and, with
// tol > 0, near matches: a candidate (a neighbour, a recent colour, a
// reference's pixel) is taken when every channel is within tol of the
// layer's pixel, the rest coded as JPEG-LS near-lossless (residuals in
// steps of 2tol+1), everything predicted from the pixels as reconstructed.
// It returns the bytes, the change of the cells' squared RGB error against
// the source srcs (Y, Cb, Cr) and the time taken.
func palTestCellsNear(masks []uint64, recs, srcs [][]byte, w, h, tol, cacheBits int) (int, float64, time.Duration) {
	t0 := time.Now()
	n := len(recs)
	tilesX := (w + bsm3Tile - 1) / bsm3Tile
	const cn = bsm3Tile / bsm4HybridSide
	inCell := func(x, y int) bool {
		if x < 0 || y < 0 || x >= w || y >= h {
			return false
		}
		m := masks[(y/bsm3Tile)*tilesX+x/bsm3Tile]
		return m>>(((y%bsm3Tile)/bsm4HybridSide)*cn+(x%bsm3Tile)/bsm4HybridSide)&1 != 0
	}
	out := make([][]byte, n)
	for k := range out {
		out[k] = make([]byte, w*h)
	}
	tgt := func(x, y int) (c [3]byte) {
		for k := 0; k < n; k++ {
			c[k] = recs[k][y*w+x]
		}
		return
	}
	got := func(x, y int) (c [3]byte) {
		for k := 0; k < n; k++ {
			c[k] = out[k][y*w+x]
		}
		return
	}
	put := func(x, y int, c [3]byte) {
		for k := 0; k < n; k++ {
			out[k][y*w+x] = c[k]
		}
	}
	near := func(a, b [3]byte) bool {
		for k := 0; k < n; k++ {
			if absInt(int(a[k])-int(b[k])) > tol {
				return false
			}
		}
		return true
	}
	key := func(c [3]byte) uint32 { return uint32(c[0])<<16 | uint32(c[1])<<8 | uint32(c[2]) }
	e := newCtxEncoder(nil)
	s := &symCoder{e: e}
	var cand [5][16]bitModel
	for k := range cand {
		resetBitModels(cand[k][:])
	}
	var hit [2]bitModel
	resetBitModels(hit[:])
	recentM := make([]bitModel, 16)
	resetBitModels(recentM)
	idxM := make([]bitModel, 2<<cacheBits)
	resetBitModels(idxM)
	var z, sg [3][3]bitModel
	var mag [3][3]uintModel
	for k := 0; k < 3; k++ {
		resetBitModels(z[k][:])
		resetBitModels(sg[k][:])
		for j := range mag[k] {
			resetBitModels(mag[k][j][:])
		}
	}
	cache := make([]uint32, 1<<cacheBits)
	cacheOK := make([]bool, 1<<cacheBits)
	var recent [8][3]byte
	nRecent, lastHit := 0, 0
	var prev [3]byte
	update := func(c [3]byte) {
		hk := key(c) * 0x1e35a7bd >> (32 - cacheBits)
		cache[hk], cacheOK[hk] = key(c), true
		at := nRecent
		for i := 0; i < nRecent; i++ {
			if recent[i] == c {
				at = i
				break
			}
		}
		if at == nRecent && nRecent < len(recent) {
			nRecent++
		}
		if at >= len(recent) {
			at = len(recent) - 1
		}
		copy(recent[1:at+1], recent[:at])
		recent[0] = c
		prev = c
	}
	// The cells' pixels in raster order.
	var pos [][2]int32
	var seq []uint32
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			if inCell(x, y) {
				pos = append(pos, [2]int32{int32(x), int32(y)})
				seq = append(seq, key(tgt(x, y)))
			}
		}
	}
	// Backward references by 2D offsets: candidates from a hash of three
	// target colours, checked against the reconstruction.
	const minLen, chainMax = 8, 32
	head := map[uint64]int32{}
	link := make([]int32, len(seq))
	h3 := func(i int) uint64 {
		return uint64(seq[i])<<40 ^ uint64(seq[i+1])<<20 ^ uint64(seq[i+2])
	}
	var lzFlag [8]bitModel
	var lzRep, lzShort [1]bitModel
	resetBitModels(lzFlag[:])
	resetBitModels(lzRep[:])
	resetBitModels(lzShort[:])
	shortM := make([]bitModel, 256)
	resetBitModels(shortM)
	var lzLen, lzDy uintModel
	resetBitModels(lzLen[:])
	resetBitModels(lzDy[:])
	var dxZ, dxS [1]bitModel
	resetBitModels(dxZ[:])
	resetBitModels(dxS[:])
	var dxM uintModel
	resetBitModels(dxM[:])
	// The short offsets: up to 7 rows up and 8 pixels either way (left
	// only on the same row): 127 codes.
	shortIdx := func(dx, dy int) int {
		switch {
		case dy == 0 && dx >= 1 && dx <= 8:
			return dx - 1
		case dy >= 1 && dy <= 7 && dx >= -8 && dx <= 8:
			return 8 + (dy-1)*17 + dx + 8
		}
		return -1
	}
	matchLeft, wasMatch := 0, 0
	var off, lastOff [2]int // the source is (x - off[0], y - off[1])
	// run is how many pixels from i on copy within tol from offset o.
	run := func(i int, o [2]int) int {
		l := 0
		for i+l < len(seq) && l < 1<<16 {
			x, y := int(pos[i+l][0]), int(pos[i+l][1])
			sx, sy := x-o[0], y-o[1]
			if !inCell(sx, sy) || sy > y || sy == y && sx >= x {
				break
			}
			// A source inside the run is copied already.
			var sc [3]byte
			if sy*w+sx >= int(pos[i][1])*w+int(pos[i][0]) {
				break
			}
			sc = got(sx, sy)
			if !near(sc, tgt(x, y)) {
				break
			}
			l++
		}
		return l
	}
	var sse0, sse1 float64
	for i := range seq {
		x, y := int(pos[i][0]), int(pos[i][1])
		c := tgt(x, y)
		if matchLeft == 0 {
			bestL, rep := 0, false
			var best [2]int
			if lastOff != [2]int{} {
				if l := run(i, lastOff); l >= minLen {
					bestL, best, rep = l, lastOff, true
				}
			}
			if i+3 <= len(seq) {
				j, ok := head[h3(i)]
				for k := 0; ok && k < chainMax && j >= 0; k++ {
					o := [2]int{x - int(pos[j][0]), y - int(pos[j][1])}
					if l := run(i, o); l > bestL+2 {
						bestL, best, rep = l, o, false
					}
					j = link[j]
				}
			}
			hard := 0
			for k := i; k < i+bestL && hard < 3; k++ {
				px, py := int(pos[k][0]), int(pos[k][1])
				pc := tgt(px, py)
				if !(inCell(px-1, py) && near(tgt(px-1, py), pc)) && !(inCell(px, py-1) && near(tgt(px, py-1), pc)) {
					hard++
				}
			}
			v := uint32(0)
			if bestL >= minLen && hard >= 3 {
				v = 1
			}
			lc := 0
			if inCell(x-1, y) && inCell(x, y-1) {
				if got(x-1, y) == got(x, y-1) {
					lc = 1
				} else {
					lc = 2
				}
			}
			s.bit(&lzFlag[wasMatch*4+lc], v)
			wasMatch = int(v)
			if v == 1 {
				r := uint32(0)
				if rep {
					r = 1
				}
				s.bit(&lzRep[0], r)
				if !rep {
					si := shortIdx(best[0], best[1])
					sv := uint32(0)
					if si >= 0 {
						sv = 1
					}
					s.bit(&lzShort[0], sv)
					if si >= 0 {
						palTreeCode(s, shortM, si, 7)
					} else {
						s.uint(&lzDy, uint32(best[1]))
						s.signed(&dxZ[0], &dxS[0], &dxM, best[0])
					}
				}
				s.uint(&lzLen, uint32(min(bestL-minLen, 1<<16)))
				matchLeft, off, lastOff = bestL, best, best
			}
		}
		if i+3 <= len(seq) {
			k := h3(i)
			if j, ok := head[k]; ok {
				link[i] = j
			} else {
				link[i] = -1
			}
			head[k] = int32(i)
		}
		var o [3]byte
		if matchLeft > 0 {
			matchLeft--
			o = got(x-off[0], y-off[1])
		} else {
			var nb [4][3]byte
			var ok [4]bool
			for k, d := range [4][2]int{{-1, 0}, {0, -1}, {1, -1}, {-1, -1}} {
				if inCell(x+d[0], y+d[1]) && (d[1] < 0 || d[0] < 0) {
					ok[k], nb[k] = true, got(x+d[0], y+d[1])
				}
			}
			ctx := 0
			if ok[0] && ok[1] && nb[0] == nb[1] {
				ctx |= 1
			}
			if ok[1] && ok[2] && nb[1] == nb[2] {
				ctx |= 2
			}
			if ok[0] && ok[3] && nb[0] == nb[3] {
				ctx |= 4
			}
			if ok[1] && ok[3] && nb[1] == nb[3] {
				ctx |= 8
			}
			done := false
			var tried [][3]byte
			isTried := func(v [3]byte) bool {
				for _, t := range tried {
					if t == v {
						return true
					}
				}
				return false
			}
			for k := 0; k < 4 && !done; k++ {
				if !ok[k] || isTried(nb[k]) {
					continue
				}
				tried = append(tried, nb[k])
				v := uint32(0)
				if near(nb[k], c) {
					v = 1
				}
				if s.bit(&cand[k][ctx], v) == 1 {
					done, o = true, nb[k]
				}
			}
			if !done && nRecent > 0 {
				var list [][3]byte
				for i := 0; i < nRecent; i++ {
					if !isTried(recent[i]) {
						list = append(list, recent[i])
					}
				}
				if len(list) > 0 {
					at := -1
					for i, r := range list {
						if near(r, c) {
							at = i
							break
						}
					}
					v := uint32(0)
					if at >= 0 {
						v = 1
					}
					if s.bit(&cand[4][ctx], v) == 1 {
						palTreeCode(s, recentM, at, 3)
						done, o = true, list[at]
					}
				}
			}
			hk := key(c) * 0x1e35a7bd >> (32 - cacheBits)
			if !done {
				v := uint32(0)
				if cacheOK[hk] && cache[hk] == key(c) {
					v = 1
				}
				if s.bit(&hit[lastHit], v) == 1 {
					palTreeCode(s, idxM, int(hk), cacheBits)
					done, o, lastHit = true, c, 1
				} else {
					lastHit = 0
				}
			}
			if !done {
				st := 2*tol + 1
				var yz int
				for k := 0; k < n; k++ {
					var p int
					switch {
					case ok[0] && ok[1] && ok[3]:
						l, t, d := int(nb[0][k]), int(nb[1][k]), int(nb[3][k])
						switch {
						case d >= max(l, t):
							p = min(l, t)
						case d <= min(l, t):
							p = max(l, t)
						default:
							p = l + t - d
						}
					case ok[0]:
						p = int(nb[0][k])
					case ok[1]:
						p = int(nb[1][k])
					default:
						p = int(prev[k])
					}
					d := int(c[k]) - p
					q := (absInt(d) + tol) / st
					if d < 0 {
						q = -q
					}
					cx := 0
					if k > 0 {
						cx = 1 + min(1, yz)
					}
					s.signed(&z[k][cx], &sg[k][cx], &mag[k][cx], q)
					if k == 0 {
						yz = absInt(q)
					}
					o[k] = byte(max(0, min(255, p+q*st)))
				}
			}
		}
		put(x, y, o)
		update(o)
		if srcs != nil && n == 3 {
			sy, scb, scr := srcs[0][y*w+x], srcs[1][y*w+x], srcs[2][y*w+x]
			r0, g0, b0, _ := ycbcrPixel(sy, scb, scr)
			r1, g1, b1, _ := ycbcrPixel(c[0], c[1], c[2])
			r2, g2, b2, _ := ycbcrPixel(o[0], o[1], o[2])
			sq := func(a, b byte) float64 { d := float64(a) - float64(b); return d * d }
			sse0 += sq(r1, r0) + sq(g1, g0) + sq(b1, b0)
			sse1 += sq(r2, r0) + sq(g2, g0) + sq(b2, b0)
		}
	}
	return len(e.finishShort()), sse1 - sse0, time.Since(t0)
}
