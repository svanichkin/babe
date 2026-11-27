package brushpaint

import (
	"math"
	"sort"
	"sync"
)

// Blue: colour points placed by blue noise. A 64 x 64 blue-noise mask (the
// same at both ends, made once) and a density level a 16 x 16 block (sent:
// 3 bits a block, then the raised ones) decide where points are: a pixel
// holds one where its mask rank is under its block's density. No grid: the
// points are spread evenly at random, dense on detail, sparse on flat. The
// picture between them is filled by their triangles (Delaunay), each
// colour blended toward its neighbours'.
//
// The points are anchors: they move with the picture (the motion field),
// the density map too; both ends then drop a point within half its spacing
// of an older one and add the mask's points where none is within 0.7 of the
// block's spacing (their colours sent). A frame sends the field, the blocks
// raised, the new points' colours and new colours of the points whose
// colour is off, while a byte takes away LambdaMin of error. Counts in
// exp-Golomb codes.
type Blue struct {
	LambdaMin float64
	MaxB      int
	Motion    bool
	// RefreshLambda (0: none): once a motion stops, the blocks that moved
	// and have stood still blueStill frames (their neighbours too) are drawn
	// again at this price of a byte (denser, truer colours), once, until
	// they move again (as split's and block's refresh).
	RefreshLambda float64
	// NoColour: the points carry no colours (the textures do): no colour
	// fixes, a new point's colour not sent; the points only the geometry
	NoColour bool
	// Revive: a new point near the place of a gone one (within
	// reviveDist, at most ReviveAge frames ago) whose neighbours then are
	// mostly still here takes its id back (its triangles come back); the
	// decoder does the same from what it knows
	Revive bool
	// RangeMotion: the motion's corrections told by an adaptive range
	// coder (a flag a tracking point in order, its context the
	// neighbours; "as the nearest corrected neighbour's"; else the two
	// parts), its bits the ideal code length
	RangeMotion bool

	w, h, bw, bh int
	lvl          []int8
	pts          []bpoint
	t, sm, c     [3][]float64
	prevY        []float64
	pw           []mweight
	sup, supAt   []int32
	supW         []float64 // each support entry's weight
	started      bool
	lastLambda   float64
	madeAt       float64 // the least price the points were placed for
	newMark      byte
	// the blocks' motion: frames still, frames moving in a row, moved
	// since their refresh, refreshed (held there until they move)
	bstill, brun []uint16
	rough, held  []bool
	// kept from frame to frame, made again only where needed: the
	// triangles (while no point comes or goes and none turns over), the
	// blocks' detail (where the picture moved)
	tri       [][3]int
	triSign   float64
	mesh      *tmesh
	inMesh    map[uint32]bool
	nextID    uint32
	idByID    []int32 // a point's index by its id (-1: gone)
	gonePos   map[uint32]point
	det       [][blueLevels]float64
	lvlBefore []int8
	// the anchor frame of the motion, the field applied since it, its age
	anchorY      []float64
	appX, appY   []float64
	anchorAge    int
	triangulated int
	tmpl         map[uint32][]float64 // what each tracking point looks for (the coder's)
	mm           motionModel          // the range coder's model of the motion (both ends)
	recent       map[uint32]gonePoint // the points gone lately (Revive)
	frameNo      int
}

// gonePoint: a point gone, where, its neighbours then, the frame.
type gonePoint struct {
	p    point
	ring []uint32
	at   int
}

// ReviveAge, DeadAge: how many frames the gone points and the gone
// triangles' cuts are kept (the hits on call1 and call3: 97% within 120)
const ReviveAge, DeadAge = 120, 120

const reviveDist = 2.0

type bpoint struct {
	id     uint32 // lasting (the triangles' vertices)
	x, y   float64
	vx, vy float64 // its motion the frame before (both ends)
	col    [3]float64
	sp     float64 // the spacing it was made at
	fixed  bool    // the frame's border: never moves
	trk    bool    // a tracking point this frame
	mark   byte
}

// BStats of a frame.
type BStats struct {
	Bytes, Points, Fixed, Added, Dropped, Raised, Lowered int
	Revived                                               int // of the added, a gone point's id back
	MotionBytes, Moved                                    int
	MapBits, NewBits, FixBits                             int
	Refreshed                                             int // blocks drawn again after a motion
	Rough, MovingBlocks                                   int // blocks waiting for a refresh; moving now
	Triangulated                                          int // times the triangles were made again
	// the motion sent: corrections, their which-point (gap) and vector bits,
	// their sizes in quarters (|dx|+|dy| 1, 2, 3-4, 5-8, more), how many
	// equal a tracking neighbour's correction sent this frame; the tracking
	// points
	TrkSent, TrkGapBits, TrkVecBits, TrkSameAsNeighbour, Trackers int
	TrkSize                                                       [5]int
	Lambda, PSNR                                                  float64
}

// blueMoveMean: a block moves when one of its 8 x 8s' luma differs from the
// frame before by more than this a pixel on average; blueMoveRun: it is
// rough once it has moved this many frames in a row; blueStill: refreshed
// once it has stood still this many (as split video's).
const (
	blueMoveMean = 4
	blueMoveRun  = 3
	blueStill    = 3
)

const (
	blueTile   = 64
	blueBlock  = 16
	blueLevels = 8
)

// blueSpacing: a level's spacing between points, 32 px at 0 to 2.8 at 7.
func blueSpacing(l int8) float64 { return 32 / math.Pow(math.Sqrt2, float64(l)) }

var (
	blueRank [blueTile * blueTile]int32
	blueOnce sync.Once
)

// makeBlue: the mask's ranks by void and cluster: each next pixel is the
// largest void (the least energy of a Gaussian around the chosen, on a
// torus); its rank is its turn.
func makeBlue() {
	const n = blueTile * blueTile
	const sigma = 1.5
	var energy [n]float64
	var taken [n]bool
	g := make([]float64, blueTile)
	for d := 0; d < blueTile; d++ {
		dd := float64(min(d, blueTile-d))
		g[d] = math.Exp(-dd * dd / (2 * sigma * sigma))
	}
	for r := 0; r < n; r++ {
		best := -1
		for i := 0; i < n; i++ {
			if !taken[i] && (best < 0 || energy[i] < energy[best]) {
				best = i
			}
		}
		taken[best] = true
		blueRank[best] = int32(r)
		bx, by := best%blueTile, best/blueTile
		for y := 0; y < blueTile; y++ {
			gy := g[(y-by+blueTile)%blueTile]
			for x := 0; x < blueTile; x++ {
				energy[y*blueTile+x] += gy * g[(x-bx+blueTile)%blueTile]
			}
		}
	}
}

// spacingAt: the spacing at a pixel, the blocks' levels blended between
// their centres (no square edges where the density changes).
func (b *Blue) spacingAt(x, y float64) float64 {
	fx := (x - blueBlock/2) / blueBlock
	fy := (y - blueBlock/2) / blueBlock
	i := max(0, min(b.bw-2, int(math.Floor(fx))))
	j := max(0, min(b.bh-2, int(math.Floor(fy))))
	tx := max(0, min(1, fx-float64(i)))
	ty := max(0, min(1, fy-float64(j)))
	if b.bw < 2 || b.bh < 2 {
		return blueSpacing(b.lvl[0])
	}
	l := func(i, j int) float64 { return float64(b.lvl[j*b.bw+i]) }
	lv := (1-ty)*((1-tx)*l(i, j)+tx*l(i+1, j)) + ty*((1-tx)*l(i, j+1)+tx*l(i+1, j+1))
	return 32 / math.Pow(math.Sqrt2, lv)
}

func (b *Blue) maskHas(x, y int, s float64) bool {
	return float64(blueRank[(y%blueTile)*blueTile+x%blueTile]) < float64(blueTile*blueTile)/(s*s)
}

func (b *Blue) blockOf(x, y float64) int {
	bx := max(0, min(b.bw-1, int(x)/blueBlock))
	by := max(0, min(b.bh-1, int(y)/blueBlock))
	return by*b.bw + bx
}

// colourNew: a new point's colour, the frame's there (smoothed), sent as a
// difference from the canvas there.
func (b *Blue) colourNew(x, y int, nb *int) [3]float64 {
	o := y*b.w + x
	var col [3]float64
	for k := 0; k < 3; k++ {
		lv := int(math.Round(b.sm[k][o] / colStep[k]))
		pl := int(math.Round(b.c[k][o] / colStep[k]))
		col[k] = math.Min(255, float64(lv)*colStep[k])
		if !b.NoColour {
			*nb += sgolomb(lv - pl)
		}
	}
	return col
}

// Frame codes a frame and returns the canvas as the decoder has it.
func (b *Blue) Frame(src [3][]byte, w, h int) ([3][]byte, BStats) {
	blueOnce.Do(makeBlue)
	if w != b.w || h != b.h {
		*b = Blue{LambdaMin: b.LambdaMin, MaxB: b.MaxB, Motion: b.Motion, RefreshLambda: b.RefreshLambda, NoColour: b.NoColour, Revive: b.Revive, RangeMotion: b.RangeMotion, w: w, h: h}
		b.bw, b.bh = (w+blueBlock-1)/blueBlock, (h+blueBlock-1)/blueBlock
		for k := 0; k < 3; k++ {
			b.t[k], b.sm[k], b.c[k] = make([]float64, w*h), make([]float64, w*h), make([]float64, w*h)
		}
		b.prevY = make([]float64, w*h)
		b.pw = make([]mweight, w*h)
	}
	for k := 0; k < 3; k++ {
		for i := range b.t[k] {
			b.t[k][i] = float64(src[k][i])
		}
		// 3 x 3 means by an integral (whole numbers: the same sums)
		ii := integral(b.t[k], w, h)
		for y := 0; y < h; y++ {
			y0, y1 := max(0, y-1), min(h-1, y+1)
			for x := 0; x < w; x++ {
				x0, x1 := max(0, x-1), min(w-1, x+1)
				b.sm[k][y*w+x] = rectSum(ii, w, h, x0, y0, x1, y1) / float64((x1-x0+1)*(y1-y0+1))
			}
		}
	}
	for i := range b.pts {
		b.pts[i].mark, b.pts[i].trk = MarkStill, false
	}
	// another quality: the points placed afresh for it (they only ever
	// get denser by themselves)
	if b.started && b.LambdaMin != b.madeAt {
		b.started, b.lastLambda = false, 0
	}
	var st BStats
	nb := 16
	lambda := 4e5
	if b.lastLambda > 0 {
		lambda = min(4e5, 16*b.lastLambda)
	}
	lmin := max(0.5, b.LambdaMin)
	if !b.started {
		b.lvl = make([]int8, b.bw*b.bh)
		b.bstill, b.brun = make([]uint16, b.bw*b.bh), make([]uint16, b.bw*b.bh)
		b.rough, b.held = make([]bool, b.bw*b.bh), make([]bool, b.bw*b.bh)
		b.pts = b.pts[:0]
		for k := 0; k < 3; k++ {
			clear(b.c[k])
		}
		// the border's points, every 8 pixels, fixed
		b.newMark = MarkRebuilt
		var prev [3]int
		addFixed := func(x, y int) {
			o := y*w + x
			var col [3]float64
			for k := 0; k < 3; k++ {
				lv := int(math.Round(b.sm[k][o] / colStep[k]))
				col[k] = math.Min(255, float64(lv)*colStep[k])
				nb += sgolomb(lv - prev[k])
				prev[k] = lv
			}
			b.nextID++
			b.pts = append(b.pts, bpoint{id: b.nextID, x: float64(x), y: float64(y), col: col, sp: blueSpacing(blueLevels - 1), fixed: true, mark: MarkRebuilt})
		}
		for x := 0; x < w; x += 8 {
			addFixed(x, 0)
			addFixed(x, h-1)
		}
		addFixed(w-1, 0)
		addFixed(w-1, h-1)
		for y := 8; y < h-1; y += 8 {
			addFixed(0, y)
			addFixed(w-1, y)
		}
		b.tri, b.mesh = nil, nil
		b.detail(nil)
		copy(b.lvl, b.levels(lmin, 1))
		st.MapBits += 3 * len(b.lvl)
		nb += 3 * len(b.lvl)
		b.started = true
		b.madeAt = b.LambdaMin
	} else if b.Motion {
		var mbits int
		st.Moved, mbits = b.movePoints(lambda, &st)
		st.MotionBytes = (mbits + 7) / 8
		nb += mbits
	}
	// the blocks' motion (the camera's frame against the one before), and
	// the refresh: the rough ones still long enough, their neighbours too
	var refresh []bool
	var mv []bool // the blocks moving now (nil: the first frame)
	if st.MapBits == 0 {
		anyMoving := false
		mv = make([]bool, b.bw*b.bh)
		for by := 0; by < b.bh; by++ {
			for bx := 0; bx < b.bw; bx++ {
				i := by*b.bw + bx
				for sy := by * blueBlock; sy < min(h, (by+1)*blueBlock) && !mv[i]; sy += 8 {
					for sx := bx * blueBlock; sx < min(w, (bx+1)*blueBlock) && !mv[i]; sx += 8 {
						var sum float64
						n := 0
						for y := sy; y < min(h, sy+8); y++ {
							for x := sx; x < min(w, sx+8); x++ {
								sum += math.Abs(b.t[0][y*w+x] - b.prevY[y*w+x])
								n++
							}
						}
						mv[i] = sum > blueMoveMean*float64(n)
					}
				}
				if mv[i] {
					st.MovingBlocks++
					anyMoving = true
					b.bstill[i], b.held[i] = 0, false
					if b.brun[i] < 1<<15 {
						b.brun[i]++
					}
					b.rough[i] = b.rough[i] || b.brun[i] >= blueMoveRun
				} else {
					b.brun[i] = 0
					if b.bstill[i] < 1<<15 {
						b.bstill[i]++
					}
				}
			}
		}
		_ = anyMoving
		for _, r := range b.rough {
			if r {
				st.Rough++
			}
		}
		if b.RefreshLambda > 0 && b.RefreshLambda < lmin {
			// local: a rough block whose neighbours too have stood still
			// long enough (the head stopped, a hand elsewhere may move)
			calm := func(i int) bool {
				bx, by := i%b.bw, i/b.bw
				for y := max(0, by-1); y <= min(b.bh-1, by+1); y++ {
					for x := max(0, bx-1); x <= min(b.bw-1, bx+1); x++ {
						if b.bstill[y*b.bw+x] < blueStill {
							return false
						}
					}
				}
				return true
			}
			for i := range b.rough {
				if b.rough[i] && calm(i) {
					if refresh == nil {
						refresh = make([]bool, len(b.rough))
					}
					refresh[i] = true
					b.rough[i], b.held[i] = false, true
					st.Refreshed++
				}
			}
		}
	}
	copy(b.prevY, b.t[0])
	b.newMark = MarkSplit
	if st.MapBits == 0 {
		// the density follows the frame's detail both ways: up to what the
		// price asks for, down only once it asks for less even at half the
		// price (no back and forth); the changed blocks sent
		b.detail(b.grow1(mv)) // the detail anew where the picture moved
		b.lvlBefore = append(b.lvlBefore[:0], b.lvl...)
		up, keep := b.levels(lmin, 1), b.levels(lmin, 0.5)
		if refresh != nil {
			// a refreshed block: as dense as the refresh's price asks; held
			// there (not lowered) until it moves
			upR := b.levels(b.RefreshLambda, 1)
			for i, r := range refresh {
				if r {
					up[i] = max(up[i], upR[i])
				}
			}
		}
		for i, hd := range b.held {
			if hd {
				keep[i] = max(keep[i], b.lvl[i], up[i])
			}
		}
		last := -1
		for i, l := range b.lvl {
			nl := l
			if l < up[i] {
				nl = up[i]
			} else if l > keep[i] {
				nl = keep[i]
			}
			if nl == l {
				continue
			}
			nb += expGolomb(uint(i-last-1)) + sgolomb(int(nl-l))
			st.MapBits += expGolomb(uint(i-last-1)) + sgolomb(int(nl-l))
			last = i
			if nl > l {
				st.Raised++
			} else {
				st.Lowered++
			}
			b.lvl[i] = nl
		}
		nb += expGolomb(0) // the list's end
		st.MapBits += expGolomb(0)
		// the points take their place's spacing (fewer: the extra ones go)
		for k := range b.pts {
			if p := &b.pts[k]; !p.fixed {
				p.sp = b.spacingAt(p.x, p.y)
			}
		}
	}
	// where gaps may be: blocks a point moved in or was dropped from, or
	// whose density changed (both ends; nil: everywhere)
	var gaps []bool
	if mv != nil {
		gaps = make([]bool, b.bw*b.bh)
		for _, p := range b.pts {
			if p.mark == MarkMoved {
				gaps[b.blockOf(p.x, p.y)] = true
			}
		}
	}
	gone := b.drop()
	st.Dropped += len(gone)
	b.gonePos = make(map[uint32]point, len(gone))
	for _, g := range gone {
		b.gonePos[g.id] = point{g.x, g.y}
	}
	b.frameNo++
	if b.Revive {
		if b.recent == nil {
			b.recent = map[uint32]gonePoint{}
		}
		for id, g := range b.recent {
			if b.frameNo-g.at > ReviveAge {
				delete(b.recent, id)
			}
		}
		for _, g := range gone {
			var ring []uint32
			if b.mesh != nil && b.inMesh[g.id] {
				seen := map[uint32]bool{}
				for _, t := range b.mesh.around(g.id) {
					for _, v := range b.mesh.tris[t].v {
						if v != g.id && v < superID && !seen[v] {
							seen[v] = true
							ring = append(ring, v)
						}
					}
				}
			}
			b.recent[g.id] = gonePoint{point{g.x, g.y}, ring, b.frameNo}
		}
	}
	if gaps != nil {
		for _, q := range gone {
			gaps[b.blockOf(q.x, q.y)] = true
		}
		for i := range b.lvl {
			if b.lvl[i] != b.lvlBefore[i] {
				gaps[i] = true
			}
		}
		gaps = b.grow1(gaps)
	}
	b.geometry(len(gone) > 0)
	added := b.add(&nb, &st, gaps)
	st.Added += added
	if added > 0 {
		b.geometry(true)
	}
	if !b.NoColour {
		b.fix(&st, &nb, lambda, lmin, nil)
	}
	if refresh != nil {
		// the refreshed blocks' points: new ones marked, colours made truer
		// at the refresh's price
		for i := range b.pts {
			if p := &b.pts[i]; p.mark == MarkSplit && refresh[b.blockOf(p.x, p.y)] {
				p.mark = MarkRefresh
			}
		}
		keepL := b.lastLambda
		if !b.NoColour {
			b.fix(&st, &nb, lmin/2, b.RefreshLambda, refresh)
		}
		b.lastLambda = keepL
	}
	st.Bytes = (nb + 7) / 8
	st.Points = len(b.pts)
	st.Triangulated, b.triangulated = b.triangulated, 0
	var out [3][]byte
	for k := 0; k < 3; k++ {
		out[k] = make([]byte, w*h)
		for i, x := range b.c[k] {
			out[k][i] = byte(math.Min(255, math.Max(0, math.Round(x))))
		}
	}
	var se float64
	for i := range b.t[0] {
		d := b.t[0][i] - float64(out[0][i])
		se += d * d
	}
	st.PSNR = 10 * math.Log10(255*255/math.Max(se/float64(w*h), 1e-9))
	return out, st
}

// levels: each block's density for the price: the lowest level past which
// the frame's detail (its error against its own box mean over the level's
// spacing) no longer pays for the points a level more (margin: the price's
// share asked).
func (b *Blue) levels(lambda, margin float64) []int8 {
	det := b.det
	out := make([]int8, b.bw*b.bh)
	for i := range out {
		l := int8(0)
		for l < blueLevels-1 {
			sn, so := blueSpacing(l+1), blueSpacing(l)
			newPts := blueBlock * blueBlock * (1/(sn*sn) - 1/(so*so))
			if det[i][l]/2 <= margin*lambda*(1+newPts*3) {
				break
			}
			l++
		}
		out[i] = l
	}
	return out
}

// detail: the blocks' detail at each level (the frame's error against its
// own box mean over the level's spacing), made again for the blocks redo
// marks (nil: all).
func (b *Blue) detail(redo []bool) {
	w, h := b.w, b.h
	if len(b.det) != b.bw*b.bh {
		b.det = make([][blueLevels]float64, b.bw*b.bh)
		redo = nil
	}
	var ii [3][]float64
	for k := 0; k < 3; k++ {
		ii[k] = integral(b.t[k], w, h)
	}
	for bi := range b.det {
		if redo != nil && !redo[bi] {
			continue
		}
		b.det[bi] = [blueLevels]float64{}
		bx, by := bi%b.bw, bi/b.bw
		for l := int8(0); l < blueLevels; l++ {
			r := max(1, int(math.Round(blueSpacing(l)/2)))
			var e float64
			for y := by * blueBlock; y < min(h, (by+1)*blueBlock); y++ {
				for x := bx * blueBlock; x < min(w, (bx+1)*blueBlock); x++ {
					o := y*w + x
					x0, y0, x1, y1 := max(0, x-r), max(0, y-r), min(w-1, x+r), min(h-1, y+r)
					n := float64((x1 - x0 + 1) * (y1 - y0 + 1))
					for k := 0; k < 3; k++ {
						d := b.t[k][o] - rectSum(ii[k], w, h, x0, y0, x1, y1)/n
						e += wt[k] * d * d
					}
				}
			}
			b.det[bi][l] = e
		}
	}
}

// grow1: a block mask grown by a block each way.
func (b *Blue) grow1(m []bool) []bool {
	out := make([]bool, len(m))
	for i, v := range m {
		if !v {
			continue
		}
		bx, by := i%b.bw, i/b.bw
		for y := max(0, by-1); y <= min(b.bh-1, by+1); y++ {
			for x := max(0, bx-1); x <= min(b.bw-1, bx+1); x++ {
				out[y*b.bw+x] = true
			}
		}
	}
	return out
}

// movePoints: the points move with the picture, measured where it can be
// seen. Both ends choose the tracking points from the canvas (a point with
// detail every way around: the least eigenvalue of the structure tensor of
// the canvas's luma in a 15 x 15 window over trackMin; the clearest first,
// none within trackGap of another): the coder measures their motion (the
// frame before's camera against this one's, a 17 x 17 window, whole pixels
// near its motion before then quarters) and sends it as the difference from
// the median of the tracking neighbours' already sent (within trackReach),
// or else from its own motion before, where the error it takes away pays
// for its bits (counted MoveLife times: it goes on for the frames after).
// Every other point measures nothing and costs nothing: it takes the
// tracking points' motions near it blended by distance (within trackReach),
// or else goes on as it went. Returns the points moved and the bits.
func (b *Blue) movePoints(lambda float64, st *BStats) (int, int) {
	w, h := b.w, b.h
	n := len(b.pts)
	fw, fh := float64(w-1), float64(h-1)
	at := func(pl []float64, x, y float64) float64 {
		if x < 0 {
			x = 0
		} else if x > fw {
			x = fw
		}
		if y < 0 {
			y = 0
		} else if y > fh {
			y = fh
		}
		x0, y0 := int(x), int(y)
		x1, y1 := x0+1, y0+1
		if x1 > w-1 {
			x1 = w - 1
		}
		if y1 > h-1 {
			y1 = h - 1
		}
		fx, fy := x-float64(x0), y-float64(y0)
		return (1-fy)*((1-fx)*pl[y0*w+x0]+fx*pl[y0*w+x1]) + fy*((1-fx)*pl[y1*w+x0]+fx*pl[y1*w+x1])
	}
	// the tracking points: by the canvas (both ends have it)
	type cand struct {
		i int
		e float64
	}
	var cs []cand
	conf := make([]float64, n) // each point's sureness: its detail on the canvas (both ends)
	for i, p := range b.pts {
		if p.fixed {
			continue
		}
		cx, cy := int(math.Round(p.x)), int(math.Round(p.y))
		var gxx, gyy, gxy float64
		for y := max(1, cy-7); y <= min(h-2, cy+7); y++ {
			for x := max(1, cx-7); x <= min(w-2, cx+7); x++ {
				o := y*w + x
				gx := b.c[0][o+1] - b.c[0][o-1]
				gy := b.c[0][o+w] - b.c[0][o-w]
				gxx, gyy, gxy = gxx+gx*gx, gyy+gy*gy, gxy+gx*gy
			}
		}
		tr, det := gxx+gyy, gxx*gyy-gxy*gxy
		emin := tr/2 - math.Sqrt(math.Max(0, tr*tr/4-det))
		conf[i] = emin / 225
		if emin/225 > trackMin {
			cs = append(cs, cand{i, emin})
		}
	}
	sort.SliceStable(cs, func(a, c int) bool { return cs[a].e > cs[c].e })
	cell := func(x, y float64) [2]int { return [2]int{int(x) / 16, int(y) / 16} }
	tgrid := map[[2]int][]int{}
	near := func(x, y, r float64, f func(j int)) {
		c := cell(x, y)
		k := int(math.Ceil(r / 16))
		for dy := -k; dy <= k; dy++ {
			for dx := -k; dx <= k; dx++ {
				for _, j := range tgrid[[2]int{c[0] + dx, c[1] + dy}] {
					if math.Hypot(b.pts[j].x-x, b.pts[j].y-y) < r {
						f(j)
					}
				}
			}
		}
	}
	var trk []int
	isTrk := make([]bool, n)
	for _, c := range cs {
		p := b.pts[c.i]
		close := false
		near(p.x, p.y, trackGap, func(int) { close = true })
		if close {
			continue
		}
		isTrk[c.i] = true
		trk = append(trk, c.i)
		k := cell(p.x, p.y)
		tgrid[k] = append(tgrid[k], c.i)
	}
	// sent in the order of their places (bands of 16 rows, back and forth):
	// a point's neighbours above and before it are sent first, its
	// prediction from them (in the points' order the first of an area had
	// none and sent its whole motion)
	sort.SliceStable(trk, func(a, c int) bool {
		pa, pc := b.pts[trk[a]], b.pts[trk[c]]
		ba, bc := int(pa.y)/16, int(pc.y)/16
		if ba != bc {
			return ba < bc
		}
		if pa.x != pc.x {
			if ba%2 == 0 {
				return pa.x < pc.x
			}
			return pa.x > pc.x
		}
		return trk[a] < trk[c]
	})
	// the coder: each tracking point's motion (in parallel)
	const r = 8
	best := make([][2]float64, len(trk))
	bestE := make([]float64, len(trk))
	tws := make([][]float64, len(trk)) // what each looks for
	parallel(len(trk), func(k int) {
		p := &b.pts[trk[k]]
		// the frame before's window, once; this frame's around the start,
		// once for every whole-pixel shift (the same samples as cost)
		const side, reach = 2*r + 1, 4
		// what it looks for: its own sample of the picture (taken when it
		// was put there: a drift does not add up frame by frame), else the
		// frame before's window
		pw := b.tmpl[p.id]
		if pw == nil {
			pw = make([]float64, side*side)
			for j := -r; j <= r; j++ {
				for i := -r; i <= r; i++ {
					pw[(j+r)*side+i+r] = at(b.prevY, p.x+float64(i), p.y+float64(j))
				}
			}
		}
		tws[k] = pw
		costAt := func(x0, y0 float64, patch []float64, ps int, step int) float64 {
			var s float64
			for j := -r; j <= r; j += step {
				for i := -r; i <= r; i += step {
					var c float64
					if patch != nil {
						c = patch[(j+r+int(y0))*ps+i+r+int(x0)]
					} else {
						c = at(b.t[0], p.x+float64(i)+x0, p.y+float64(j)+y0)
					}
					d := c - pw[(j+r)*side+i+r]
					s += d * d
				}
			}
			return s
		}
		bx, by := p.vx, p.vy
		be := costAt(bx, by, nil, 0, 2)
		if z := costAt(0, 0, nil, 0, 2); z < be {
			bx, by, be = 0, 0, z
		}
		cx, cy := bx, by
		const ps = side + 2*reach
		var patch [ps * ps]float64
		for j := 0; j < ps; j++ {
			for i := 0; i < ps; i++ {
				patch[j*ps+i] = at(b.t[0], p.x+cx+float64(i-r-reach), p.y+cy+float64(j-r-reach))
			}
		}
		for dy := -reach; dy <= reach; dy++ {
			for dx := -reach; dx <= reach; dx++ {
				if e := costAt(float64(dx+reach), float64(dy+reach), patch[:], ps, 2); e < be {
					bx, by, be = cx+float64(dx), cy+float64(dy), e
				}
			}
		}
		be = costAt(bx, by, nil, 0, 1)
		cx, cy = bx, by
		for dy := -3; dy <= 3; dy++ {
			for dx := -3; dx <= 3; dx++ {
				if dx == 0 && dy == 0 {
					continue
				}
				x, y := cx+float64(dx)/4, cy+float64(dy)/4
				if e := costAt(x, y, nil, 0, 1); e < be {
					bx, by, be = x, y, e
				}
			}
		}
		best[k], bestE[k] = [2]float64{bx, by}, be
	})
	// a window's error against what a tracking point looks for
	costT := func(pw []float64, p *bpoint, dx, dy float64) float64 {
		var s float64
		side := 2*r + 1
		for j := -r; j <= r; j++ {
			for i := -r; i <= r; i++ {
				d := at(b.t[0], p.x+float64(i)+dx, p.y+float64(j)+dy) - pw[(j+r)*side+i+r]
				s += d * d
			}
		}
		return s
	}
	// in order: the prediction, the difference sent where it pays
	nvx, nvy := make([]float64, n), make([]float64, n)
	done := make([]bool, n)
	sentQ := make([][2]int, n) // the corrections sent this frame (0, 0: none)
	st.Trackers = len(trk)
	bits, last := 1, -1
	var rbits float64
	prevCorr := false
	for k, i := range trk {
		p := &b.pts[i]
		// the prediction: the tracking neighbours' new motions weighed by
		// their sureness and nearness, else its own motion before
		var sw, sx, sy float64
		near(p.x, p.y, trackReach, func(j int) {
			if done[j] {
				d := math.Hypot(b.pts[j].x-p.x, b.pts[j].y-p.y)
				wv := conf[j] / (1 + d*d)
				sw, sx, sy = sw+wv, sx+wv*nvx[j], sy+wv*nvy[j]
			}
		})
		// no inertia: with no neighbour moved it stands (what it looks
		// for keeps a slow drift right)
		px, py := 0.0, 0.0
		if sw > 0 {
			px, py = math.Round(sx/sw*4)/4, math.Round(sy/sw*4)/4
		}
		vx, vy := px, py
		qx, qy := int(math.Round((best[k][0]-px)*4)), int(math.Round((best[k][1]-py)*4))
		// the range coder's context: the done neighbours corrected, the
		// nearest one's correction, the one before in order
		var fctx int
		var nq [2]int
		hasNq := false
		if b.RangeMotion {
			corr, bd := 0, math.Inf(1)
			near(p.x, p.y, trackReach, func(j int) {
				if done[j] && sentQ[j] != [2]int{} {
					corr++
					if d := math.Hypot(b.pts[j].x-p.x, b.pts[j].y-p.y); d < bd {
						bd, nq, hasNq = d, sentQ[j], true
					}
				}
			})
			fctx = min(corr, 2)*2 + b2i(prevCorr)
		}
		// rmBits: the range coder's bits for this point with correction
		// (cx, cy) (none: 0, 0); taken: the model learns it
		rmBits := func(cx, cy int, taken bool) float64 {
			m := &b.mm
			if cx == 0 && cy == 0 {
				return m.flag[fctx].bits(0, taken)
			}
			bits := m.flag[fctx].bits(1, taken)
			if hasNq {
				same := [2]int{cx, cy} == nq
				bits += m.same.bits(b2i(same), taken)
				if same {
					return bits
				}
			}
			return bits + m.qx.bits(cx, taken) + m.qy.bits(cy, taken)
		}
		if qx != 0 || qy != 0 {
			nbits := expGolomb(uint(k-last-1)) + sgolomb(qx) + sgolomb(qy)
			if b.RangeMotion {
				nbits = int(math.Ceil(rmBits(qx, qy, false)))
			}
			ep := costT(tws[k], p, px, py)
			// found where predicted within the noise: nothing to correct
			// (on a still picture the noise pulled corrections a quarter
			// pixel this way and that)
			if ep/float64((2*r+1)*(2*r+1)) <= TrackStill {
				nvx[i], nvy[i], done[i] = vx, vy, true
				if b.RangeMotion {
					rbits += rmBits(0, 0, true)
					prevCorr = false
				}
				continue
			}
			area := float64((2*r + 1) * (2*r + 1))
			// the area that takes this motion: the frame's share of a
			// tracking point
			share := float64(w*h) / float64(len(trk))
			gain := (ep - bestE[k]) * share / area * MoveLife
			// the motion's own price: at most as at q60 (a few bits a point,
			// and the whole picture rides on it; at a dear byte (q0) the
			// small corrections did not pay and the points slipped)
			if gain > min(lambda, blueMotionPrice)*float64(nbits)/8 {
				vx, vy = px+float64(qx)/4, py+float64(qy)/4
				if b.RangeMotion {
					rbits += rmBits(qx, qy, true)
					prevCorr = true
					nbits = 0
				}
				bits += nbits
				// counted: what the motion's bits go to
				st.TrkSent++
				st.TrkGapBits += expGolomb(uint(k - last - 1))
				st.TrkVecBits += sgolomb(qx) + sgolomb(qy)
				sz := abs(qx) + abs(qy)
				switch {
				case sz <= 1:
					st.TrkSize[0]++
				case sz == 2:
					st.TrkSize[1]++
				case sz <= 4:
					st.TrkSize[2]++
				case sz <= 8:
					st.TrkSize[3]++
				default:
					st.TrkSize[4]++
				}
				same := false
				near(p.x, p.y, trackReach, func(j int) {
					if sentQ[j] == [2]int{qx, qy} {
						same = true
					}
				})
				if same {
					st.TrkSameAsNeighbour++
				}
				sentQ[i] = [2]int{qx, qy}
				last = k
			}
		}
		if b.RangeMotion && !(vx != px || vy != py) {
			rbits += rmBits(0, 0, true)
			prevCorr = false
		}
		nvx[i], nvy[i], done[i] = vx, vy, true
	}
	if b.RangeMotion {
		bits += int(math.Ceil(rbits)) // a flag each: no list's end
	} else {
		bits += expGolomb(0) // the list's end
	}
	// the others: the tracking points' motions near them, by distance
	for i := range b.pts {
		p := &b.pts[i]
		if p.fixed || isTrk[i] {
			continue
		}
		var sw, sx, sy float64
		near(p.x, p.y, trackReach, func(j int) {
			d := math.Hypot(b.pts[j].x-p.x, b.pts[j].y-p.y)
			wv := conf[j] / (1 + d*d) // the sure ones near pull most
			sw, sx, sy = sw+wv, sx+wv*nvx[j], sy+wv*nvy[j]
		})
		if sw > 0 {
			nvx[i], nvy[i] = math.Round(sx/sw*4)/4, math.Round(sy/sw*4)/4
		} else {
			nvx[i], nvy[i] = 0, 0 // no inertia
		}
	}
	moved := 0
	for i := range b.pts {
		p := &b.pts[i]
		if p.fixed {
			continue
		}
		p.vx, p.vy = nvx[i], nvy[i]
		if p.vx != 0 || p.vy != 0 {
			p.x, p.y = p.x+p.vx, p.y+p.vy
			p.mark = MarkMoved
			moved++
		}
	}
	for _, i := range trk {
		b.pts[i].trk = true
	}
	// what each tracking point looks for: kept while it is still found
	// well where the point went; else taken anew there (the picture under
	// it changed)
	if b.tmpl == nil {
		b.tmpl = map[uint32][]float64{}
	}
	side := 2*r + 1
	area := float64(side * side)
	for k, i := range trk {
		p := &b.pts[i]
		var e float64
		for j := -r; j <= r; j++ {
			for ii := -r; ii <= r; ii++ {
				d := at(b.t[0], p.x+float64(ii), p.y+float64(j)) - tws[k][(j+r)*side+ii+r]
				e += d * d
			}
		}
		if _, had := b.tmpl[p.id]; had && e/area <= trackKeep {
			continue
		}
		nw := make([]float64, side*side)
		for j := -r; j <= r; j++ {
			for ii := -r; ii <= r; ii++ {
				nw[(j+r)*side+ii+r] = at(b.t[0], p.x+float64(ii), p.y+float64(j))
			}
		}
		b.tmpl[p.id] = nw
	}
	if len(b.tmpl) > 4*len(b.pts) {
		live := map[uint32]bool{}
		for _, p := range b.pts {
			live[p.id] = true
		}
		for id := range b.tmpl {
			if !live[id] {
				delete(b.tmpl, id)
			}
		}
	}
	return moved, bits
}

// trackMin: a tracking point's least structure eigenvalue a pixel (the
// canvas's luma gradient squared); trackGap: none within this of another;
// trackReach: the tracking points a point takes its motion from.
// TrackStill: a tracking point found where predicted within this mean
// squared error a pixel sends no correction.
var TrackStill = 9.0

// motionModel: the range coder's adaptive probabilities for the motion's
// corrections (kept frame to frame, both ends).
type motionModel struct {
	flag   [6]adaptBit
	same   adaptBit
	qx, qy adaptSym
}

// adaptBit: an adaptive binary model; bits: the ideal code length of v
// (then learnt when taken).
type adaptBit struct{ c [2]float64 }

func (a *adaptBit) bits(v int, taken bool) float64 {
	p := (a.c[v] + 0.5) / (a.c[0] + a.c[1] + 1)
	if taken {
		a.c[v]++
		if a.c[0]+a.c[1] > 4096 {
			a.c[0], a.c[1] = a.c[0]/2, a.c[1]/2
		}
	}
	return -math.Log2(p)
}

// adaptSym: an adaptive model of a correction's part (quarters, -16..16;
// farther: an escape and an exp-Golomb code).
type adaptSym struct{ c [34]float64 }

func (a *adaptSym) bits(v int, taken bool) float64 {
	i, extra := v+16, 0
	if v < -16 || v > 16 {
		i, extra = 33, sgolomb(v)
	}
	var tot float64
	for _, c := range a.c {
		tot += c
	}
	p := (a.c[i] + 0.2) / (tot + 0.2*34)
	if taken {
		a.c[i]++
		if tot > 4096 {
			for j := range a.c {
				a.c[j] /= 2
			}
		}
	}
	return -math.Log2(p) + float64(extra)
}

func b2i(v bool) int {
	if v {
		return 1
	}
	return 0
}

// blueMotionPrice: the price of a byte of motion at the most (q60's).
const blueMotionPrice = 375.0

// trackKeep: a tracking point keeps what it looks for while its window's
// mean squared error there stays within this.
const trackKeep = 64.0

const (
	trackMin   = 10.0
	trackGap   = 4.0
	trackReach = 48.0
)

// MoveLife: a motion found keeps the points right for the frames after
// (they go on by themselves), not this frame alone: its gain counted so
// many times.
var MoveLife = 1.0

// syncMesh: the triangles follow the points, changed only where needed
// (tmesh): the points gone taken out, the vertices of triangles turned over
// by the motion taken out and put back, the new points put in (in their
// order: both ends the same); made again whole only if that fails. b.tri
// then holds them by the points' indices.
func (b *Blue) syncMesh() {
	w, h := float64(b.w), float64(b.h)
	if len(b.idByID) < int(b.nextID)+1 {
		b.idByID = append(b.idByID, make([]int32, int(b.nextID)+1-len(b.idByID))...)
	}
	idx := b.idByID
	for i := range idx {
		idx[i] = -1
	}
	for i, p := range b.pts {
		idx[p.id] = int32(i)
	}
	sup := [3]point{superPos(superID, w, h), superPos(superID+1, w, h), superPos(superID+2, w, h)}
	pos := func(id uint32) point {
		if id >= superID {
			return sup[id-superID]
		}
		if int(id) >= len(idx) || idx[id] < 0 {
			return b.gonePos[id] // taken out this frame: where it was then
		}
		p := &b.pts[idx[id]]
		return point{p.x, p.y}
	}
	ok := b.mesh != nil
	if ok {
		b.mesh.pos = pos
		var gone []uint32
		for id := range b.inMesh {
			if int(id) >= len(idx) || idx[id] < 0 {
				gone = append(gone, id)
			}
		}
		sort.Slice(gone, func(a, c int) bool { return gone[a] < gone[c] })
		for _, id := range gone {
			if ok = b.mesh.remove(id); !ok {
				break
			}
			delete(b.inMesh, id)
		}
		if ok {
			t := b.mesh.turned()
			sort.Slice(t, func(a, c int) bool { return t[a] < t[c] })
			for _, id := range t {
				if ok = b.mesh.remove(id); !ok {
					break
				}
				delete(b.inMesh, id)
			}
		}
		for i := 0; ok && i < len(b.pts); i++ {
			if id := b.pts[i].id; !b.inMesh[id] {
				if ok = b.mesh.insert(id); ok {
					b.inMesh[id] = true
				}
			}
		}
		ok = ok && len(b.mesh.turned()) == 0
	}
	if !ok {
		b.triangulated++
		b.mesh, b.inMesh = newTmesh(pos), map[uint32]bool{}
		// in bands of rows, back and forth: each walk is short
		order := make([]int, len(b.pts))
		for i := range order {
			order[i] = i
		}
		sort.SliceStable(order, func(a, c int) bool {
			pa, pc := b.pts[order[a]], b.pts[order[c]]
			ba, bc := int(pa.y/16), int(pc.y/16)
			if ba != bc {
				return ba < bc
			}
			if ba%2 == 0 {
				return pa.x < pc.x
			}
			return pa.x > pc.x
		})
		for _, i := range order {
			if id := b.pts[i].id; b.mesh.insert(id) {
				b.inMesh[id] = true
			}
		}
	}
	b.tri = b.tri[:0]
	for _, t := range b.mesh.tris {
		if t.alive && t.v[0] < superID && t.v[1] < superID && t.v[2] < superID {
			b.tri = append(b.tri, [3]int{int(idx[t.v[0]]), int(idx[t.v[1]]), int(idx[t.v[2]])})
		}
	}
}

// grid: kept points by 4-pixel cells, for the near checks.
type bgrid struct {
	cw, ch int
	cell   [][]int32
}

func newGrid(w, h int) *bgrid {
	g := &bgrid{cw: (w + 3) / 4, ch: (h + 3) / 4}
	g.cell = make([][]int32, g.cw*g.ch)
	return g
}

func (g *bgrid) at(x, y float64) int {
	return max(0, min(g.ch-1, int(y)/4))*g.cw + max(0, min(g.cw-1, int(x)/4))
}

func (g *bgrid) near(pts []bpoint, x, y, r float64) bool {
	cx0, cx1 := max(0, int(x-r)/4), min(g.cw-1, int(x+r)/4)
	cy0, cy1 := max(0, int(y-r)/4), min(g.ch-1, int(y+r)/4)
	for cy := cy0; cy <= cy1; cy++ {
		for cx := cx0; cx <= cx1; cx++ {
			for _, j := range g.cell[cy*g.cw+cx] {
				if math.Hypot(pts[j].x-x, pts[j].y-y) < r {
					return true
				}
			}
		}
	}
	return false
}

// drop: points out of the frame, or within half their spacing of an older
// one, go (both ends, nothing sent).
func (b *Blue) drop() []bpoint {
	g := newGrid(b.w, b.h)
	kept := b.pts[:0]
	var gone []bpoint
	for _, p := range b.pts {
		if !p.fixed {
			if p.x < 0 || p.y < 0 || p.x > float64(b.w-1) || p.y > float64(b.h-1) ||
				g.near(kept, p.x, p.y, 0.5*p.sp) {
				gone = append(gone, p)
				continue
			}
		}
		kept = append(kept, p)
		g.cell[g.at(p.x, p.y)] = append(g.cell[g.at(p.x, p.y)], int32(len(kept)-1))
	}
	b.pts = kept
	return gone
}

// add: the mask's points of each block where no point is within 0.7 of
// the block's spacing (both ends), their colours sent.
func (b *Blue) add(nb *int, st *BStats, only []bool) int {
	g := newGrid(b.w, b.h)
	for i, p := range b.pts {
		g.cell[g.at(p.x, p.y)] = append(g.cell[g.at(p.x, p.y)], int32(i))
	}
	added := 0
	before := *nb
	var alive map[uint32]bool
	if b.Revive && len(b.recent) > 0 {
		alive = make(map[uint32]bool, len(b.pts))
		for _, p := range b.pts {
			alive[p.id] = true
		}
	}
	// newID: a gone point's id back (Revive), else a new one
	newID := func(x, y float64) uint32 {
		best, bd := uint32(0), reviveDist*reviveDist
		for id, g := range b.recent {
			d := (g.p.x-x)*(g.p.x-x) + (g.p.y-y)*(g.p.y-y)
			if d > bd || d == bd && best != 0 && id > best {
				continue
			}
			here := 0
			for _, v := range g.ring {
				if alive[v] {
					here++
				}
			}
			if 2*here < len(g.ring) || len(g.ring) == 0 {
				continue
			}
			best, bd = id, d
		}
		if best != 0 {
			delete(b.recent, best)
			delete(b.tmpl, best)
			st.Revived++
			return best
		}
		b.nextID++
		return b.nextID
	}
	for by := 0; by < b.bh; by++ {
		for bx := 0; bx < b.bw; bx++ {
			if only != nil && !only[by*b.bw+bx] {
				continue
			}
			for y := by * blueBlock; y < min(b.h, (by+1)*blueBlock); y++ {
				for x := bx * blueBlock; x < min(b.w, (bx+1)*blueBlock); x++ {
					sp := b.spacingAt(float64(x), float64(y))
					if !b.maskHas(x, y, sp) || g.near(b.pts, float64(x), float64(y), 0.7*sp) {
						continue
					}
					col := b.colourNew(x, y, nb)
					b.pts = append(b.pts, bpoint{id: newID(float64(x), float64(y)), x: float64(x), y: float64(y), col: col, sp: sp, mark: b.newMark})
					g.cell[g.at(float64(x), float64(y))] = append(g.cell[g.at(float64(x), float64(y))], int32(len(b.pts)-1))
					added++
				}
			}
		}
	}
	st.NewBits += *nb - before
	return added
}

// geometry: the points' triangles (Delaunay), each pixel's three points and
// weights, the canvas made; a pixel no triangle covers keeps its colour.
func (b *Blue) geometry(_ bool) {
	w, h := b.w, b.h
	ps := make([]point, len(b.pts))
	for i, p := range b.pts {
		ps[i] = point{p.x, p.y}
	}
	b.syncMesh()
	tri := b.tri
	// the triangles drawn by bands of rows in parallel: in a band they come
	// in the same order (who takes a pixel the same as one after another)
	const bands = 16 // parallel runs 16 and more on all cores
	parallel(bands, func(band int) {
		ry0, ry1 := band*h/bands, (band+1)*h/bands-1
		for i := ry0 * w; i < (ry1+1)*w; i++ {
			b.pw[i].n = 0
		}
		for _, t := range tri {
			a, c1, c2 := ps[t[0]], ps[t[1]], ps[t[2]]
			y0, y1 := max(ry0, int(math.Floor(min(a.y, c1.y, c2.y)))), min(ry1, int(math.Ceil(max(a.y, c1.y, c2.y))))
			if y0 > y1 {
				continue
			}
			d := (c1.x-a.x)*(c2.y-a.y) - (c1.y-a.y)*(c2.x-a.x)
			if math.Abs(d) < 1e-9 {
				continue
			}
			x0, x1 := max(0, int(math.Floor(min(a.x, c1.x, c2.x)))), min(w-1, int(math.Ceil(max(a.x, c1.x, c2.x))))
			// the weights as planes in x, y (once a triangle)
			id := 1 / d
			la0, lax, lay := (c1.x*c2.y-c1.y*c2.x)*id, (c1.y-c2.y)*id, (c2.x-c1.x)*id
			lb0, lbx, lby := (c2.x*a.y-c2.y*a.x)*id, (c2.y-a.y)*id, (a.x-c2.x)*id
			for y := y0; y <= y1; y++ {
				fy := float64(y)
				ra, rb := la0+lay*fy, lb0+lby*fy
				for x := x0; x <= x1; x++ {
					o := y*w + x
					if b.pw[o].n > 0 {
						continue
					}
					fx := float64(x)
					la := ra + lax*fx
					lb := rb + lbx*fx
					lc := 1 - la - lb
					if la < -1e-6 || lb < -1e-6 || lc < -1e-6 {
						continue
					}
					b.pw[o] = mweight{n: 3, p: [6]int32{int32(t[0]), int32(t[1]), int32(t[2])}, w: [6]float32{float32(la), float32(lb), float32(lc)}}
				}
			}
		}
	})
	n := len(b.pts)
	b.supAt = append(b.supAt[:0], make([]int32, n+1)...)
	for _, pw := range b.pw {
		for e := int8(0); e < pw.n; e++ {
			b.supAt[pw.p[e]+1]++
		}
	}
	for i := 0; i < n; i++ {
		b.supAt[i+1] += b.supAt[i]
	}
	b.sup = append(b.sup[:0], make([]int32, b.supAt[n])...)
	b.supW = append(b.supW[:0], make([]float64, b.supAt[n])...)
	fill := append([]int32(nil), b.supAt[:n]...)
	for o, pw := range b.pw {
		for e := int8(0); e < pw.n; e++ {
			b.sup[fill[pw.p[e]]] = int32(o)
			b.supW[fill[pw.p[e]]] = float64(pw.w[e])
			fill[pw.p[e]]++
		}
	}
	parallel(bands, func(band int) {
		for o := band * h / bands * w; o < (band+1)*h/bands*w; o++ {
			pw := &b.pw[o]
			if pw.n == 0 {
				continue
			}
			for k := 0; k < 3; k++ {
				var s float64
				for e := int8(0); e < pw.n; e++ {
					s += float64(pw.w[e]) * b.pts[pw.p[e]].col[k]
				}
				b.c[k][o] = s
			}
		}
	})
}

func (b *Blue) weight(o int, p int32) float64 {
	pw := &b.pw[o]
	for e := int8(0); e < pw.n; e++ {
		if pw.p[e] == p {
			return float64(pw.w[e])
		}
	}
	return 0
}

// fix: rounds with the price of a byte halving to lmin: points' colours
// (each its best change over its pixels, kept where worth its bits), then
// blocks whose error would pay for the points a level more get raised.
func (b *Blue) fix(st *BStats, nb *int, lambda, lmin float64, only []bool) {
	maxBits := 8 * b.MaxB
	if maxBits <= 0 {
		maxBits = math.MaxInt32
	}
	n := len(b.pts)
	// each point's best change, kept across the rounds until something
	// under it changes (it or a neighbour by the triangles gets a colour):
	// the same choices, the sums made again only there
	type best struct {
		ok   bool
		skip bool // nothing to change
		lv   [3]int
		g    float64
		cb   int
	}
	cache := make([]best, n)
	nbr := make([][]int32, n)
	for _, t := range b.tri {
		for e := 0; e < 3; e++ {
			a, c := t[e], t[(e+1)%3]
			nbr[a] = append(nbr[a], int32(c))
			nbr[c] = append(nbr[c], int32(a))
		}
	}
	for ; lambda >= lmin && *nb < maxBits; lambda /= 2 {
		st.Lambda = lambda
		last := -1
		for p := range b.pts {
			if *nb >= maxBits {
				break
			}
			if only != nil && !only[b.blockOf(b.pts[p].x, b.pts[p].y)] {
				continue
			}
			cp := &cache[p]
			if !cp.ok {
				*cp = best{ok: true}
				var s1 [3]float64
				var s2 float64
				ws := b.supW[b.supAt[p]:b.supAt[p+1]]
				for e, o32 := range b.sup[b.supAt[p]:b.supAt[p+1]] {
					o := int(o32)
					wv := ws[e]
					s2 += wv * wv
					for k := 0; k < 3; k++ {
						s1[k] += wv * (b.t[k][o] - b.c[k][o])
					}
				}
				if s2 < 1e-9 {
					cp.skip = true
					continue
				}
				col := b.pts[p].col
				for k := 0; k < 3; k++ {
					nc := math.Min(255, math.Max(0, col[k]+s1[k]/s2))
					nc = colStep[k] * math.Round(nc/colStep[k])
					dd := nc - col[k]
					cp.lv[k] = int(math.Round(dd / colStep[k]))
					cp.g += wt[k] * (2*dd*s1[k] - dd*dd*s2)
					cp.cb += sgolomb(cp.lv[k])
				}
				cp.skip = cp.lv == [3]int{}
			}
			if cp.skip {
				continue
			}
			lv := cp.lv
			bits := expGolomb(uint(p-last-1)) + cp.cb
			if cp.g <= lambda*float64(bits)/8 {
				continue
			}
			for k := 0; k < 3; k++ {
				b.pts[p].col[k] += float64(lv[k]) * colStep[k]
			}
			if only != nil {
				b.pts[p].mark = MarkRefresh
			} else if b.pts[p].mark < MarkFixed {
				b.pts[p].mark = MarkFixed
			}
			ws := b.supW[b.supAt[p]:b.supAt[p+1]]
			for e, o32 := range b.sup[b.supAt[p]:b.supAt[p+1]] {
				o := int(o32)
				wv := ws[e]
				for k := 0; k < 3; k++ {
					b.c[k][o] += wv * float64(lv[k]) * colStep[k]
				}
			}
			cp.ok = false
			for _, j := range nbr[p] {
				cache[j].ok = false
			}
			*nb += bits
			st.FixBits += bits
			st.Fixed++
			last = p
		}
		if *nb >= maxBits {
			break
		}
	}
	b.lastLambda = st.Lambda
}

// Marks: the frame's points and what each did (MarkRebuilt: the border's;
// MarkSplit: new).
func (b *Blue) Marks() []Mark {
	out := make([]Mark, len(b.pts))
	for i, p := range b.pts {
		k := p.mark
		if p.trk {
			k = MarkTrack
		}
		out[i] = Mark{p.x, p.y, k}
	}
	return out
}

// delaunay: Bowyer-Watson; the triangles (indices into pts) not touching
// the big triangle around the frame.
func delaunay(pts []point, w, h float64) [][3]int {
	n := len(pts)
	all := append(append([]point(nil), pts...),
		point{x: -10 * (w + h), y: -10 * (w + h)}, point{x: 20 * (w + h), y: -10 * (w + h)}, point{x: w / 2, y: 20 * (w + h)})
	cross := func(a, b, c point) float64 { return (b.x-a.x)*(c.y-a.y) - (b.y-a.y)*(c.x-a.x) }
	type tr struct {
		v     [3]int
		nb    [3]int // across the edge v[i] -> v[i+1]
		alive bool
	}
	ts := []tr{{v: [3]int{n, n + 1, n + 2}, nb: [3]int{-1, -1, -1}, alive: true}}
	if cross(all[n], all[n+1], all[n+2]) < 0 {
		ts[0].v = [3]int{n, n + 2, n + 1}
	}
	inCircle := func(t *tr, q point) bool {
		a, b, c := all[t.v[0]], all[t.v[1]], all[t.v[2]]
		ax, ay := a.x-q.x, a.y-q.y
		bx, by := b.x-q.x, b.y-q.y
		cx, cy := c.x-q.x, c.y-q.y
		return (ax*ax+ay*ay)*(bx*cy-cx*by)-(bx*bx+by*by)*(ax*cy-cx*ay)+(cx*cx+cy*cy)*(ax*by-bx*ay) > 1e-9
	}
	order := make([]int, n)
	for i := range order {
		order[i] = i
	}
	sort.SliceStable(order, func(a, b int) bool {
		ba, bb := int(pts[order[a]].y/16), int(pts[order[b]].y/16)
		if ba != bb {
			return ba < bb
		}
		if ba%2 == 0 {
			return pts[order[a]].x < pts[order[b]].x
		}
		return pts[order[a]].x > pts[order[b]].x
	})
	last := 0
	var bad, stack []int
	var mark []bool
	type edge struct{ a, b, out, outEdge int }
	var border []edge
	for _, pi := range order {
		q := all[pi]
		t := last
		for steps := 0; steps < 4*len(ts)+8; steps++ {
			moved := false
			for i := 0; i < 3; i++ {
				a, b := all[ts[t].v[i]], all[ts[t].v[(i+1)%3]]
				if cross(a, b, q) < 0 && ts[t].nb[i] >= 0 {
					t = ts[t].nb[i]
					moved = true
					break
				}
			}
			if !moved {
				break
			}
		}
		for len(mark) < len(ts) {
			mark = append(mark, false)
		}
		bad = bad[:0]
		stack = append(stack[:0], t)
		mark[t] = true
		for len(stack) > 0 {
			u := stack[len(stack)-1]
			stack = stack[:len(stack)-1]
			bad = append(bad, u)
			for i := 0; i < 3; i++ {
				if nb := ts[u].nb[i]; nb >= 0 && !mark[nb] && inCircle(&ts[nb], q) {
					mark[nb] = true
					stack = append(stack, nb)
				}
			}
		}
		border = border[:0]
		for _, u := range bad {
			for i := 0; i < 3; i++ {
				nb := ts[u].nb[i]
				if nb >= 0 && mark[nb] {
					continue
				}
				e := edge{a: ts[u].v[i], b: ts[u].v[(i+1)%3], out: nb, outEdge: -1}
				if nb >= 0 {
					for j := 0; j < 3; j++ {
						if ts[nb].nb[j] == u {
							e.outEdge = j
						}
					}
				}
				border = append(border, e)
			}
		}
		for _, u := range bad {
			ts[u].alive = false
			mark[u] = false
		}
		slots := append([]int(nil), bad...)
		byA, byB := map[int]int{}, map[int]int{}
		for k, e := range border {
			var id int
			if k < len(slots) {
				id = slots[k]
			} else {
				ts = append(ts, tr{})
				id = len(ts) - 1
			}
			ts[id] = tr{v: [3]int{e.a, e.b, pi}, nb: [3]int{e.out, -1, -1}, alive: true}
			if e.out >= 0 && e.outEdge >= 0 {
				ts[e.out].nb[e.outEdge] = id
			}
			byA[e.a], byB[e.b] = id, id
			last = id
		}
		for _, e := range border {
			id := byA[e.a]
			ts[id].nb[1] = byA[e.b]
			ts[id].nb[2] = byB[e.a]
		}
	}
	var out [][3]int
	for _, t := range ts {
		if t.alive && t.v[0] < n && t.v[1] < n && t.v[2] < n {
			out = append(out, t.v)
		}
	}
	return out
}

// subField: as motionField, in quarter pixels (the points': slow motion,
// under a pixel a frame, is followed too). The whole-pixel search as there,
// then a parabola through the error a pixel either way gives the fraction;
// a vector is kept where its error (the parabola's least) beats none's by
// 5%. Bytes: 1, a bit a node, 12 bits a moving node.
func subField(cur, prev []float64, w, h int) (vx, vy []float64, nx, ny, bytes int) {
	nx, ny = (w+MotionStep-1)/MotionStep+1, (h+MotionStep-1)/MotionStep+1
	hw, hh := w/2, h/2
	half := func(p []float64) []float64 {
		o := make([]float64, hw*hh)
		for y := 0; y < hh; y++ {
			for x := 0; x < hw; x++ {
				i := 2*y*w + 2*x
				o[y*hw+x] = (p[i] + p[i+1] + p[i+w] + p[i+w+1]) / 4
			}
		}
		return o
	}
	ch, ph := half(cur), half(prev)
	sad := func(c, p []float64, pw, pph, cx, cy, r, dx, dy, step int) float64 {
		var s float64
		n := 0
		for y := max(0, cy-r); y < min(pph, cy+r); y += step {
			sy := y - dy
			if sy < 0 || sy >= pph {
				continue
			}
			for x := max(0, cx-r); x < min(pw, cx+r); x += step {
				sx := x - dx
				if sx < 0 || sx >= pw {
					continue
				}
				s += math.Abs(c[y*pw+x] - p[sy*pw+sx])
				n++
			}
		}
		if n == 0 {
			return math.Inf(1)
		}
		return s / float64(n)
	}
	vx, vy = make([]float64, nx*ny), make([]float64, nx*ny)
	var wg sync.WaitGroup
	for j := 0; j < ny; j++ {
		wg.Add(1)
		go func(j int) {
			defer wg.Done()
			for i := 0; i < nx; i++ {
				cx, cy := min(w-1, i*MotionStep), min(h-1, j*MotionStep)
				r := MotionStep
				best, bdx, bdy := sad(ch, ph, hw, hh, cx/2, cy/2, r/2, 0, 0, 2), 0, 0
				for dy := -motionMax / 2; dy <= motionMax/2; dy++ {
					for dx := -motionMax / 2; dx <= motionMax/2; dx++ {
						if s := sad(ch, ph, hw, hh, cx/2, cy/2, r/2, dx, dy, 2); s < best {
							best, bdx, bdy = s, dx, dy
						}
					}
				}
				fdx, fdy := 2*bdx, 2*bdy
				if bdx == 0 && bdy == 0 {
					fdx, fdy = 0, 0
				}
				best = sad(cur, prev, w, h, cx, cy, r, fdx, fdy, 2)
				for dy := -1; dy <= 1; dy++ {
					for dx := -1; dx <= 1; dx++ {
						if s := sad(cur, prev, w, h, cx, cy, r, 2*bdx+dx, 2*bdy+dy, 2); s < best {
							best, fdx, fdy = s, 2*bdx+dx, 2*bdy+dy
						}
					}
				}
				z := sad(cur, prev, w, h, cx, cy, r, 0, 0, 2)
				// the fraction each way, by a parabola through the
				// neighbours' errors
				frac := func(sm, sp float64) (float64, float64) {
					den := sm - 2*best + sp
					if den <= 1e-9 || math.IsInf(sm, 0) || math.IsInf(sp, 0) {
						return 0, 0
					}
					f := math.Max(-0.5, math.Min(0.5, (sm-sp)/(2*den)))
					return f, (sm - sp) * (sm - sp) / (8 * den)
				}
				fx, gx := frac(sad(cur, prev, w, h, cx, cy, r, fdx-1, fdy, 2), sad(cur, prev, w, h, cx, cy, r, fdx+1, fdy, 2))
				fy, gy := frac(sad(cur, prev, w, h, cx, cy, r, fdx, fdy-1, 2), sad(cur, prev, w, h, cx, cy, r, fdx, fdy+1, 2))
				ex := math.Round((float64(fdx)+fx)*4) / 4
				ey := math.Round((float64(fdy)+fy)*4) / 4
				if (ex != 0 || ey != 0) && best-gx-gy < 0.95*z-0.1 {
					vx[j*nx+i] = math.Max(-motionMax, math.Min(motionMax-0.25, ex))
					vy[j*nx+i] = math.Max(-motionMax, math.Min(motionMax-0.25, ey))
				}
			}
		}(j)
	}
	wg.Wait()
	moved := 0
	for n := range vx {
		if vx[n] != 0 || vy[n] != 0 {
			moved++
		}
	}
	bytes = 1
	if moved > 0 {
		bytes += (nx*ny+7)/8 + (12*moved+7)/8
	}
	return vx, vy, nx, ny, bytes
}

// fieldAtF: fieldAt for a field in fractions of a pixel.
func fieldAtF(vx, vy []float64, nx, ny int, x, y float64) (float64, float64) {
	fy := y / MotionStep
	j := max(0, min(ny-2, int(fy)))
	ty := fy - float64(j)
	fx := x / MotionStep
	i := max(0, min(nx-2, int(fx)))
	tx := fx - float64(i)
	a, b, c, d := j*nx+i, j*nx+i+1, (j+1)*nx+i, (j+1)*nx+i+1
	dx := (1-ty)*((1-tx)*vx[a]+tx*vx[b]) + ty*((1-tx)*vx[c]+tx*vx[d])
	dy := (1-ty)*((1-tx)*vy[a]+tx*vy[b]) + ty*((1-tx)*vy[c]+tx*vy[d])
	return dx, dy
}

// Triangles (for tests): the frame's triangles, their corners' places and
// their points' lasting ids.
func (b *Blue) Triangles() (corners [][3][2]float64, ids [][3]uint32) {
	for _, t := range b.tri {
		var c [3][2]float64
		var id [3]uint32
		for e := 0; e < 3; e++ {
			p := b.pts[t[e]]
			c[e], id[e] = [2]float64{p.x, p.y}, p.id
		}
		corners, ids = append(corners, c), append(ids, id)
	}
	return corners, ids
}

// PointPlace (for tests): a point's lasting id and its place now.
type PointPlace struct {
	ID   uint32
	X, Y float64
}

// Places (for tests): the frame's points (not the border's).
func (b *Blue) Places() []PointPlace {
	var out []PointPlace
	for _, p := range b.pts {
		if !p.fixed {
			out = append(out, PointPlace{p.id, p.x, p.y})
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
