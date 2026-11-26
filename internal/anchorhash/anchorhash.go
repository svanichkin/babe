// Package anchorhash is the anchors' scheme as the user gave it: the
// picture cut once into 8 x 8 blocks, an anchor on each; an anchor follows
// its block when it moves; the block under it hashed (pyr's hash with the
// weights taught on tracked points, v3, and the block's mean colour in steps
// of 16: the hash alone is the same for every flat block): a hash already in
// the anchor's list is sent as the hash, another is a new look, added to the
// list and sent once as its pixels. The decoder draws every anchor's look at
// its place. The grid is the start only: an anchor follows its block (the
// median step of the anchors near it). Anchors wholly under older ones go
// (one that still shows a pixel of its own stays); a cell of the start's grid
// with any pixel under no anchor gets a new one, its look new (no looks taken from other anchors: they brought
// details of other places). No compression: the bytes are counted as they would go.
// An experiment (tests/cmd/anchorhash counts it; BabeCam shows it).
package anchorhash

import (
	"math"
	"math/bits"
	"slices"
	"sync"
)

const (
	B = 8 // a block's side
	S = 4 // the follow search, each way
)

// Bytes as sent: a frame's map of the anchors with an event (a bit each),
// an event's flags, its step (when not the last moved anchor's), a hash, a
// look, a colour offset; a new anchor its place (IDBytes) and flags.
const (
	OffsetBytes = 3
	GlobalBytes = 4 // a look of the shared cache: its 32-bit hash
	NearBytes   = 1 // a look of the picture before a few pixels off: the offset
	IDBytes     = 2
	FlagBytes   = 1
	MoveBytes   = 1
	HashBytes   = 2
	LookBytes   = 3 * B * B
)

type look struct {
	px  [3 * B * B]byte
	key uint32
	// The 10 x 10 of the picture shown around the look when it was made
	// (the decoder has it too) and the keys of its nine 8 x 8 cuts a pixel
	// off each way: a block moved by a part of a pixel is found among them.
	ext      [3 * E * E]byte
	cutKeys  [9]uint32
	cutReady uint16
	hasExt   bool
	needExt  bool
}

// E is a look's surround's side (the block and a pixel around).
const E = B + 2

// cut is the 8 x 8 of the surround p (0..8: dy*3+dx, 4 the middle).
func (lk *look) cut(p int) (px [3 * B * B]byte) {
	ox, oy := p%3, p/3
	for k := 0; k < 3; k++ {
		for j := 0; j < B; j++ {
			copy(px[k*B*B+j*B:][:B], lk.ext[k*E*E+(oy+j)*E+ox:][:B])
		}
	}
	return
}

type anchor struct {
	layer        uint8           // the layers: 0 the background, 1 what moves over it (a head)
	vote         int8            // frames in a row the other layer's motion was its own better
	links        [4]uint32       // the springs: its neighbours left, right, up, down (their numbers; 0 none)
	bad          [4]int8         // frames in a row a spring's two ends were sure of different steps
	seen         int             // the frame it was last on top (its look the block's)
	id           uint32          // for the groups
	group        uint32          // its group's key (0: alone)
	gid          uint32          // its group's lasting number (0: alone)
	disagree     int             // frames in a row its own sure step was not its group's
	stuck        int8            // frames in a row its look shown was off its block
	ref          [3 * B * B]byte // the block when last hashed
	hasRef       bool
	x, y, vx, vy int
	looks        []look
	used         []int
	cur          int
}

// Stats of the last frame.
type Stats struct {
	Anchors, Moved, Same, Hashed, New       int
	Bytes                                   int // all, as sent
	IDBytes, MoveBytes, HashBytes, NewBytes int
	Groups, Grouped, Units, GroupBytes      int     // groups, anchors in them, groups and lone anchors; the groups' make-up sent
	Global, GlobalBytes                     int     // looks taken from the shared cache
	OffSame, OffSwitch, OffRecall, OffDrift int     // offsets by where from; the held look's drift summed (Y)
	Near, NearBytes                         int     // looks taken from the picture before a few pixels off (a byte: the offset)
	Pal, PalBytes                           int     // looks taken from the place's palette (its own or a neighbour's) by the pixels
	Corr, CorrBytes                         int     // new looks sent as a base and a correction
	Strk, StrkStrokes                       int     // of those, the ones with brush strokes, and the strokes
	Layers                                  float64 // anchors over a covered pixel, on average (after the spare ones went)
	Phase, PhaseBytes                       int     // looks taken a pixel off within their surround
	SameOff                                 int     // the same look by the hash, its mean error to the block beyond 12
	Uncovered                               int     // pixels under no anchor after the new ones (the picture before stays there)
	Dropped                                 int     // anchors gone onto older ones
	Spawned                                 int     // new anchors on the uncovered cells (of them by a hash near: SpawnHashed)
	SpawnHashed                             int
	// Why an old anchor's look was new: (NewColour unused) a look of its
	// own within 2 bits past the radius; a neighbour (within 16) has it; none.
	NewColour, NewBits, NewNeighbour, NewFar int
	// Of the new looks of anchors that did not move: the block within a
	// mean of 4 of the look shown; of those, one side flat for the hash
	// (contrast below 12) and the other not.
	NewStill, NewStillTiny, NewStillFlatEdge int
	Offset, Shared                           int // looks made from a look and a colour offset; looks taken from a neighbour
	OffsetBytes, SharedBytes                 int
}

// Coder codes frames (planes Y, Cb, Cr of w x h, 4:4:4) and keeps the
// picture the decoder shows.
// Event is what an anchor did in the last frame, for drawing over the picture.
type Event struct {
	X, Y int
	Kind byte
}

// Event kinds: a new look (its pixels sent), a look from the cache (an
// earlier look by its hash, or a cut of its surround), the brightness only.
const (
	EventNew byte = 1 + iota
	EventCache
	EventOffset
)

// The shared cache: every look made, by its hash, whatever anchor made it
// (an anchor gone or moved away does not take its looks with it); the
// oldest go past StoreLooks.
const StoreLooks = 16384

type Coder struct {
	// NewLog, when set, hears of each new look of an anchor that did not
	// move: its place, its hash's bits from the look shown, the largest 2 x 2
	// mean difference and the mean difference to that look.
	NewLog        func(x, y, bits, vis int, mean float64, nearMean float64, nearBits int)
	nextID        uint32
	nextGID       uint32
	bonds         map[uint64]int    // two neighbouring anchors' frames moving alike in a row
	layers        []uint8           // anchors over each pixel
	groupKeys     map[uint32]bool   // the groups' keys seen (a group formed again is its key)
	store         map[uint32][]look // the shared cache: up to StoreVariants looks a hash (hashes collide)
	storeOrder    []uint32
	Events        []Event       // what the anchors did in the last frame (not the unchanged)
	MaxLooks      int           // looks kept an anchor (the one used longest ago goes)
	StayRadius    int           // the look shown stays within this many bits (0: Radius)
	Phases        bool          // a block a part of a pixel off: a cut of the look's surround (a byte)
	RecallRadius  int           // the shared cache's radius: 1, or 2 (as an anchor's own list)
	StoreVariants int           // looks kept a hash in the shared cache (0: 1)
	StoreGate     int           // a look of the shared cache only within this on the worst 2 x 2 part after the light's offset; the cheapest of those (0: the nearest, no gate)
	Persist       int           // a look shown off the block (a 2 x 2 part 16 apart) this many frames in a row is renewed (0: off)
	Palette       int           // a palette of the place: its own looks and its neighbours' (within 16), chosen by what the decoder shows (the worst 2 x 2 part after the light within this; 0: off); an index 1 byte, a neighbour's 2
	Denoise       bool          // the camera's frame cleaned of its noise first (in time, as H.264 coders' pre-filters)
	Correct       int           // a new look sent as a base (the look shown, the palette's, the block shown there) and a correction of its 2 x 2 means (in steps of 4): when the base is within this (worst 2 x 2 after the light) and it is cheaper (0: off)
	PackEvents    bool          // the events' places as gaps (a byte each) and their kinds in 4 bits (two a byte), when cheaper than the map
	Brush         bool          // drawn as soft brushes over the look's 10 x 10 surround (no 8 x 8 squares)
	Strokes       int           // a new look as a base (as Correct's, or the block's flat colour) and up to this many strokes of the learned brushes (brush_weights.go: a brush, its turn and mirror, its gain), then Correct's 2 x 2 correction; the cheapest (0: off)
	clean         [3][]byte     // the frame before, cleaned
	cellIndex     map[int][]int // the anchors by cell, for the palette (this frame)
	HardDraw      bool          // looks drawn whole, the later anchor on top (no soft balls; a test)
	NoNearby      bool          // no looks from the picture before a few pixels off (a test)
	EyeGuard      int           // a look shown differing so (2 x 2 means) from the block is not held (0: off)
	Mesh          bool          // the anchors a mesh on springs: they move together, stay under what covers them, come back (no spare layers dropped)
	Layers        bool          // two layers (the background, a head), each one motion (6 numbers: a shift, a turn, a scale); the head over the background
	LayerHide     bool          // the layers keep the anchors under others (as the mesh) instead of dropping spare ones
	model         [2][6]float64 // each layer's motion: dx = m0 + m1 x + m2 y, dy = m3 + m4 x + m5 y
	owner         []uint32      // the anchor on top at each pixel (the last drawing)
	Quiet         int           // an unmoved block within this of its last hashed one (2 x 2 means) is not hashed (0: 6)
	Stats         Stats
	w, h          int
	frame         int
	anchors       []anchor
	shown         [3][]byte
	prevY         []byte
	acc           []uint32 // the soft drawing's sums
	wsum          []uint32
}

// ballWeight is a block's weight across, 16 * sin(pi*(i+0.5)/8): 3 at the
// edge, 16 in the middle.
var ballWeight = [B]uint32{3, 9, 13, 16, 16, 13, 9, 3}

func abs(v int) int {
	if v < 0 {
		return -v
	}
	return v
}
func delta(a, b byte) int {
	if a > b {
		return int(a - b)
	}
	return int(b - a)
}

// key is the block's 32-bit hash: the network taught on rigidly tracked
// points (tests/cmd/tracknet train32): Y 8 x 8, Cb and Cr 4 x 4 in, 64
// tanh, 32 signs out.
// KeysComputed counts the hashes computed (for finding what grows).
var KeysComputed int

func key(px *[3 * B * B]byte) uint32 {
	KeysComputed++
	// The shape only: each channel less its mean (the light is sent apart).
	var f [96]int
	for i := 0; i < 64; i++ {
		f[i] = int(px[i])
	}
	for k := 1; k < 3; k++ {
		for y := 0; y < 4; y++ {
			for xx := 0; xx < 4; xx++ {
				o := k*64 + 2*y*8 + 2*xx
				f[64+(k-1)*16+4*y+xx] = (int(px[o]) + int(px[o+1]) + int(px[o+8]) + int(px[o+9]) + 2) / 4
			}
		}
	}
	var x [96]float32
	for _, part := range [][2]int{{0, 64}, {64, 80}, {80, 96}} {
		m := 0
		for _, v := range f[part[0]:part[1]] {
			m += v
		}
		mean := float32(m) / float32(part[1]-part[0])
		for i := part[0]; i < part[1]; i++ {
			x[i] = (float32(f[i]) - mean) / 64
		}
	}
	return projectHash(&x)
}

// OffsetMin: a look's mean Y, Cb, Cr off the block's by more than this
// gets an offset (the light).
var OffsetMin = 6

// Radius: two keys within this many bits are the same look.
var Radius = 3

// near says whether two keys are the same look (within r bits); d is
// their distance.
func near(a, b uint32, r int) (bool, int) {
	d := bits.OnesCount32(a ^ b)
	return d <= r, d
}

// fit puts the look under the block's light: its mean Y, Cb, Cr moved to
// the block's when more than 3 apart (the offset sent: OffsetBytes; the
// decoder moves it alike). It says whether it moved it.
func fit(lk *look, px *[3 * B * B]byte) bool {
	mb, ml := means(px), means(&lk.px)
	if abs(mb[0]-ml[0]) <= OffsetMin && abs(mb[1]-ml[1]) <= OffsetMin && abs(mb[2]-ml[2]) <= OffsetMin {
		return false
	}
	for ch := 0; ch < 3; ch++ {
		d := mb[ch] - ml[ch]
		for i := ch * B * B; i < (ch+1)*B*B; i++ {
			lk.px[i] = byte(min(255, max(0, int(lk.px[i])+d)))
		}
	}
	lk.needExt = true
	return true
}

// nearby tests three promising shifts of the previous decoded picture.
// Rank what the decoder would display, including clipping after a colour offset.
func (c *Coder) nearby(a *anchor, k uint32, cur *[3 * B * B]byte, r int) (look, bool, bool) {
	if c.NoNearby {
		return look{}, false, false
	}
	const reach, keep = 4, 3
	// The block's luma less its mean: the places nearest in shape (by the
	// pixels, cheap) are the only ones hashed.
	var t [B * B]int
	m := 0
	for i := range t {
		t[i] = int(cur[i])
		m += t[i]
	}
	m /= B * B
	for i := range t {
		t[i] -= m
	}
	type cand struct{ x, y, d int }
	var best [keep]cand
	for i := range best {
		best[i].d = 1 << 30
	}
	for dy := -reach; dy <= reach; dy++ {
		for dx := -reach; dx <= reach; dx++ {
			x, y := a.x+dx, a.y+dy
			if dx == 0 && dy == 0 || x < 0 || y < 0 || x+B > c.w || y+B > c.h {
				continue
			}
			sm := 0
			for j := 0; j < B; j++ {
				for _, v := range c.shown[0][(y+j)*c.w+x:][:B] {
					sm += int(v)
				}
			}
			sm /= B * B
			d := 0
			for j := 0; j < B && d < best[keep-1].d; j++ {
				for i, v := range c.shown[0][(y+j)*c.w+x:][:B] {
					d += abs(int(v) - sm - t[j*B+i])
				}
			}
			if d < best[keep-1].d {
				best[keep-1] = cand{x, y, d}
				for i := keep - 1; i > 0 && best[i].d < best[i-1].d; i-- {
					best[i], best[i-1] = best[i-1], best[i]
				}
			}
		}
	}
	var chosen look
	var chosenOffset bool
	bestError := math.MaxInt
	for _, b := range best {
		if b.d == 1<<30 {
			break
		}
		raw := c.block(c.shown, b.x, b.y)
		lk := look{px: raw, needExt: true}
		offset := fit(&lk, cur)
		peak := visDiff(cur, &lk.px)
		if peak > 20 {
			continue
		}
		errorSum := lookError(cur, &lk.px)
		if errorSum >= bestError {
			continue
		}
		lk.key = key(&raw)
		// A hash miss needs both low RMS error and a clean local edge.
		if bits.OnesCount32(k^lk.key) > r && (peak > 16 || errorSum > 64*len(raw)) {
			continue
		}
		chosen, chosenOffset, bestError = lk, offset, errorSum
	}
	return chosen, chosenOffset, bestError != math.MaxInt
}

// remember puts a new look into the shared cache.
func (c *Coder) remember(lk look) {
	if c.store == nil {
		c.store = map[uint32][]look{}
	}
	lk.hasExt, lk.needExt = false, false
	list, ok := c.store[lk.key]
	if !ok {
		c.storeOrder = append(c.storeOrder, lk.key)
		if len(c.storeOrder) > StoreLooks {
			delete(c.store, c.storeOrder[0])
			c.storeOrder = c.storeOrder[1:]
		}
	}
	variants := max(1, c.StoreVariants)
	if len(list) < variants {
		c.store[lk.key] = append(list, lk)
		return
	}
	// Full: the oldest of this hash gives its place.
	c.store[lk.key] = append(list[1:], lk)
}

// recall finds a look of the shared cache for the block: its hash within a
// bit (two with RecallRadius 2), its mean colour within 6 levels (another place's look must not come).
func (c *Coder) recall(k uint32, px *[3 * B * B]byte) (look, bool) {
	// Check the reconstructed colour after the same offset the decoder applies.
	// Several nearby hash buckets can contain very different edges.
	var selected look
	best := math.MaxInt
	try := func(key uint32) {
		for _, lk := range c.store[key] {
			adjusted := lk
			moved := fit(&adjusted, px)
			if c.StoreGate > 0 && visDiff(&adjusted.px, px) > c.StoreGate {
				continue // the eye would see it is not the block (an eye open, not shut)
			}
			// The cheapest that passes: a look needing no light's offset first.
			score := lookError(&adjusted.px, px)
			if moved && c.StoreGate > 0 {
				score += 1 << 40
			}
			if score < best {
				selected, best = lk, score
			}
		}
	}
	try(k)
	for bit := 0; bit < 32; bit++ {
		try(k ^ 1<<bit)
	}
	if c.RecallRadius >= 2 {
		for b1 := 0; b1 < 32; b1++ {
			for b2 := b1 + 1; b2 < 32; b2++ {
				try(k ^ 1<<b1 ^ 1<<b2)
			}
		}
	}
	return selected, best != math.MaxInt
}

func lookError(a, b *[LookBytes]byte) int {
	sum := 0
	for i, v := range a {
		d := int(v) - int(b[i])
		sum += d * d
	}
	return sum
}

// quiet says whether two blocks differ by the noise only: their 2 x 2
// means within 6 on Y, Cb and Cr.
func quiet(a, b *[3 * B * B]byte, limit int) bool {
	if limit == 0 {
		limit = 6
	}
	for k := 0; k < 3; k++ {
		for y := 0; y < B; y += 2 {
			for x := 0; x < B; x += 2 {
				o := k*B*B + y*B + x
				d := int(a[o]) + int(a[o+1]) + int(a[o+B]) + int(a[o+B+1]) - int(b[o]) - int(b[o+1]) - int(b[o+B]) - int(b[o+B+1])
				if d > 4*limit || d < -4*limit {
					return false
				}
			}
		}
	}
	return true
}

// flat says whether the hash sees the block as flat (its 2 x 2 means' contrast below 12).
func flat(px *[3 * B * B]byte) bool {
	lo, hi := 255, 0
	for y := 0; y < 4; y++ {
		for x := 0; x < 4; x++ {
			o := 2*y*B + 2*x
			v := (int(px[o]) + int(px[o+1]) + int(px[o+B]) + int(px[o+B+1]) + 2) / 4
			lo, hi = min(lo, v), max(hi, v)
		}
	}
	return hi-lo < 12
}

// means are a block's mean Y, Cb, Cr.
func means(px *[3 * B * B]byte) (m [3]int) {
	for k := 0; k < 3; k++ {
		s := 0
		for _, v := range px[k*B*B : (k+1)*B*B] {
			s += int(v)
		}
		m[k] = s / (B * B)
	}
	return
}

func (c *Coder) block(p [3][]byte, x, y int) (px [3 * B * B]byte) {
	for k := 0; k < 3; k++ {
		for j := 0; j < B; j++ {
			copy(px[k*B*B+j*B:][:B], p[k][(y+j)*c.w+x:][:B])
		}
	}
	return
}

func (c *Coder) lumaSAD(cur []byte, x, y, px, py, limit int) int {
	s := 0
	for j := 0; j < B; j++ {
		a := cur[(y+j)*c.w+x:][:B]
		b := c.prevY[(py+j)*c.w+px:][:B]
		for i, v := range a {
			s += delta(v, b[i])
		}
		if s > limit {
			return s
		}
	}
	return s
}

// Encode codes a frame and returns the picture the decoder shows (kept by
// the coder: valid until the next call).
func (c *Coder) Encode(src [3][]byte, w, h int) [3][]byte {
	if c.MaxLooks == 0 {
		c.MaxLooks = 64
	}
	if c.Denoise {
		src = c.denoise(src, w, h)
	}
	st := Stats{}
	if c.w != w || c.h != h || c.anchors == nil {
		// The first frame: the grid, every block a new look.
		c.w, c.h, c.frame = w, h, 0
		c.anchors = c.anchors[:0]
		for y := 0; y+B <= h; y += B {
			for x := 0; x+B <= w; x += B {
				px := c.block(src, x, y)
				lk := look{px: px, key: key(&px), needExt: true}
				c.remember(lk)
				c.nextID++
				c.anchors = append(c.anchors, anchor{id: c.nextID, x: x, y: y, looks: []look{lk}, used: []int{0}})
			}
		}
		for k := range c.shown {
			c.shown[k] = append(c.shown[k][:0], src[k]...)
		}
		if c.Mesh {
			cw := w / B
			for i := range c.anchors {
				a := &c.anchors[i]
				cx, cy := i%cw, i/cw
				if cx > 0 {
					a.links[0] = c.anchors[i-1].id
				}
				if cx < cw-1 {
					a.links[1] = c.anchors[i+1].id
				}
				if cy > 0 {
					a.links[2] = c.anchors[i-cw].id
				}
				if i+cw < len(c.anchors) {
					a.links[3] = c.anchors[i+cw].id
				}
			}
			c.owner = nil
		}
		c.prevY = append(c.prevY[:0], src[0]...)
		c.surrounds()
		st.Anchors, st.New = len(c.anchors), len(c.anchors)
		st.NewBytes = 3 * w * h
		st.Bytes = st.NewBytes
		c.Stats = st
		return c.shown
	}
	c.frame++
	c.Events = c.Events[:0]
	st.Anchors = len(c.anchors)
	// Follow: each anchor's own best step (the least luma error near where
	// it was, or near where its speed takes it; staying unless clearly
	// better), then
	// every anchor takes the median step of the anchors within 12 of it, its
	// own too: a head moves as one, the noise on a flat area is outvoted.
	steps := make([][2]int, len(c.anchors))
	sure := make([]bool, len(c.anchors)) // its own step is sure (a still block, or a step clearly better)
	reach := 8
	if c.Layers {
		reach = 16 // around the layers' motion: a fast head
	}
	for i := range c.anchors {
		a := &c.anchors[i]
		bx, by := a.x, a.y
		if c.Mesh && c.hidden(a) {
			continue // under another: it goes with its springs, no search
		}
		stay := c.lumaSAD(src[0], a.x, a.y, a.x, a.y, 1<<30)
		if stay <= 2*B*B {
			sure[i] = true
			continue // the block where it was is as before: no search, it stays
		}
		bs := stay
		try := func(cx, cy int) {
			for dy := -S; dy <= S; dy++ {
				for dx := -S; dx <= S; dx++ {
					x, y := cx+dx, cy+dy
					if x < 0 || y < 0 || x+B > w || y+B > h || abs(x-a.x) > reach || abs(y-a.y) > reach {
						continue
					}
					if v := c.lumaSAD(src[0], x, y, a.x, a.y, bs); v < bs {
						bx, by, bs = x, y, v
					}
				}
			}
		}
		try(a.x, a.y)
		if a.vx != 0 || a.vy != 0 {
			try(a.x+a.vx, a.y+a.vy)
		}
		if c.Layers {
			// Where each layer's motion (the frame before's) takes it, when
			// not a place tried already.
			tried := [][2]int{{0, 0}, {a.vx, a.vy}}
			for l := range c.model {
				px, py := c.layerAt(l, a)
				d := [2]int{int(math.Round(px)), int(math.Round(py))}
				if !slices.Contains(tried, d) {
					try(a.x+d[0], a.y+d[1])
					tried = append(tried, d)
				}
			}
		}
		// On a flat area the camera's noise makes some step a little better
		// than staying: the anchor's own step counts only when clearly
		// better (by 10% and by a mean level), else it votes to stay.
		if bs*10 < stay*9 && stay-bs > B*B {
			steps[i] = [2]int{bx - a.x, by - a.y}
			sure[i] = true
		}
	}
	raw := append([][2]int(nil), steps...)
	if c.Layers {
		c.layerSteps(&st, raw, sure, steps)
	} else if c.Mesh {
		c.meshSteps(raw, sure, steps)
	} else {
		c.oldSteps(&st, raw, sure, steps)
	}
	payload := make([]int, len(c.anchors))  // an anchor's look bytes this frame
	groupPay := make([]int, len(c.anchors)) // a group's own bytes (its light), on its first anchor
	movedA := make([]bool, len(c.anchors))
	// A mesh: the anchors in the order they were last on top (the latest
	// first); one whose place is half taken by those before it is under them.
	order := make([]int, len(c.anchors))
	for i := range order {
		order[i] = i
	}
	var claimed []bool
	if c.hiding() {
		slices.SortStableFunc(order, func(x, y int) int { return c.prio(&c.anchors[y]) - c.prio(&c.anchors[x]) })
		claimed = make([]bool, w*h)
	}
	if c.Palette > 0 || c.Correct > 0 {
		c.cellIndex = c.cells()
	}
	for _, i := range order {
		a := &c.anchors[i]
		moved := steps[i] != [2]int{}
		a.x, a.y = a.x+a.vx, a.y+a.vy
		// The change: the block under it, its key against the anchor's looks.
		px := c.block(src, a.x, a.y)
		under := false
		if c.hiding() {
			taken := 0
			for j := 0; j < B; j++ {
				for _, v := range claimed[(a.y+j)*w+a.x:][:B] {
					if v {
						taken++
					}
				}
			}
			under = taken*2 > B*B
			if !under {
				for j := 0; j < B; j++ {
					row := claimed[(a.y+j)*w+a.x:][:B]
					for x := range row {
						row[x] = true
					}
				}
			}
		}
		if under {
			// Under another anchor (it was not on top): it keeps its look
			// (the background under a head); on top again when its look is
			// the block's once more.
			if a.hasRef && quiet(&px, &a.ref, c.Quiet) {
				a.seen = c.frame // its block is what it showed: on top again
			}
			continue
		}
		a.seen = c.frame
		// The block as when last hashed (moved or not: its content went with
		// it): the same look, nothing sent, no hash.
		// A look shown off its block where the eye sees it (a 2 x 2 part 16
		// apart) Persist frames in a row: renewed once, past the quiet test
		// and the held look (a one-frame flash of noise is left).
		force := false
		if c.Persist > 0 {
			if visDiff(&px, &a.looks[a.cur].px) >= 16 {
				a.stuck++
			} else {
				a.stuck = 0
			}
			if int(a.stuck) >= c.Persist {
				a.stuck, force = 0, true
			}
		}
		if !force && a.hasRef && quiet(&px, &a.ref, c.Quiet) {
			st.Same++
			a.used[a.cur] = c.frame
			continue
		}
		a.ref, a.hasRef = px, true
		k := key(&px)
		found, fd := -1, 99
		sentPhase := 0
		// The look shown stays while the noise flips a bit or two of its
		// hash, or its mean colour a step: other looks as before.
		// The look shown stays while its hash is within 2 bits (the noise);
		// its colour follows the camera's slow exposure by an offset.
		r := Radius
		stayR := r
		if c.StayRadius > 0 {
			stayR = r + c.StayRadius - Radius
		}
		// The look shown stays while its hash is near, unless the eye would
		// see it is not the block (a 2 x 2 part this far apart, as the hash
		// was taught): an edge moved inside a mostly flat block.
		seen := c.EyeGuard > 0 && visDiff(&px, &a.looks[a.cur].px) >= c.EyeGuard
		if !seen && !force && bits.OnesCount32(k^a.looks[a.cur].key) <= stayR {
			found, fd = a.cur, 0
		} else if lk := &a.looks[a.cur]; c.Phases && lk.hasExt {
			// A part of a pixel off: a cut of its surround.
			for p := range lk.cutKeys {
				if lk.cutReady&(1<<p) == 0 {
					cut := lk.cut(p)
					lk.cutKeys[p] = key(&cut)
					lk.cutReady |= 1 << p
				}
				if ok, _ := near(k, lk.cutKeys[p], r); ok {
					lk.px, lk.key = lk.cut(p), lk.cutKeys[p]
					found, fd = a.cur, 0
					st.Phase++
					st.PhaseBytes++
					sentPhase = 1
					c.Events = append(c.Events, Event{a.x, a.y, EventCache})
					break
				}
			}
		}
		for j := range a.looks {
			if found == a.cur {
				break
			}
			if j == a.cur && seen {
				continue
			}
			if ok, d := near(k, a.looks[j].key, r); ok && (d < fd || d == fd && j == a.cur) {
				found, fd = j, d
			}
		}
		sent := sentPhase
		switch {
		case found == a.cur:
			st.Same++
			// The mean colour moved more than 3 levels: the look shifted by
			// the offset (Y, Cb, Cr sent; the decoder shifts it alike).
			lk := &a.looks[a.cur]
			mb, ml := means(&px), means(&lk.px)
			drift := abs(mb[0]-ml[0]) > OffsetMin || abs(mb[1]-ml[1]) > OffsetMin || abs(mb[2]-ml[2]) > OffsetMin
			if drift {
				st.OffSame++
				st.OffDrift += abs(mb[0] - ml[0])
				for ch := 0; ch < 3; ch++ {
					d := mb[ch] - ml[ch]
					for i := ch * B * B; i < (ch+1)*B*B; i++ {
						lk.px[i] = byte(min(255, max(0, int(lk.px[i])+d)))
					}
				}
				lk.key = key(&lk.px)
				lk.needExt = true
				c.Events = append(c.Events, Event{a.x, a.y, EventOffset})
				st.Offset++
				st.OffsetBytes += OffsetBytes
				sent += OffsetBytes
			}
			e := 0
			for j := range px {
				e += delta(px[j], a.looks[a.cur].px[j])
			}
			if e > 12*len(px) {
				st.SameOff++
			}
		case found >= 0:
			a.cur = found
			c.Events = append(c.Events, Event{a.x, a.y, EventCache})
			st.Hashed++
			st.HashBytes += HashBytes
			sent += HashBytes
			if fit(&a.looks[a.cur], &px) {
				st.OffSwitch++
				st.Offset++
				st.OffsetBytes += OffsetBytes
				sent += OffsetBytes
			}
		default:
			why := &st.NewFar
			for j := range a.looks {
				if d := bits.OnesCount32(k ^ a.looks[j].key); d <= r+2 {
					why = &st.NewBits // a look of its own a few bits further than the radius
				}
			}
			if why == &st.NewFar {
				for i2 := range c.anchors {
					o := &c.anchors[i2]
					if i2 == i || abs(o.x-a.x) > 16 || abs(o.y-a.y) > 16 {
						continue
					}
					for j := range o.looks {
						if ok, _ := near(k, o.looks[j].key, r); ok {
							why = &st.NewNeighbour
						}
					}
				}
			}
			*why++
			if !moved {
				st.NewStill++
				e := 0
				for j := range px {
					e += delta(px[j], a.looks[a.cur].px[j])
				}
				if e <= 4*len(px) {
					st.NewStillTiny++
					if flat(&px) != flat(&a.looks[a.cur].px) {
						st.NewStillFlatEdge++
					}
				}
			}
			add := func(lk look) {
				if len(a.looks) < c.MaxLooks {
					a.looks = append(a.looks, lk)
					a.used = append(a.used, c.frame)
					a.cur = len(a.looks) - 1
					return
				}
				old := 0
				for j := range a.used {
					if a.used[j] < a.used[old] {
						old = j
					}
				}
				a.looks[old] = lk
				a.cur = old
			}
			if j, lk, own, ok := c.palette(i, &px); ok {
				// The place's palette has it (a blink, the mouth, the light):
				// an index (a byte; a neighbour's look two), and the light's
				// offset when needed.
				sent0 := sent
				if fit(&lk, &px) {
					st.Offset++
					st.OffsetBytes += OffsetBytes
					sent += OffsetBytes
				}
				if own {
					a.looks[j] = lk
					a.cur = j
					sent++
				} else {
					lk.needExt = true
					add(lk)
					sent += 2
				}
				c.Events = append(c.Events, Event{a.x, a.y, EventCache})
				st.Pal++
				st.PalBytes += sent - sent0
			} else if lk, offset, ok := c.nearby(a, k, &px, r); ok {
				// The picture before has it a few pixels off (a mouth's corner,
				// an eyelid moved a little): its offset sent (a byte), and the
				// light's offset when its brightness is not the block's.
				if offset {
					st.Offset++
					st.OffsetBytes += OffsetBytes
					sent += OffsetBytes
				}
				add(lk)
				c.Events = append(c.Events, Event{a.x, a.y, EventCache})
				st.Near++
				st.NearBytes += NearBytes
				sent += NearBytes
			} else if lk, ok := c.recall(k, &px); ok {
				// The shared cache has it: its hash sent (and the light's offset).
				lk.needExt = true
				if fit(&lk, &px) {
					st.OffRecall++
					st.Offset++
					st.OffsetBytes += OffsetBytes
					sent += OffsetBytes
				}
				add(lk)
				c.Events = append(c.Events, Event{a.x, a.y, EventCache})
				st.Global++
				st.GlobalBytes += GlobalBytes
				sent += GlobalBytes
			} else {
				// A new look: into the anchor's list and the shared cache, its pixels sent once.
				if c.NewLog != nil {
					shown := &a.looks[a.cur]
					e := 0
					for j := range px {
						e += delta(px[j], shown.px[j])
					}
					// The nearest look kept (its own list and the shared cache) by the pixels.
					// (by what the decoder would show: the worst 2 x 2 part after
					// the light's offset, as the cache's gate).
					nm, nb := 1e9, 0
					try := func(l *look) {
						adj := *l
						fit(&adj, &px)
						if m := float64(visDiff(&adj.px, &px)); m < nm {
							nm, nb = m, bits.OnesCount32(k^l.key)
						}
					}
					for j := range a.looks {
						try(&a.looks[j])
					}
					for _, list := range c.store {
						for _, l := range list {
							try(&l)
						}
					}
					c.NewLog(a.x, a.y, bits.OnesCount32(k^shown.key), visDiff(&px, &shown.px), float64(e)/float64(len(px)), nm, nb)
				}
				if cl, cost, nStr, ok := c.newLook(a.x, a.y, i, &px); ok {
					// A base and a correction of its 2 x 2 means: the look
					// comes out (within the step) as the block, for less.
					cl.key, cl.needExt = key(&cl.px), true
					c.remember(cl)
					add(cl)
					c.Events = append(c.Events, Event{a.x, a.y, EventNew})
					st.Corr++
					st.CorrBytes += cost
					if nStr > 0 {
						st.Strk++
						st.StrkStrokes += nStr
					}
					sent += cost
				} else {
					lk := look{px: px, key: k, needExt: true}
					c.remember(lk)
					add(lk)
					c.Events = append(c.Events, Event{a.x, a.y, EventNew})
					st.New++
					st.NewBytes += LookBytes
					sent += LookBytes
				}
			}
		}
		a.used[a.cur] = c.frame
		if moved {
			st.Moved++
		}
		movedA[i], payload[i] = moved, sent
	}
	c.groupBytes(&st, steps, payload, movedA, groupPay)
	// Layers: how many anchors cover each pixel. From the newest, an anchor
	// every pixel of which another covers too goes (no hole is made; the
	// older keep their place and their looks).
	if len(c.layers) != w*h {
		c.layers = make([]uint8, w*h)
	}
	layers := c.layers
	clear(layers)
	add := func(a *anchor, d int) {
		for j := 0; j < B; j++ {
			row := layers[(a.y+j)*w+a.x:][:B]
			for x := range row {
				row[x] = uint8(int(row[x]) + d)
			}
		}
	}
	for i := range c.anchors {
		add(&c.anchors[i], 1)
	}
	gone := make([]bool, len(c.anchors))
	for i := len(c.anchors) - 1; i >= 0 && c.hiding(); i-- {
		// A mesh keeps the anchors under others (they come back), but not
		// one hidden for 3 seconds.
		if a := &c.anchors[i]; c.frame-a.seen > 90 {
			add(a, -1)
			gone[i] = true
			st.Dropped++
		}
	}
	for i := len(c.anchors) - 1; i >= 0 && !c.hiding(); i-- {
		a := &c.anchors[i]
		spare := true
		for j := 0; j < B && spare; j++ {
			for _, v := range layers[(a.y+j)*w+a.x:][:B] {
				if v < 2 {
					spare = false
					break
				}
			}
		}
		if spare {
			add(a, -1)
			gone[i] = true
			st.Dropped++
		}
	}
	kept := c.anchors[:0]
	for i := range c.anchors {
		if !gone[i] {
			kept = append(kept, c.anchors[i])
		}
	}
	c.anchors = kept
	cover := make([]bool, w*h)
	for i, v := range layers {
		cover[i] = v > 0
	}
	mark := func(a *anchor) {
		for j := 0; j < B; j++ {
			for x := 0; x < B; x++ {
				cover[(a.y+j)*w+a.x+x] = true
				layers[(a.y+j)*w+a.x+x]++
			}
		}
	}
	// The cells of the grid more than half uncovered: a new anchor each.
	if c.Strokes > 0 || c.Correct > 0 {
		c.cellIndex = c.cells() // the anchors as they are now (some went)
	}
	for y := 0; y+B <= h; y += B {
		for x := 0; x+B <= w; x += B {
			open := 0
			for j := 0; j < B; j++ {
				for i := 0; i < B; i++ {
					if !cover[(y+j)*w+x+i] {
						open++
					}
				}
			}
			if open == 0 {
				continue
			}
			px := c.block(src, x, y)
			st.Spawned++
			k := key(&px)
			lk, ok := c.recall(k, &px)
			if ok && fit(&lk, &px) {
				st.Offset++
				st.OffsetBytes += OffsetBytes
				st.Bytes += OffsetBytes
			}
			if ok {
				// An uncovered place showing what the shared cache has (the background).
				c.Events = append(c.Events, Event{x, y, EventCache})
				st.Global++
				st.GlobalBytes += GlobalBytes
				st.Bytes += IDBytes + FlagBytes + GlobalBytes
			} else if cl, cost, nStr, ok := c.newLook(x, y, -1, &px); ok {
				// As an anchor's new look: a base, strokes, a correction.
				lk = cl
				lk.key = key(&lk.px)
				c.remember(lk)
				c.Events = append(c.Events, Event{x, y, EventNew})
				st.Corr++
				st.CorrBytes += cost
				if nStr > 0 {
					st.Strk++
					st.StrkStrokes += nStr
				}
				st.Bytes += IDBytes + FlagBytes + cost
			} else {
				lk = look{px: px, key: k}
				c.remember(lk)
				c.Events = append(c.Events, Event{x, y, EventNew})
				st.New++
				st.NewBytes += LookBytes
				st.Bytes += IDBytes + FlagBytes + LookBytes
			}
			st.IDBytes += IDBytes + FlagBytes
			lk.needExt = true
			c.nextID++
			c.anchors = append(c.anchors, anchor{id: c.nextID, x: x, y: y, looks: []look{lk}, used: []int{c.frame}, seen: c.frame})
			mark(&c.anchors[len(c.anchors)-1])
			if c.Mesh {
				c.attach(len(c.anchors)-1, true, c.cells())
			}
		}
	}
	for _, v := range cover {
		if !v {
			st.Uncovered++
		}
	}
	{
		sum, n := 0, 0
		for _, v := range layers {
			if v > 0 {
				sum += int(v)
				n++
			}
		}
		st.Layers = float64(sum) / float64(max(1, n))
	}
	st.Anchors = len(c.anchors)
	// The decoder: every anchor's look at its place, as a soft ball: its
	// weight full in the middle, falling towards the edges; where anchors
	// overlap their looks blend by these weights, a pixel under one anchor
	// is its look's (on the picture before where none is).
	if len(c.acc) != 3*w*h {
		c.acc = make([]uint32, 3*w*h)
		c.wsum = make([]uint32, w*h)
	}
	clear(c.acc)
	clear(c.wsum)
	if c.HardDraw {
		for i := range c.anchors {
			a := &c.anchors[i]
			lk := &a.looks[a.cur]
			for k := 0; k < 3; k++ {
				for j := 0; j < B; j++ {
					copy(c.shown[k][(a.y+j)*w+a.x:][:B], lk.px[k*B*B+j*B:][:B])
				}
			}
		}
		c.prevY = append(c.prevY[:0], src[0]...)
		c.surrounds()
		c.Stats = st
		return c.shown
	}
	var top []int32 // a mesh: the latest seen at each pixel (only those on top are drawn)
	if c.hiding() {
		top = make([]int32, w*h)
		for i := range c.anchors {
			a := &c.anchors[i]
			for j := 0; j < B; j++ {
				row := top[(a.y+j)*w+a.x:][:B]
				for x := range row {
					row[x] = max(row[x], int32(c.prio(a)))
				}
			}
		}
		if len(c.owner) != w*h {
			c.owner = make([]uint32, w*h)
		}
		clear(c.owner)
	}
	var best []uint32
	if c.hiding() {
		best = make([]uint32, w*h)
	}
	if c.Brush && !c.hiding() {
		c.drawBrushes()
	}
	for i := range c.anchors {
		if c.Brush && !c.hiding() {
			break // drawn as brushes
		}
		a := &c.anchors[i]
		lk := &a.looks[a.cur]
		for j := 0; j < B; j++ {
			for x := 0; x < B; x++ {
				wt := ballWeight[j] * ballWeight[x]
				o := (a.y+j)*w + a.x + x
				if c.hiding() {
					if int32(c.prio(a)) < top[o]-1 {
						continue // under what is on top
					}
					if wt > best[o] {
						best[o], c.owner[o] = wt, a.id
					}
				}
				c.wsum[o] += wt
				for k := 0; k < 3; k++ {
					c.acc[k*w*h+o] += wt * uint32(lk.px[k*B*B+j*B+x])
				}
			}
		}
	}
	for o, ws := range c.wsum {
		if ws == 0 {
			continue
		}
		for k := 0; k < 3; k++ {
			c.shown[k][o] = byte((c.acc[k*w*h+o] + ws/2) / ws)
		}
	}
	c.prevY = append(c.prevY[:0], src[0]...)
	c.surrounds()
	c.Stats = st
	return c.shown
}

// surrounds takes, for the looks made or shifted this frame, the 10 x 10 of
// the picture shown around them (as the decoder does) while it is still current. Hash each cut only when a search reaches it.
func (c *Coder) surrounds() {
	if !c.Phases {
		return
	}
	for i := range c.anchors {
		a := &c.anchors[i]
		lk := &a.looks[a.cur]
		if !lk.needExt {
			continue
		}
		lk.needExt = false
		for k := 0; k < 3; k++ {
			for j := 0; j < E; j++ {
				y := min(c.h-1, max(0, a.y-1+j))
				for x := 0; x < E; x++ {
					lk.ext[k*E*E+j*E+x] = c.shown[k][y*c.w+min(c.w-1, max(0, a.x-1+x))]
				}
			}
		}
		lk.cutReady = 0
		lk.hasExt = true
	}
}

// Groups: anchors in a group move as one (above). Neighbouring anchors (8
// apart at most) that moved alike 15 frames in a row are settled: a lone
// anchor settled with a group's joins it; settled lone anchors make a new
// group, known by a key of its anchors' numbers and their places to one
// another (a make-up seen before: its key, 4 bytes; a new one: its anchors'
// numbers, 2 bytes each); a join or a leave 2 bytes. A frame's events are
// the groups' and the lone anchors': which have one (a map, a bit a unit, or
// their numbers, the cheaper), a unit's flags, its step when not the last
// one's, and for a group its anchors whose look changed (their number in
// the group and their flags) with their looks.
func (c *Coder) groupBytes(st *Stats, steps [][2]int, payload []int, moved []bool, groupPay []int) {
	if c.Layers {
		// An anchor's step is its layer's motion (sent once a layer): the
		// events are the looks only.
		events, gaps, last := 0, 0, -1
		for i := range payload {
			if payload[i] > 0 || groupPay[i] > 0 {
				events++
				if !c.PackEvents {
					st.IDBytes += FlagBytes
					st.Bytes += FlagBytes
				}
				st.Bytes += payload[i] + groupPay[i]
				if i-last < 128 {
					gaps++
				} else {
					gaps += 2
				}
				last = i
			}
		}
		places := 1 + min((len(c.anchors)+7)/8, IDBytes*events)
		if c.PackEvents {
			// Their places as gaps from the event before (a byte, two past
			// 127) or the map, the cheaper; their kinds 4 bits each.
			places = 1 + min((len(c.anchors)+7)/8, gaps) + (events+1)/2
		}
		st.IDBytes += places
		st.Bytes += places + st.GroupBytes
		st.Units = len(c.anchors)
		return
	}
	const settled = 15
	n := len(c.anchors)
	if c.bonds == nil {
		c.bonds = map[uint64]int{}
		c.groupKeys = map[uint32]bool{}
	}
	const bucket = 16
	bw, bh := (c.w+bucket-1)/bucket, (c.h+bucket-1)/bucket
	buckets := make([][]int, bw*bh)
	for i := range c.anchors {
		a := &c.anchors[i]
		bi := min(bh-1, a.y/bucket)*bw + min(bw-1, a.x/bucket)
		buckets[bi] = append(buckets[bi], i)
	}
	parent := make([]int, n)
	for i := range parent {
		parent[i] = i
	}
	find := func(i int) int {
		for parent[i] != i {
			parent[i] = parent[parent[i]]
			i = parent[i]
		}
		return i
	}
	bonds := make(map[uint64]int, len(c.bonds))
	byID := make(map[uint32]int, n)
	for i := range c.anchors {
		byID[c.anchors[i].id] = i
	}
	for i := range c.anchors {
		a := &c.anchors[i]
		for gy := max(0, (a.y-B)/bucket); gy <= min(bh-1, (a.y+B)/bucket); gy++ {
			for gx := max(0, (a.x-B)/bucket); gx <= min(bw-1, (a.x+B)/bucket); gx++ {
				for _, j := range buckets[gy*bw+gx] {
					o := &c.anchors[j]
					if j <= i || abs(o.x-a.x) > B || abs(o.y-a.y) > B {
						continue
					}
					lo, hi := min(a.id, o.id), max(a.id, o.id)
					key := uint64(lo)<<32 | uint64(hi)
					age := 0
					if steps[i] == steps[j] {
						age = c.bonds[key] + 1
					}
					bonds[key] = age
					if age >= settled {
						parent[find(i)] = find(j)
					}
				}
			}
		}
	}
	c.bonds = bonds
	// The settled sets: a lone anchor joins the group most of its set is in;
	// a set of lone anchors only is a new group.
	sets := map[int][]int{}
	for i := range c.anchors {
		sets[find(i)] = append(sets[find(i)], i)
	}
	for _, m := range sets {
		if len(m) < 2 {
			continue
		}
		votes := map[uint32]int{}
		var lone []int
		for _, i := range m {
			if g := c.anchors[i].gid; g != 0 {
				votes[g]++
			} else {
				lone = append(lone, i)
			}
		}
		if len(lone) == 0 {
			continue
		}
		gid, best := uint32(0), 0
		for g, v := range votes {
			if v > best || v == best && g < gid {
				gid, best = g, v
			}
		}
		if gid != 0 {
			for _, i := range lone {
				c.anchors[i].gid = gid
			}
			st.GroupBytes += IDBytes * len(lone)
			continue
		}
		if len(lone) < 2 {
			continue
		}
		// A new group: its key.
		minx, miny := c.anchors[lone[0]].x, c.anchors[lone[0]].y
		for _, i := range lone {
			minx, miny = min(minx, c.anchors[i].x), min(miny, c.anchors[i].y)
		}
		ids := append([]int(nil), lone...)
		for x := 1; x < len(ids); x++ {
			for y := x; y > 0 && c.anchors[ids[y]].id < c.anchors[ids[y-1]].id; y-- {
				ids[y], ids[y-1] = ids[y-1], ids[y]
			}
		}
		h := uint32(2166136261)
		mix := func(v uint32) {
			for k := 0; k < 4; k++ {
				h ^= v & 255
				h *= 16777619
				v >>= 8
			}
		}
		for _, i := range ids {
			a := &c.anchors[i]
			mix(a.id)
			mix(uint32(a.x-minx)<<16 | uint32(a.y-miny))
		}
		if c.groupKeys[h] {
			st.GroupBytes += GlobalBytes
		} else {
			st.GroupBytes += 1 + IDBytes*len(lone)
			c.groupKeys[h] = true
		}
		c.nextGID++
		for _, i := range lone {
			c.anchors[i].gid, c.anchors[i].group = c.nextGID, h
		}
	}
	// Groups whose neighbouring anchors moved alike far longer (60 frames)
	// become one (the larger keeps its number; a merge is 4 bytes).
	const merged = 60
	for i := range parent {
		parent[i] = i
	}
	for key, age := range c.bonds {
		if age < merged {
			continue
		}
		ia, ib := byID[uint32(key>>32)], byID[uint32(key)]
		parent[find(ia)] = find(ib)
	}
	size := map[uint32]int{}
	for i := range c.anchors {
		if g := c.anchors[i].gid; g != 0 {
			size[g]++
		}
	}
	into := map[uint32]uint32{}
	for _, m := range func() map[int][]int {
		sets := map[int][]int{}
		for i := range c.anchors {
			if c.anchors[i].gid != 0 {
				sets[find(i)] = append(sets[find(i)], i)
			}
		}
		return sets
	}() {
		target := uint32(0)
		for _, i := range m {
			g := c.anchors[i].gid
			if target == 0 || size[g] > size[target] || size[g] == size[target] && g < target {
				target = g
			}
		}
		for _, i := range m {
			if g := c.anchors[i].gid; g != target {
				if _, done := into[g]; !done {
					into[g] = target
					st.GroupBytes += GlobalBytes
				}
			}
		}
	}
	for i := range c.anchors {
		if t, ok := into[c.anchors[i].gid]; ok {
			c.anchors[i].gid = t
		}
	}
	// The units in the anchors' order (the decoder's): the groups, the lone.
	index := map[uint32]int{}
	var members [][]int
	for i := range c.anchors {
		g := c.anchors[i].gid
		u, ok := index[g]
		if g == 0 || !ok {
			u = len(members)
			members = append(members, nil)
			if g != 0 {
				index[g] = u
			}
		}
		members[u] = append(members[u], i)
	}
	for _, m := range members {
		if len(m) > 1 {
			st.Groups++
			st.Grouped += len(m)
		}
	}
	// The events: a group's or a lone anchor's.
	var lastStep [2]int
	units, events := 0, 0
	for _, m := range members {
		units++
		any, looks, own := false, 0, 0
		for _, i := range m {
			if payload[i] > 0 {
				looks++
			}
			own += groupPay[i]
			any = any || payload[i] > 0 || moved[i] || groupPay[i] > 0
		}
		if !any {
			continue
		}
		events++
		marks := FlagBytes // the unit's flags; in a group, which anchors changed their look
		sent := own        // the group's own: its light
		if i := m[0]; moved[i] && steps[i] != lastStep {
			sent += MoveBytes
			st.MoveBytes += MoveBytes
			lastStep = steps[i]
		}
		if len(m) > 1 && looks > 0 {
			marks++ // how many of its anchors changed their look
		}
		for _, i := range m {
			if payload[i] > 0 {
				if len(m) > 1 {
					marks += 1 + FlagBytes // its number in the group, its flags
				}
				sent += payload[i]
			}
		}
		st.IDBytes += marks
		st.Bytes += sent + marks
	}
	places := 1 + min((units+7)/8, IDBytes*events)
	st.IDBytes += places
	st.Bytes += places + st.GroupBytes
	st.Units = units
}

// visDiff is the largest difference of two blocks' 2 x 2 means over Y, Cb, Cr.
func visDiff(a, b *[3 * B * B]byte) int {
	d := 0
	for k := 0; k < 3; k++ {
		for y := 0; y < B; y += 2 {
			for x := 0; x < B; x += 2 {
				o := k*B*B + y*B + x
				v := int(a[o]) + int(a[o+1]) + int(a[o+B]) + int(a[o+B+1]) - int(b[o]) - int(b[o+1]) - int(b[o+B]) - int(b[o+B+1])
				d = max(d, abs(v)/4)
			}
		}
	}
	return d
}

// oldSteps: each anchor the median step of the anchors within 12 (its own
// too), a group's anchors its median (the anchors not a mesh).
func (c *Coder) oldSteps(st *Stats, raw [][2]int, sure []bool, steps [][2]int) {
	w, h := c.w, c.h

	gxs, gys := map[uint32][]int{}, map[uint32][]int{}
	for i := range c.anchors {
		if g := c.anchors[i].gid; g != 0 && sure[i] {
			gxs[g] = append(gxs[g], raw[i][0])
			gys[g] = append(gys[g], raw[i][1])
		}
	}
	// Once a group: the median of its steps (sorted once).
	gstep := make(map[uint32][2]int, len(gxs))
	for g, v := range gxs {
		slices.Sort(v)
		ys := gys[g]
		slices.Sort(ys)
		gstep[g] = [2]int{v[len(v)/2], ys[len(ys)/2]}
	}
	median := func(v []int) int {
		slices.Sort(v)
		return v[len(v)/2]
	}
	// The anchors near, by buckets of 16 x 16.
	const bucket = 16
	bw, bh := (w+bucket-1)/bucket, (h+bucket-1)/bucket
	buckets := make([][]int, bw*bh)
	for i := range c.anchors {
		a := &c.anchors[i]
		bi := min(bh-1, a.y/bucket)*bw + min(bw-1, a.x/bucket)
		buckets[bi] = append(buckets[bi], i)
	}
	var xs, ys []int
	for i := range c.anchors {
		a := &c.anchors[i]
		xs, ys = xs[:0], ys[:0]
		for gy := max(0, (a.y-12)/bucket); gy <= min(bh-1, (a.y+12)/bucket); gy++ {
			for gx := max(0, (a.x-12)/bucket); gx <= min(bw-1, (a.x+12)/bucket); gx++ {
				for _, j := range buckets[gy*bw+gx] {
					o := &c.anchors[j]
					if abs(o.x-a.x) <= 12 && abs(o.y-a.y) <= 12 {
						xs = append(xs, raw[j][0])
						ys = append(ys, raw[j][1])
					}
				}
			}
		}
		dx, dy := median(xs), median(ys)
		if gs, ok := gstep[a.gid]; a.gid != 0 && ok {
			// In a group: its step; the anchor leaves after 4 frames in a
			// row of a sure step of its own that is not the group's.
			gx, gy := gs[0], gs[1]
			switch {
			case sure[i] && raw[i] != [2]int{gx, gy}:
				a.disagree++
			case sure[i]:
				a.disagree = 0
			}
			if a.disagree >= 4 {
				a.gid, a.group, a.disagree = 0, 0, 0
				st.GroupBytes += IDBytes // left its group
			} else {
				dx, dy = gx, gy
			}
		}
		x, y := min(w-B, max(0, a.x+dx)), min(h-B, max(0, a.y+dy))
		a.vx, a.vy = x-a.x, y-a.y
		steps[i] = [2]int{a.vx, a.vy}
	}
}

// hidden says whether most of the anchor's place was another anchor's at
// the last drawing (it is under it).
func (c *Coder) hidden(a *anchor) bool {
	if len(c.owner) != c.w*c.h {
		return false
	}
	others := 0
	for j := 0; j < B; j++ {
		for _, id := range c.owner[(a.y+j)*c.w+a.x:][:B] {
			if id != 0 && id != a.id {
				others++
			}
		}
	}
	return others*2 > B*B
}

// meshSteps: the anchors a mesh on springs. Each anchor's own step pulls
// it (when sure), the springs to its neighbours pull it to theirs: ten
// rounds of each anchor the weighted mean of its own step (weight 4) and
// its neighbours' (1 each). A spring breaks where its two ends were sure of
// steps 2 or more apart 3 frames in a row (a head against the background);
// two neighbours 8 apart moving alike 15 frames get a spring again.
func (c *Coder) meshSteps(raw [][2]int, sure []bool, steps [][2]int) {
	n := len(c.anchors)
	idx := make(map[uint32]int, n)
	for i := range c.anchors {
		idx[c.anchors[i].id] = i
	}
	for i := range c.anchors {
		a := &c.anchors[i]
		for sl, id := range a.links {
			if id == 0 {
				continue
			}
			j, ok := idx[id]
			if !ok {
				a.links[sl], a.bad[sl] = 0, 0
				continue
			}
			if !sure[i] || !sure[j] {
				continue
			}
			if max(abs(raw[i][0]-raw[j][0]), abs(raw[i][1]-raw[j][1])) >= 2 {
				a.bad[sl]++
			} else {
				a.bad[sl] = 0
			}
			if a.bad[sl] >= 3 {
				a.links[sl], a.bad[sl] = 0, 0
				o := &c.anchors[j]
				if o.links[sl^1] == a.id {
					o.links[sl^1], o.bad[sl^1] = 0, 0
				}
			}
		}
	}
	cells := c.cells()
	for i := range c.anchors {
		c.attach(i, false, cells)
	}
	sx, sy := make([]float64, n), make([]float64, n)
	nx, ny := make([]float64, n), make([]float64, n)
	for i := range c.anchors {
		if sure[i] {
			sx[i], sy[i] = float64(raw[i][0]), float64(raw[i][1])
		}
	}
	for range 10 {
		for i := range c.anchors {
			wsum, ax, ay := 0.0, 0.0, 0.0
			if sure[i] {
				wsum, ax, ay = 4, 4*float64(raw[i][0]), 4*float64(raw[i][1])
			}
			for _, id := range c.anchors[i].links {
				if j, ok := idx[id]; id != 0 && ok {
					wsum++
					ax += sx[j]
					ay += sy[j]
				}
			}
			if wsum > 0 {
				nx[i], ny[i] = ax/wsum, ay/wsum
			} else {
				nx[i], ny[i] = 0, 0
			}
		}
		sx, nx = nx, sx
		sy, ny = ny, sy
	}
	for i := range c.anchors {
		a := &c.anchors[i]
		dx, dy := int(math.Round(sx[i])), int(math.Round(sy[i]))
		dx, dy = max(-8, min(8, dx)), max(-8, min(8, dy))
		x, y := min(c.w-B, max(0, a.x+dx)), min(c.h-B, max(0, a.y+dy))
		a.vx, a.vy = x-a.x, y-a.y
		steps[i] = [2]int{a.vx, a.vy}
	}
}

// cells files the anchors by the 8 x 8 cell their place is in (for attach).
func (c *Coder) cells() map[int][]int {
	m := make(map[int][]int, len(c.anchors))
	for i := range c.anchors {
		a := &c.anchors[i]
		k := a.y/B*1024 + a.x/B
		m[k] = append(m[k], i)
	}
	return m
}

// attach gives anchor i springs to the neighbours 8 apart (within 2) whose
// side is free: at once for a new anchor, else after 15 frames moving alike.
func (c *Coder) attach(i int, now bool, cells map[int][]int) {
	a := &c.anchors[i]
	want := [4][2]int{{-B, 0}, {B, 0}, {0, -B}, {0, B}}
	for sl := range want {
		if a.links[sl] != 0 {
			continue
		}
		tx, ty := a.x+want[sl][0], a.y+want[sl][1]
		if tx < -2 || ty < -2 || tx > c.w-B+2 || ty > c.h-B+2 {
			continue // past the picture's edge
		}
		var near []int
		for cy := (ty - 2) / B; cy <= (ty+2)/B; cy++ {
			for cx := (tx - 2) / B; cx <= (tx+2)/B; cx++ {
				near = append(near, cells[cy*1024+cx]...)
			}
		}
		for _, j := range near {
			o := &c.anchors[j]
			if j == i || o.links[sl^1] != 0 || abs(o.x-a.x-want[sl][0]) > 2 || abs(o.y-a.y-want[sl][1]) > 2 {
				continue
			}
			if !now {
				lo, hi := min(a.id, o.id), max(a.id, o.id)
				if c.bonds[uint64(lo)<<32|uint64(hi)] < 15 {
					continue
				}
			}
			a.links[sl], o.links[sl^1] = o.id, a.id
			break
		}
	}
}

// prio orders the anchors on top: those brought up to date this frame over
// the frozen (under others); then the head's layer over the background's,
// then the latest seen.
func (c *Coder) prio(a *anchor) int {
	p := int(a.layer)<<24 + a.seen
	if a.seen == c.frame {
		p += 1 << 28 // brought up to date this frame: over every frozen one, whatever its layer
	}
	return p
}

// layerAt is layer l's motion at the anchor's middle.
func (c *Coder) layerAt(l int, a *anchor) (float64, float64) {
	m := &c.model[l]
	x, y := float64(a.x)+B/2, float64(a.y)+B/2
	return m[0] + m[1]*x + m[2]*y, m[3] + m[4]*x + m[5]*y
}

// solve3 solves a 3 x 3 system (false when it is near singular).
func solve3(a [3][3]float64, b [3]float64) ([3]float64, bool) {
	for col := 0; col < 3; col++ {
		p := col
		for r := col + 1; r < 3; r++ {
			if math.Abs(a[r][col]) > math.Abs(a[p][col]) {
				p = r
			}
		}
		if math.Abs(a[p][col]) < 1e-9 {
			return b, false
		}
		a[col], a[p] = a[p], a[col]
		b[col], b[p] = b[p], b[col]
		for r := 0; r < 3; r++ {
			if r == col {
				continue
			}
			f := a[r][col] / a[col][col]
			for k := col; k < 3; k++ {
				a[r][k] -= f * a[col][k]
			}
			b[r] -= f * b[col]
		}
	}
	return [3]float64{b[0] / a[0][0], b[1] / a[1][1], b[2] / a[2][2]}, true
}

// layerSteps: two layers, each one motion fitted to its sure anchors' steps
// (least squares on dx, dy = c + ax + by, twice, the steps more than 2 off
// left out the second time; the turn and the scale held small unless the
// steps show them); a sure anchor whose steps the other layer explains
// better (by 0.75) 2 frames in a row goes to it (3 bytes); a head is born
// from 12 sure anchors the background does not explain (1.5 off). Every
// anchor moves by its layer's motion at its place. A layer's motion is 12
// bytes a frame while it moves.
func (c *Coder) layerSteps(st *Stats, raw [][2]int, sure []bool, steps [][2]int) {
	fit := func(l int) {
		var use []int
		for i := range c.anchors {
			if sure[i] && int(c.anchors[i].layer) == l {
				use = append(use, i)
			}
		}
		for round := 0; round < 2 && len(use) >= 6; round++ {
			var A [3][3]float64
			var bx, by [3]float64
			for _, i := range use {
				a := &c.anchors[i]
				v := [3]float64{1, float64(a.x) + B/2, float64(a.y) + B/2}
				for r := 0; r < 3; r++ {
					for k := 0; k < 3; k++ {
						A[r][k] += v[r] * v[k]
					}
					bx[r] += v[r] * float64(raw[i][0])
					by[r] += v[r] * float64(raw[i][1])
				}
			}
			// The turn and the scale pulled to none (a ridge on their terms).
			A[1][1] += 2e5
			A[2][2] += 2e5
			sx, ok1 := solve3(A, bx)
			sy, ok2 := solve3(A, by)
			if !ok1 || !ok2 {
				break
			}
			c.model[l] = [6]float64{sx[0], sx[1], sx[2], sy[0], sy[1], sy[2]}
			keep := use[:0]
			for _, i := range use {
				px, py := c.layerAt(l, &c.anchors[i])
				if math.Hypot(px-float64(raw[i][0]), py-float64(raw[i][1])) <= 2 {
					keep = append(keep, i)
				}
			}
			use = keep
		}
	}
	fit(0)
	fit(1)
	off := func(l, i int) float64 {
		px, py := c.layerAt(l, &c.anchors[i])
		return math.Hypot(px-float64(raw[i][0]), py-float64(raw[i][1]))
	}
	heads := 0
	for i := range c.anchors {
		if c.anchors[i].layer == 1 {
			heads++
		}
	}
	if heads == 0 {
		// A head is born where the background's motion does not hold.
		var seed []int
		for i := range c.anchors {
			if sure[i] && off(0, i) > 1.5 {
				seed = append(seed, i)
			}
		}
		if len(seed) >= 12 {
			for _, i := range seed {
				c.anchors[i].layer, c.anchors[i].vote = 1, 0
			}
			st.GroupBytes += 3 * len(seed)
			c.model[1] = [6]float64{}
			fit(1)
		}
	} else {
		for i := range c.anchors {
			a := &c.anchors[i]
			if !sure[i] {
				continue
			}
			own, other := off(int(a.layer), i), off(1-int(a.layer), i)
			if other+0.75 < own {
				a.vote++
			} else {
				a.vote = 0
			}
			if a.vote >= 2 {
				a.layer, a.vote = 1-a.layer, 0
				st.GroupBytes += 3
			}
		}
	}
	for l := range c.model {
		m := c.model[l]
		if math.Abs(m[0])+math.Abs(m[3]) > 0.05 || math.Abs(m[1])+math.Abs(m[2])+math.Abs(m[4])+math.Abs(m[5]) > 1e-4 {
			st.GroupBytes += 12
		}
	}
	for i := range c.anchors {
		a := &c.anchors[i]
		px, py := c.layerAt(int(a.layer), a)
		dx, dy := max(-16, min(16, int(math.Round(px)))), max(-16, min(16, int(math.Round(py))))
		x, y := min(c.w-B, max(0, a.x+dx)), min(c.h-B, max(0, a.y+dy))
		a.vx, a.vy = x-a.x, y-a.y
		steps[i] = [2]int{a.vx, a.vy}
	}
}

// hiding says whether anchors under others are kept frozen (the mesh, or
// the layers with LayerHide) rather than dropped when spare.
func (c *Coder) hiding() bool {
	return c.Mesh || c.Layers && c.LayerHide
}

// Sizes are what the coder holds: the looks of all anchors and the shared
// cache's looks (for finding what grows).
func (c *Coder) Sizes() (looks, stored int) {
	for i := range c.anchors {
		looks += len(c.anchors[i].looks)
	}
	for _, list := range c.store {
		stored += len(list)
	}
	return
}

// visDiffBelow is visDiff, stopping once it is past limit (it returns then
// a value past limit).
func visDiffBelow(a, b *[3 * B * B]byte, limit int) int {
	d := 0
	for k := 0; k < 3; k++ {
		for y := 0; y < B; y += 2 {
			for x := 0; x < B; x += 2 {
				o := k*B*B + y*B + x
				v := int(a[o]) + int(a[o+1]) + int(a[o+B]) + int(a[o+B+1]) - int(b[o]) - int(b[o+1]) - int(b[o+B]) - int(b[o+B+1])
				if v = abs(v) / 4; v > d {
					d = v
					if d > limit {
						return d
					}
				}
			}
		}
	}
	return d
}

// palette finds, among the looks of anchor i and of its neighbours (within
// 16: the looks they showed in the last 150 frames), the one nearest the
// block by what the decoder would show (put under the block's light, the
// worst 2 x 2 part), when within Palette. It returns its index in anchor
// i's own looks (own), or a copy from a neighbour.
func (c *Coder) palette(i int, px *[3 * B * B]byte) (int, look, bool, bool) {
	a := &c.anchors[i]
	found, bestD, bestJ, own := false, c.Palette, -1, false
	var best look
	try := func(lk *look, j int, mine bool) {
		adj := *lk
		fit(&adj, px)
		if d := visDiffBelow(&adj.px, px, bestD); d <= bestD && (!found || d < bestD) {
			found, bestD, bestJ, own, best = true, d, j, mine, *lk
		}
	}
	for j := range a.looks {
		if j != a.cur {
			try(&a.looks[j], j, true)
		}
	}
	for cy := (a.y - 16) / B; cy <= (a.y+16)/B; cy++ {
		for cx := (a.x - 16) / B; cx <= (a.x+16)/B; cx++ {
			for _, n := range c.cellIndex[cy*1024+cx] {
				o := &c.anchors[n]
				if n == i || abs(o.x-a.x) > 16 || abs(o.y-a.y) > 16 {
					continue
				}
				for j := range o.looks {
					if o.used[j] >= c.frame-150 {
						try(&o.looks[j], -1, false)
					}
				}
			}
		}
	}
	return bestJ, best, own, found
}

// denoise cleans the camera's noise in time (as the pre-filters of H.264
// coders, hqdn3d): each sample against its cleaned value the frame before;
// a difference within the noise (6 on Y, 4 on Cb, Cr) moves it 30% of the
// way, up to twice that half the way, past it the sample as it is (a real
// change: no smear).
func (c *Coder) denoise(src [3][]byte, w, h int) [3][]byte {
	if len(c.clean[0]) != w*h {
		for k := range c.clean {
			c.clean[k] = append([]byte(nil), src[k]...)
		}
		return c.clean
	}
	for k := range c.clean {
		t := 6
		if k > 0 {
			t = 4
		}
		cl, in := c.clean[k], src[k]
		for i, v := range in {
			d := int(v) - int(cl[i])
			switch ad := abs(d); {
			case ad <= t:
				cl[i] = byte(int(cl[i]) + (d*3+5)/10)
			case ad <= 2*t:
				cl[i] = byte(int(cl[i]) + d/2)
			default:
				cl[i] = v
			}
		}
	}
	return c.clean
}

// Cleaned is the frame the coder took after the denoise (nil without it).
func (c *Coder) Cleaned() [3][]byte {
	if !c.Denoise {
		return [3][]byte{}
	}
	return c.clean
}

// correct sends a new look as a base and a correction (Correct): the base
// is the look anchor i shows, a look of its palette (its own or a
// neighbour's) or the block the picture before shows there, put under the
// block's light; the correction moves each 2 x 2 part of each plane to the
// block's mean, in steps of 4 (a map of the parts moved: 6 bytes, a byte
// each). It returns the look and its bytes, when within Correct and
// cheaper than the block whole.
type baseCand struct {
	lk  look
	ref int // its reference's bytes
}

// bases: what a new look at (x, y) (of anchor i, or -1 for a new anchor)
// can be sent against: the look shown (0 bytes), its other looks (a byte),
// the block shown there (a byte), the neighbours' looks within 16 (2 bytes).
func (c *Coder) bases(x, y, i int, prev [3][]byte) []baseCand {
	var cands []baseCand
	if i >= 0 {
		a := &c.anchors[i]
		cands = append(cands, baseCand{a.looks[a.cur], 0})
		for j := range a.looks {
			if j != a.cur {
				cands = append(cands, baseCand{a.looks[j], 1})
			}
		}
	}
	if prev[0] != nil {
		cands = append(cands, baseCand{look{px: c.block(prev, x, y)}, 1})
	}
	if c.cellIndex != nil {
		for cy := (y - 16) / B; cy <= (y+16)/B; cy++ {
			for cx := (x - 16) / B; cx <= (x+16)/B; cx++ {
				for _, n := range c.cellIndex[cy*1024+cx] {
					o := &c.anchors[n]
					if n != i && abs(o.x-x) <= 16 && abs(o.y-y) <= 16 {
						cands = append(cands, baseCand{o.looks[o.cur], 2})
					}
				}
			}
		}
	}
	return cands
}

// finish moves lk's 2 x 2 means to px's in steps of 4; its bytes: the map of
// the parts moved (6) and a byte a part moved, or a byte when none is.
func finish(lk *look, px *[3 * B * B]byte) int {
	n := 0
	for k := 0; k < 3; k++ {
		for y := 0; y < B; y += 2 {
			for x := 0; x < B; x += 2 {
				o := k*B*B + y*B + x
				d := (int(px[o]) + int(px[o+1]) + int(px[o+B]) + int(px[o+B+1]) - int(lk.px[o]) - int(lk.px[o+1]) - int(lk.px[o+B]) - int(lk.px[o+B+1])) / 4
				q := (d + 2*sign(d)) / 4
				if q == 0 {
					continue
				}
				n++
				for _, at := range [4]int{o, o + 1, o + B, o + B + 1} {
					lk.px[at] = byte(min(255, max(0, int(lk.px[at])+4*q)))
				}
			}
		}
	}
	if n == 0 {
		return 1
	}
	return 6 + n
}

func (c *Coder) correct(x, y, i int, px *[3 * B * B]byte, prev [3][]byte) (look, int, bool) {
	if c.Correct <= 0 {
		return look{}, 0, false
	}
	best, bestCost := look{}, LookBytes
	for _, cd := range c.bases(x, y, i, prev) {
		lk := cd.lk
		cost := cd.ref
		if fit(&lk, px) {
			cost += OffsetBytes
		}
		if visDiffBelow(&lk.px, px, c.Correct) > c.Correct {
			continue
		}
		cost += finish(&lk, px)
		if cost < bestCost {
			best, bestCost = lk, cost
		}
	}
	if bestCost >= LookBytes {
		return look{}, 0, false
	}
	return best, bestCost, true
}

// newLook: a new look at (x, y) (of anchor i, or -1 for a new anchor) by
// strokes or by a correction, when either is on and cheaper than the look.
func (c *Coder) newLook(x, y, i int, px *[3 * B * B]byte) (look, int, int, bool) {
	if c.Strokes > 0 {
		return c.strokes(x, y, i, px, c.shown)
	}
	lk, cost, ok := c.correct(x, y, i, px, c.shown)
	return lk, cost, 0, ok
}

// StrokeBytes: a stroke's bytes: the brush, the turn (64 steps) and mirror,
// the gain on Y, the gains on Cb and Cr (4 bits each).
const StrokeBytes = 4

const turns = 64

var (
	turnedOnce sync.Once
	turned     [][2][len(brushSet)][B * B]float32 // turned[turn][mirror][brush]: unit, mean 0
)

// turnBrushes makes every brush turned (64 steps around) and mirrored, as the
// decoder makes them: the brush's u across, v along; a pixel's (dx, dy)
// from the block's middle is at u = c dx + s dy, v = -s dx + c dy (v
// negated mirrored), the brush read there bilinearly (its edge held past it).
func turnBrushes() {
	turned = make([][2][len(brushSet)][B * B]float32, turns)
	for t := 0; t < turns; t++ {
		th := 2 * math.Pi * float64(t) / turns
		cs, sn := math.Cos(th), math.Sin(th)
		for m := 0; m < 2; m++ {
			for b := range brushSet {
				var v [B * B]float64
				var mean float64
				for y := 0; y < B; y++ {
					for x := 0; x < B; x++ {
						dx, dy := float64(x)-3.5, float64(y)-3.5
						u, w := cs*dx+sn*dy, -sn*dx+cs*dy
						if m == 1 {
							w = -w
						}
						v[y*B+x] = brushAt(&brushSet[b], u+3.5, w+3.5)
						mean += v[y*B+x]
					}
				}
				mean /= B * B
				var n float64
				for j := range v {
					v[j] -= mean
					n += v[j] * v[j]
				}
				n = math.Sqrt(math.Max(n, 1e-12))
				for j := range v {
					turned[t][m][b][j] = float32(v[j] / n)
				}
			}
		}
	}
}

func brushAt(b *[B * B]int16, u, v float64) float64 {
	u, v = math.Min(math.Max(u, 0), B-1), math.Min(math.Max(v, 0), B-1)
	u0, v0 := int(math.Min(u, B-2)), int(math.Min(v, B-2))
	fu, fv := u-float64(u0), v-float64(v0)
	g := func(i, j int) float64 { return float64(b[j*B+i]) / 4096 }
	a := g(u0, v0)*(1-fu) + g(u0+1, v0)*fu
	c := g(u0, v0+1)*(1-fu) + g(u0+1, v0+1)*fu
	return a*(1-fv) + c*fv
}

// stroke puts on lk the brush stroke that takes the most of what is left of
// px on Y: the turn from the rest's main gradient (and the half turn, each
// a step either way), both mirrors, all brushes; its gains quantised (Y in
// steps of 8 of the unit brush, Cb and Cr of 16 within 7). False when no
// stroke helps.
func stroke(lk *look, px *[3 * B * B]byte) bool {
	turnedOnce.Do(turnBrushes)
	var r [3][B * B]float32
	for k := 0; k < 3; k++ {
		for j := 0; j < B*B; j++ {
			r[k][j] = float32(int(px[k*B*B+j]) - int(lk.px[k*B*B+j]))
		}
	}
	var jxx, jyy, jxy float64
	for y := 0; y < B-1; y++ {
		for x := 0; x < B-1; x++ {
			gx := float64(r[0][y*B+x+1] - r[0][y*B+x] + r[0][(y+1)*B+x+1] - r[0][(y+1)*B+x])
			gy := float64(r[0][(y+1)*B+x] - r[0][y*B+x] + r[0][(y+1)*B+x+1] - r[0][y*B+x+1])
			jxx, jyy, jxy = jxx+gx*gx, jyy+gy*gy, jxy+gx*gy
		}
	}
	t0 := int(math.Round(0.5 * math.Atan2(2*jxy, jxx-jyy) / (2 * math.Pi) * turns))
	bt, bm, bb, bd := 0, 0, 0, float32(0)
	for _, half := range [2]int{0, turns / 2} {
		for dt := -1; dt <= 1; dt++ {
			t := ((t0+half+dt)%turns + turns) % turns
			for m := 0; m < 2; m++ {
				set := &turned[t][m]
				for b := range set {
					var d float32
					for j, v := range set[b] {
						d += v * r[0][j]
					}
					if d < 0 {
						d = -d
					}
					if d > bd {
						bt, bm, bb, bd = t, m, b, d
					}
				}
			}
		}
	}
	br := &turned[bt][bm][bb]
	var gy, gb, gr float32
	for j, v := range br {
		gy += v * r[0][j]
		gb += v * r[1][j]
		gr += v * r[2][j]
	}
	qy := max(-127, min(127, int(math.Round(float64(gy)/8))))
	if qy == 0 {
		return false
	}
	qb := max(-7, min(7, int(math.Round(float64(gb)/16))))
	qr := max(-7, min(7, int(math.Round(float64(gr)/16))))
	for j, v := range br {
		for k, q := range [3]float32{float32(qy) * 8, float32(qb) * 16, float32(qr) * 16} {
			o := k*B*B + j
			lk.px[o] = byte(min(255, max(0, int(lk.px[o])+int(math.Round(float64(q*v))))))
		}
	}
	return true
}

// strokes: a new look as a base (correct's, or the block's flat colour: 3
// bytes), then up to Strokes strokes of the brushes (on the two nearest
// bases and the flat colour), then the 2 x 2 correction (when within
// Correct, 48 if unset); the cheapest, with its strokes.
func (c *Coder) strokes(x, y, i int, px *[3 * B * B]byte, prev [3][]byte) (look, int, int, bool) {
	gate := c.Correct
	if gate <= 0 {
		gate = 48
	}
	type start struct {
		lk   look
		cost int
		d    int
		flat bool
	}
	var starts []start
	for _, cd := range c.bases(x, y, i, prev) {
		lk := cd.lk
		cost := cd.ref
		if fit(&lk, px) {
			cost += OffsetBytes
		}
		starts = append(starts, start{lk, cost, visDiff(&lk.px, px), false})
	}
	slices.SortStableFunc(starts, func(a, b start) int { return a.d - b.d })
	m := means(px)
	var fl look
	for k := 0; k < 3; k++ {
		for j := 0; j < B*B; j++ {
			fl.px[k*B*B+j] = byte(m[k])
		}
	}
	starts = append(starts, start{fl, 3, visDiff(&fl.px, px), true})
	best, bestCost, bestN := look{}, LookBytes, 0
	for si, s := range starts {
		lk := s.lk
		draw := si < 2 || s.flat
		for n := 0; ; n++ {
			if visDiffBelow(&lk.px, px, gate) <= gate {
				f := lk
				if t := s.cost + StrokeBytes*n + finish(&f, px); t < bestCost {
					best, bestCost, bestN = f, t, n
				}
			}
			if !draw || n == c.Strokes || s.cost+StrokeBytes*(n+1) >= bestCost || !stroke(&lk, px) {
				break
			}
		}
	}
	if bestCost >= LookBytes {
		// A test's count: the nearest (worst 2 x 2) any start came with its strokes.
		d := 1 << 30
		for _, s := range starts[:min(2, len(starts))] {
			lk := s.lk
			for n := 0; n < c.Strokes && stroke(&lk, px); n++ {
			}
			d = min(d, visDiff(&lk.px, px))
		}
		lk := fl
		for n := 0; n < c.Strokes && stroke(&lk, px); n++ {
		}
		StrokeMiss[min(d, visDiff(&lk.px, px))/16]++
		return look{}, 0, 0, false
	}
	return best, bestCost, bestN, true
}

// StrokeMiss: new looks no stroke made within the gate, by the worst 2 x 2
// part reached (in steps of 16; a test's count).
var StrokeMiss [17]int

func sign(v int) int {
	switch {
	case v > 0:
		return 1
	case v < 0:
		return -1
	}
	return 0
}

// brushWeight is a brush's weight across its 10 x 10: soft to its edge,
// reaching a pixel into the neighbours.
var brushWeight = [E]uint32{1, 4, 9, 13, 16, 16, 13, 9, 4, 1}

// drawBrushes sums every anchor's look as a brush: its 8 x 8 in the middle
// of its 10 x 10 surround (the ring from the surround the look was made
// with, moved to its light), the weights soft to the edge, so that
// neighbours blend over a pixel and no square shows.
func (c *Coder) drawBrushes() {
	w, h := c.w, c.h
	for i := range c.anchors {
		a := &c.anchors[i]
		lk := &a.looks[a.cur]
		for j := 0; j < E; j++ {
			y := a.y - 1 + j
			if y < 0 || y >= h {
				continue
			}
			for x := 0; x < E; x++ {
				xx := a.x - 1 + x
				if xx < 0 || xx >= w {
					continue
				}
				wt := brushWeight[j] * brushWeight[x]
				o := y*w + xx
				c.wsum[o] += wt
				for k := 0; k < 3; k++ {
					var v byte
					if j >= 1 && j <= B && x >= 1 && x <= B {
						v = lk.px[k*B*B+(j-1)*B+x-1]
					} else if lk.hasExt {
						v = lk.ext[k*E*E+j*E+x]
					} else {
						// No surround yet: the look's edge pixel.
						v = lk.px[k*B*B+min(B-1, max(0, j-1))*B+min(B-1, max(0, x-1))]
					}
					c.acc[k*w*h+o] += wt * uint32(v)
				}
			}
		}
	}
}
