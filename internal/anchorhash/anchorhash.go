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
	ext     [3 * E * E]byte
	cutKeys [9]uint32
	hasExt  bool
	needExt bool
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
	Global, GlobalBytes                     int // looks taken from the shared cache
	Phase, PhaseBytes                       int // looks taken a pixel off within their surround
	SameOff                                 int // the same look by the hash, its mean error to the block beyond 12
	Uncovered                               int // pixels under no anchor after the new ones (the picture before stays there)
	Dropped                                 int // anchors gone onto older ones
	Spawned                                 int // new anchors on the uncovered cells (of them by a hash near: SpawnHashed)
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
	store      map[uint32]look
	storeOrder []uint32
	Events     []Event // what the anchors did in the last frame (not the unchanged)
	MaxLooks   int     // looks kept an anchor (the one used longest ago goes)
	StayRadius int     // the look shown stays within this many bits (0: Radius)
	Phases     bool    // a block a part of a pixel off: a cut of the look's surround (a byte)
	Stats      Stats
	w, h       int
	frame      int
	anchors    []anchor
	shown      [3][]byte
	prevY      []byte
	acc        []uint32 // the soft drawing's sums
	wsum       []uint32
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
func key(px *[3 * B * B]byte) uint32 {
	var x [96]float32
	for i := 0; i < 64; i++ {
		x[i] = (float32(px[i]) - 128) / 64
	}
	for k := 1; k < 3; k++ {
		for y := 0; y < 4; y++ {
			for xx := 0; xx < 4; xx++ {
				o := k*64 + 2*y*8 + 2*xx
				v := (int(px[o]) + int(px[o+1]) + int(px[o+8]) + int(px[o+9]) + 2) / 4
				x[64+(k-1)*16+4*y+xx] = (float32(v) - 128) / 64
			}
		}
	}
	var h [64]float32
	for j := range h {
		s := hashB1[j]
		for i, v := range x {
			s += hashW1[j][i] * v
		}
		h[j] = float32(math.Tanh(float64(s)))
	}
	var out uint32
	for k := range 32 {
		s := hashB2[k]
		for j, v := range h {
			s += hashW2[k][j] * v
		}
		if s >= 0 {
			out |= 1 << k
		}
	}
	return out
}

// Radius: two keys within this many bits are the same look.
const Radius = 2

// near says whether two keys are the same look (within Radius bits); d is
// their distance.
func near(a, b uint32) (bool, int) {
	d := bits.OnesCount32(a ^ b)
	return d <= Radius, d
}

// remember puts a new look into the shared cache.
func (c *Coder) remember(lk look) {
	if c.store == nil {
		c.store = map[uint32]look{}
	}
	if _, ok := c.store[lk.key]; !ok {
		c.storeOrder = append(c.storeOrder, lk.key)
		if len(c.storeOrder) > StoreLooks {
			delete(c.store, c.storeOrder[0])
			c.storeOrder = c.storeOrder[1:]
		}
	}
	lk.hasExt, lk.needExt = false, false
	c.store[lk.key] = lk
}

// recall finds a look of the shared cache for the block: its hash within a
// bit, its mean colour within 6 levels (another place's look must not come).
func (c *Coder) recall(k uint32, px *[3 * B * B]byte) (look, bool) {
	m := means(px)
	try := func(key uint32) (look, bool) {
		lk, ok := c.store[key]
		if !ok {
			return lk, false
		}
		lm := means(&lk.px)
		if abs(m[0]-lm[0]) > 6 || abs(m[1]-lm[1]) > 6 || abs(m[2]-lm[2]) > 6 {
			return lk, false
		}
		return lk, true
	}
	if lk, ok := try(k); ok {
		return lk, true
	}
	for bit := 0; bit < 32; bit++ {
		if lk, ok := try(k ^ 1<<bit); ok {
			return lk, true
		}
	}
	return look{}, false
}

// quiet says whether two blocks differ by the noise only: their 2 x 2
// means within 6 on Y, Cb and Cr.
func quiet(a, b *[3 * B * B]byte) bool {
	for k := 0; k < 3; k++ {
		for y := 0; y < B; y += 2 {
			for x := 0; x < B; x += 2 {
				o := k*B*B + y*B + x
				d := int(a[o]) + int(a[o+1]) + int(a[o+B]) + int(a[o+B+1]) - int(b[o]) - int(b[o+1]) - int(b[o+B]) - int(b[o+B+1])
				if d > 24 || d < -24 {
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
				c.anchors = append(c.anchors, anchor{x: x, y: y, looks: []look{lk}, used: []int{0}})
			}
		}
		for k := range c.shown {
			c.shown[k] = append(c.shown[k][:0], src[k]...)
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
	for i := range c.anchors {
		a := &c.anchors[i]
		bx, by := a.x, a.y
		stay := c.lumaSAD(src[0], a.x, a.y, a.x, a.y, 1<<30)
		if stay <= 2*B*B {
			continue // the block where it was is as before: no search, it stays
		}
		bs := stay
		try := func(cx, cy int) {
			for dy := -S; dy <= S; dy++ {
				for dx := -S; dx <= S; dx++ {
					x, y := cx+dx, cy+dy
					if x < 0 || y < 0 || x+B > w || y+B > h || abs(x-a.x) > 8 || abs(y-a.y) > 8 {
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
		// On a flat area the camera's noise makes some step a little better
		// than staying: the anchor's own step counts only when clearly
		// better (by 10% and by a mean level), else it votes to stay.
		if bs*10 < stay*9 && stay-bs > B*B {
			steps[i] = [2]int{bx - a.x, by - a.y}
		}
	}
	median := func(v []int) int {
		for i := 1; i < len(v); i++ {
			for j := i; j > 0 && v[j] < v[j-1]; j-- {
				v[j], v[j-1] = v[j-1], v[j]
			}
		}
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
						xs = append(xs, steps[j][0])
						ys = append(ys, steps[j][1])
					}
				}
			}
		}
		dx, dy := median(xs), median(ys)
		x, y := min(w-B, max(0, a.x+dx)), min(h-B, max(0, a.y+dy))
		a.vx, a.vy = x-a.x, y-a.y
		steps[i] = [2]int{a.vx, a.vy}
	}
	var lastStep [2]int
	events := 0
	for i := range c.anchors {
		a := &c.anchors[i]
		moved := steps[i] != [2]int{}
		a.x, a.y = a.x+a.vx, a.y+a.vy
		// The change: the block under it, its key against the anchor's looks.
		px := c.block(src, a.x, a.y)
		// Not moved and the block as when last hashed (its 2 x 2 means within
		// 6 on every channel: the noise): the same look, nothing sent, no hash.
		if !moved && a.hasRef && quiet(&px, &a.ref) {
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
		stayR := c.StayRadius
		if stayR == 0 {
			stayR = Radius
		}
		if bits.OnesCount32(k^a.looks[a.cur].key) <= stayR {
			found, fd = a.cur, 0
		} else if lk := &a.looks[a.cur]; c.Phases && lk.hasExt {
			// A part of a pixel off: a cut of its surround.
			for p := range lk.cutKeys {
				if ok, _ := near(k, lk.cutKeys[p]); ok {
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
			if ok, d := near(k, a.looks[j].key); ok && (d < fd || d == fd && j == a.cur) {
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
			if abs(mb[0]-ml[0]) > 3 || abs(mb[1]-ml[1]) > 3 || abs(mb[2]-ml[2]) > 3 {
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
		default:
			why := &st.NewFar
			for j := range a.looks {
				if d := bits.OnesCount32(k ^ a.looks[j].key); d <= Radius+2 {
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
						if ok, _ := near(k, o.looks[j].key); ok {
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
			if lk, ok := c.recall(k, &px); ok {
				// The shared cache has it: its hash sent.
				lk.needExt = true
				add(lk)
				c.Events = append(c.Events, Event{a.x, a.y, EventCache})
				st.Global++
				st.GlobalBytes += GlobalBytes
				sent += GlobalBytes
			} else {
				// A new look: into the anchor's list and the shared cache, its pixels sent once.
				lk := look{px: px, key: k, needExt: true}
				c.remember(lk)
				add(lk)
				c.Events = append(c.Events, Event{a.x, a.y, EventNew})
				st.New++
				st.NewBytes += LookBytes
				sent += LookBytes
			}
		}
		a.used[a.cur] = c.frame
		if moved {
			// The step sent only when not the last moved anchor's (the
			// anchors near move alike: the median).
			st.Moved++
			if steps[i] != lastStep {
				st.MoveBytes += MoveBytes
				sent += MoveBytes
				lastStep = steps[i]
			}
		}
		if sent > 0 || moved {
			// Its place in the frame's list of events (below) and its flags.
			events++
			st.IDBytes += FlagBytes
			sent += FlagBytes
		}
		st.Bytes += sent
	}
	// Which anchors have an event: a map (a bit an anchor) or their numbers
	// (2 bytes each), the cheaper, and a byte saying which.
	places := 1 + min((len(c.anchors)+7)/8, IDBytes*events)
	st.IDBytes += places
	st.Bytes += places
	// Anchors gone onto older ones go (the oldest first keep their place).
	cover := make([]bool, w*h)
	mark := func(a *anchor) {
		for j := 0; j < B; j++ {
			for x := 0; x < B; x++ {
				cover[(a.y+j)*w+a.x+x] = true
			}
		}
	}
	kept := c.anchors[:0]
	for i := range c.anchors {
		a := &c.anchors[i]
		under := 0
		for j := 0; j < B; j++ {
			for x := 0; x < B; x++ {
				if cover[(a.y+j)*w+a.x+x] {
					under++
				}
			}
		}
		if under == B*B {
			st.Dropped++
			continue
		}
		mark(a)
		kept = append(kept, *a)
	}
	c.anchors = kept
	// The cells of the grid more than half uncovered: a new anchor each.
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
			if ok {
				// An uncovered place showing what the shared cache has (the background).
				c.Events = append(c.Events, Event{x, y, EventCache})
				st.Global++
				st.GlobalBytes += GlobalBytes
				st.Bytes += IDBytes + FlagBytes + GlobalBytes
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
			c.anchors = append(c.anchors, anchor{x: x, y: y, looks: []look{lk}, used: []int{c.frame}})
			mark(&c.anchors[len(c.anchors)-1])
		}
	}
	for _, v := range cover {
		if !v {
			st.Uncovered++
		}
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
	for i := range c.anchors {
		a := &c.anchors[i]
		lk := &a.looks[a.cur]
		for j := 0; j < B; j++ {
			for x := 0; x < B; x++ {
				wt := ballWeight[j] * ballWeight[x]
				o := (a.y+j)*w + a.x + x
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
// the picture shown around them (as the decoder does) and their cuts' keys.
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
		for p := range lk.cutKeys {
			cp := lk.cut(p)
			lk.cutKeys[p] = key(&cp)
		}
		lk.hasExt = true
	}
}
