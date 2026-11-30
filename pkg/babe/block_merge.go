package babe

import (
	"fmt"
	"math"
	"math/bits"
)

// Flat macroblocks merged (the block mode's pictures and video): aligned
// groups of 2x2, 4x4 or 8x8 macroblocks that are all whole, solid and of
// one value (a wall, the sky, a call's background) are coded once. A
// channel's size stream starts with a bit: merged or not; merged, a
// quadtree of merge flags over the macroblock grid follows, then the size
// bits of the macroblocks not merged; a merged group has one type bit (0)
// and one value, at its top-left macroblock's place, and no size bit. The
// picture is the same. The encoder plans its macroblocks first (planMerge:
// each whole one's values and mask, as squareCore makes them), merges a
// channel when at least blockMergeMin of its macroblocks go, and codes
// from the plan, skipping the merged ones. The planar decoder reads the
// groups as they are (decodeChannelToPlane); the other paths have the
// streams expanded back first (mergePayload).

const channelFlagMerge = 1 << 6

// blockMergeMin is the share of a channel's macroblocks a merge must take
// away to be used.
var blockMergeMin = 0.1

// mergeVisit walks the merge quadtree of a gw x gh macroblock grid in its
// order: groups of 8x8 macroblocks in rows, each a flag where it lies
// wholly within the grid (merged: done) and else its four quarters, down to
// 2x2 groups. flag is asked for a group that fits and says whether it is
// merged.
func mergeVisit(gw, gh int, flag func(x, y, n int) bool) {
	var node func(x, y, n int)
	node = func(x, y, n int) {
		if x >= gw || y >= gh {
			return
		}
		if x+n <= gw && y+n <= gh && flag(x, y, n) {
			return
		}
		if n == 2 {
			return
		}
		m := n / 2
		node(x, y, m)
		node(x+m, y, m)
		node(x, y+m, m)
		node(x+m, y+m, m)
	}
	for y := 0; y < gh; y += 8 {
		for x := 0; x < gw; x += 8 {
			node(x, y, 8)
		}
	}
}

// mergeLayout reads a merged payload's channel's head of the size stream
// (sizeR, left after it): for each macroblock of the gw x gh grid 0 (not
// merged), n (the leader of a merged group of n x n) or -1 (covered); nil
// when the channel is not merged.
func mergeLayout(sizeR *bitReader, gw, gh int, lead []int8) ([]int8, error) {
	on, err := sizeR.readBit()
	if err != nil {
		return nil, err
	}
	if !on {
		return nil, nil
	}
	lead = grow(lead, gw*gh)
	clear(lead)
	var bad error
	mergeVisit(gw, gh, func(x, y, n int) bool {
		m, err := sizeR.readBit()
		if err != nil {
			bad = err
			return true
		}
		if m {
			for yy := y; yy < y+n; yy++ {
				for xx := x; xx < x+n; xx++ {
					lead[yy*gw+xx] = -1
				}
			}
			lead[y*gw+x] = int8(n)
		}
		return m
	})
	return lead, bad
}

// bitAppender writes bits most significant first.
type bitAppender struct {
	b []byte
	n int
}

func (w *bitAppender) bit(v bool) {
	if w.n%8 == 0 {
		w.b = append(w.b, 0)
	}
	if v {
		w.b[len(w.b)-1] |= 0x80 >> (w.n % 8)
	}
	w.n++
}

// deltaValues decodes a value stream (the first value, then int8 deltas).
func deltaValues(packed []byte, n int) ([]byte, error) {
	if n == 0 {
		return nil, nil
	}
	if len(packed) < n {
		return nil, fmt.Errorf("block: value stream truncated")
	}
	v := make([]byte, n)
	v[0] = packed[0]
	for i := 1; i < n; i++ {
		v[i] = decodeDelta8(v[i-1], int8(packed[i]))
	}
	return v, nil
}

// deltaPack codes values as a value stream.
func deltaPack(v []byte) []byte {
	if len(v) == 0 {
		return nil
	}
	out := make([]byte, len(v))
	out[0] = v[0]
	for i := 1; i < len(v); i++ {
		out[i] = byte(encodeDelta8(v[i-1], v[i]))
	}
	return out
}

// mergePayload expands a merged raw block payload's flat macroblocks back
// (merging is mergeScratch.merge's).
func mergePayload(raw []byte, forward bool) ([]byte, error) {
	if forward {
		return nil, fmt.Errorf("block: merging is mergeScratch's")
	}
	h, chans, err := splitPayload(raw, channelFlagMerge, false)
	if err != nil {
		return nil, err
	}
	if h.macro <= h.small {
		return nil, fmt.Errorf("block: merging needs macroblocks")
	}
	for c := range chans {
		if err = unmergeChannel(&h, &chans[c]); err != nil {
			return nil, err
		}
	}
	return joinPayload(raw, channelFlagMerge, chans), nil
}

// unmergeChannel expands one channel's merged macroblocks back.
func unmergeChannel(h *payloadHeader, ch *payloadChannel) error {
	fg, err := deltaValues(ch.st[3], ch.blocks)
	if err != nil {
		return err
	}
	gw, gh := h.fullW/h.macro, h.fullH/h.macro
	per := (h.macro / h.small) * (h.macro / h.small)
	sizeR, typeR := newBitReader(ch.st[0]), newBitReader(ch.st[1])
	lead, err := mergeLayout(&sizeR, gw, gh, nil)
	if err != nil {
		return err
	}
	var size bitAppender
	if lead == nil {
		// Not merged: the size bits without the head bit.
		for range gw * gh {
			big, err := sizeR.readBit()
			if err != nil {
				return err
			}
			size.bit(big)
		}
		ch.st[0] = size.b
		return nil
	}
	var typ bitAppender
	vals := make([]byte, 0, ch.blocks)
	group := make([]byte, gw*gh) // a leader's value, by its index
	k := 0
	next := func() (byte, error) {
		if k >= len(fg) {
			return 0, fmt.Errorf("block: merged values overrun")
		}
		k++
		return fg[k-1], nil
	}
	for y := range gh {
		for x := range gw {
			i := y*gw + x
			switch {
			case lead[i] > 0:
				if _, err := typeR.readBit(); err != nil { // the leader's
					return err
				}
				v, err := next()
				if err != nil {
					return err
				}
				group[i] = v
				size.bit(true)
				typ.bit(false)
				vals = append(vals, v)
				continue
			case lead[i] < 0:
				// Covered: the value of its group's leader, up and to the
				// left at a multiple of the group's side.
				v, found := byte(0), false
				for n := 2; n <= 8 && !found; n *= 2 {
					lx, ly := x/n*n, y/n*n
					if l := lead[ly*gw+lx]; int(l) == n {
						v, found = group[ly*gw+lx], true
					}
				}
				if !found {
					return fmt.Errorf("block: a merged macroblock without a leader")
				}
				size.bit(true)
				typ.bit(false)
				vals = append(vals, v)
				continue
			}
			big, err := sizeR.readBit()
			if err != nil {
				return err
			}
			size.bit(big)
			n := 1
			if !big {
				n = per
			}
			for range n {
				t, err := typeR.readBit()
				if err != nil {
					return err
				}
				typ.bit(t)
				v, err := next()
				if err != nil {
					return err
				}
				vals = append(vals, v)
			}
		}
	}
	for k < len(fg) {
		t, err := typeR.readBit()
		if err != nil {
			return err
		}
		typ.bit(t)
		v, _ := next()
		vals = append(vals, v)
	}
	ch.st[0], ch.st[1], ch.st[3] = size.b, typ.b, deltaPack(vals)
	ch.blocks = len(vals)
	return nil
}

// macroPlan is a macroblock's planned coding: whole, and then its values
// and mask (squareCore's).
type macroPlan struct {
	big    bool
	pat    bool
	fg, bg uint8
	bits   uint64
}

// planMerge plans a channel's macroblocks of n x n (the pyramid ready, the
// blocks coded by squareCore) and its merged groups: s.mRes, s.mState (0,
// 1 a group's leader, 2 covered) and the size stream's head (sizeW: the
// merged bit, and the merge quadtree when merged). spread is the channel's
// macroblock spread.
func (s *encoderChannelScratch) planMerge(plane []uint8, stride, fullW, fullH, n int, spread int32, sizeW *bitWriter) {
	gw, gh := fullW/n, fullH/n
	g := gw * gh
	if cap(s.mRes) < g {
		s.mRes = make([]macroPlan, g)
	}
	s.mRes = s.mRes[:g]
	s.mState = grow(s.mState, g)
	clear(s.mState)
	for my := 0; my < fullH; my += n {
		for mx := 0; mx < fullW; mx += n {
			r := &s.mRes[(my/n)*gw+mx/n]
			*r = macroPlan{}
			if s.wholeMacro {
				r.big = true
			} else {
				sp := blockSpread(spread, mx, my)
				_, lo, hi := s.pyr[n/4].at(mx, my, n)
				r.big = sp > 255 || sp > 0 && int32(hi)-int32(lo) < sp
			}
			if r.big {
				r.fg, r.bg, r.pat, r.bits = s.squareCore(plane, stride, mx, my, n)
			}
		}
	}
	// Too few solid macroblocks to merge enough: no plan of groups.
	solids := 0
	for i := range s.mRes {
		if s.mRes[i].big && !s.mRes[i].pat {
			solids++
		}
	}
	gone := 0
	s.mMap = bitAppender{b: s.mMap.b[:0]}
	if float64(solids) >= s.mergeMin*float64(g) {
		gone = s.mergeGroups(gw, gh)
	}
	if g == 0 || gone == 0 || float64(gone) < s.mergeMin*float64(g) || !s.mergePays(gw, gh, gone) {
		clear(s.mState)
		sizeW.writeBit(false)
		return
	}
	sizeW.writeBit(true)
	for i := range s.mMap.n {
		sizeW.writeBit(s.mMap.b[i/8]&(0x80>>(i%8)) != 0)
	}
}

// blockMergeTrust is the share of a merge's estimated saving that must
// still pay for its map: the deltas left move to other contexts in the
// container, which the estimate does not see.
var blockMergeTrust = 0.75

// mergePays estimates from the plan whether the planned merge (gone
// macroblocks covered) saves more bits than its map costs: each covered
// macroblock saves its size bit, its type bit and its value, at the costs
// the plan suggests (the shares of whole and of solid whole macroblocks; a
// value equal to the solid one before it in the stream's order at the
// share of such repeats, another at the rest's).
func (s *encoderChannelScratch) mergePays(gw, gh, gone int) bool {
	g := gw * gh
	wholes, solids, repeats := 0, 0, 0
	prev := -1
	for i := range g {
		r := &s.mRes[i]
		if !r.big {
			prev = -1
			continue
		}
		wholes++
		if r.pat {
			prev = -1
			continue
		}
		solids++
		if int(r.fg) == prev {
			repeats++
		}
		prev = int(r.fg)
	}
	lg := func(n, k int) float64 { return math.Log2(float64(max(n, 1)) / float64(max(k, 1))) }
	bitCost := lg(g, wholes) + lg(wholes, solids)
	same, other := lg(solids, repeats), lg(solids, solids-repeats)+3
	saved := 0.0
	prev = -1
	for i := range g {
		r := &s.mRes[i]
		v := -1
		if r.big && !r.pat {
			v = int(r.fg)
		}
		if s.mState[i] == 2 {
			saved += bitCost
			if v == prev {
				saved += same
			} else {
				saved += other
			}
		}
		prev = v
	}
	ones, n := 0, s.mMap.n
	for _, x := range s.mMap.b {
		ones += bits.OnesCount8(x)
	}
	p := float64(ones) / float64(max(n, 1))
	mapCost := float64(n) * -(p*math.Log2(max(p, 1e-9)) + (1-p)*math.Log2(max(1-p, 1e-9)))
	return saved*blockMergeTrust > mapCost
}

// mergeGroups finds the planned macroblocks' merged groups (s.mState) and
// their quadtree's flags (s.mMap) in mergeVisit's order, returning how many
// macroblocks they cover: the groups of 2x2, 4x4 and 8x8 macroblocks all
// solid and of one value found bottom up first (s.mLevel: a group's value,
// -1 if none), then walked top down.
func (s *encoderChannelScratch) mergeGroups(gw, gh int) int {
	val := func(i int) int32 {
		if r := &s.mRes[i]; r.big && !r.pat {
			if s.mKey != nil {
				return int32(r.fg) | s.mKey[i]<<8
			}
			return int32(r.fg)
		}
		return -1
	}
	for l, n := range [3]int{2, 4, 8} {
		lw, lh := gw/n, gh/n
		s.mLevel[l] = grow(s.mLevel[l], lw*lh)
		for y := range lh {
			for x := range lw {
				var a, b, c, d int32
				if l == 0 {
					a, b = val(2*y*gw+2*x), val(2*y*gw+2*x+1)
					c, d = val((2*y+1)*gw+2*x), val((2*y+1)*gw+2*x+1)
				} else {
					pw, q := gw/(n/2), s.mLevel[l-1]
					a, b = q[2*y*pw+2*x], q[2*y*pw+2*x+1]
					c, d = q[(2*y+1)*pw+2*x], q[(2*y+1)*pw+2*x+1]
				}
				v := int32(-1)
				if a >= 0 && a == b && a == c && a == d {
					v = a
				}
				s.mLevel[l][y*lw+x] = v
			}
		}
	}
	gone := 0
	for y := 0; y < gh; y += 8 {
		for x := 0; x < gw; x += 8 {
			gone += s.mergeNode(gw, gh, x, y, 8)
		}
	}
	return gone
}

// mergeNode is mergeVisit's node of side n at (x, y) for mergeGroups.
func (s *encoderChannelScratch) mergeNode(gw, gh, x, y, n int) int {
	if x >= gw || y >= gh {
		return 0
	}
	if x+n <= gw && y+n <= gh {
		l := bits.TrailingZeros(uint(n)) - 1 // 2, 4, 8: levels 0, 1, 2
		ok := s.mLevel[l][(y/n)*(gw/n)+x/n] >= 0
		s.mMap.bit(ok)
		if ok {
			for yy := y; yy < y+n; yy++ {
				st := s.mState[yy*gw+x : yy*gw+x+n]
				for k := range st {
					st[k] = 2
				}
			}
			s.mState[y*gw+x] = 1
			return n*n - 1
		}
	}
	if n == 2 {
		return 0
	}
	m := n / 2
	return s.mergeNode(gw, gh, x, y, m) + s.mergeNode(gw, gh, x+m, y, m) +
		s.mergeNode(gw, gh, x, y+m, m) + s.mergeNode(gw, gh, x+m, y+m, m)
}
