package pyr

import (
	"fmt"
	"image"
	"sort"
)

// Stats counts actual wire bytes (not prospective matches before raw fallback).
type Stats struct {
	Rules, NewRules, DefinitionBytes, Literals int
	Refs                                       [levels]int // emitted references by level, first level at index zero
	Raw                                        bool
	Solid, Repeat                              bool
	ChangedPixels                              int
}

// Encoder's zero value learns through level six. Flat restricts a new
// encoder to pixel pairs: the control in the experiment.
type Encoder struct {
	Flat    bool
	Stats   Stats
	w, h    int
	seq     uint32
	ids     map[uint64]uint32
	rules   []rule
	pending []rule // selected after the previous frame, not yet on the wire
	votes   []candidate
	prev    *image.YCbCr // owned, tightly packed, never the camera's buffer
}

type candidate struct {
	rule
	n int
}

// Bounded heavy-hitter candidates. Unrelated pairs in the same bucket
// cancel one vote, so a noisy camera cannot allocate a map entry per pair.
func (e *Encoder) observe(k uint64, r rule) {
	h := (k ^ (k >> 33)) * 0xff51afd7ed558ccd
	h = (h ^ (h >> 33)) * 0xc4ceb9fe1a85ec53
	v := &e.votes[(h^(h>>33))%uint64(len(e.votes))]
	switch {
	case v.n == 0:
		*v = candidate{r, 1}
	case v.rule == r:
		v.n++
	default:
		v.n--
	}
}

// Compared to the two children, a two-byte reference saves at least four
// literal bytes at level one, two reference bytes above. Use recent votes
// to estimate future uses; pay the announcement before promoting a pair.
func gain(c candidate) int {
	save := 2
	if c.level == 1 {
		save = 4
	}
	return c.n*save - definitionSize(c.level)
}

func (e *Encoder) selectRules() {
	if len(e.rules) == maxRules {
		return
	}
	var list []int
	for i, v := range e.votes {
		if v.n > 0 && gain(v) > 0 {
			list = append(list, i)
		}
	}
	sort.Slice(list, func(i, j int) bool {
		a, b := gain(e.votes[list[i]]), gain(e.votes[list[j]])
		if a == b {
			return list[i] < list[j]
		}
		return a > b
	})
	for _, i := range list[:min(len(list), 64, maxRules-len(e.rules))] {
		e.pending = append(e.pending, e.votes[i].rule)
		e.votes[i].n = 0
	}
	for i := range e.votes {
		e.votes[i].n = (e.votes[i].n + 1) / 2
	}
}

// Encode takes one 4:4:4 frame. A size change starts a new stream. Only
// dictionary entries announced before the payload may be referenced. A
// nil packet means no change: keep displaying the last decoded picture;
// no sequence number or pending rule is consumed.
func (e *Encoder) Encode(im *image.YCbCr) ([]byte, error) {
	if im == nil || im.SubsampleRatio != image.YCbCrSubsampleRatio444 {
		return nil, fmt.Errorf("pyr: need YCbCr 4:4:4")
	}
	w, h := im.Rect.Dx(), im.Rect.Dy()
	if !dimensions(w, h) {
		return nil, fmt.Errorf("pyr: invalid size %dx%d", w, h)
	}
	if w != e.w || h != e.h || e.seq == 0 {
		*e = Encoder{Flat: e.Flat, w: w, h: h, ids: make(map[uint64]uint32), votes: make([]candidate, 1<<14)}
	}
	var scratch [maxChangesBytes + 8]byte
	patch, changed := changes(e.prev, im, scratch[:0])
	if changed == 0 {
		e.Stats = Stats{Rules: len(e.rules), Repeat: true}
		return nil, nil
	}
	out := append([]byte("PYR1"), make([]byte, header-4)...)
	le.PutUint32(out[4:], e.seq)
	le.PutUint16(out[8:], uint16(w))
	le.PutUint16(out[10:], uint16(h))
	// Short packets never announce rules. Defer them until a block/raw
	// packet, where both ends install them in their original order.
	s := Stats{Rules: len(e.rules)}
	if solidPlane(im.Y, w, h, im.YStride) && solidPlane(im.Cb, w, h, im.CStride) && solidPlane(im.Cr, w, h, im.CStride) {
		out[14] = modeSolid
		s.Solid = true
		out = append(out, im.Y[0], im.Cb[0], im.Cr[0])
	} else if changed > 0 {
		out[14] = modeChanges
		s.ChangedPixels = changed
		out = append(out, patch...)
	} else {
		out, s = e.blocksPacket(out, im)
	}
	e.prev = copyFrame(e.prev, im)
	e.seq++
	e.Stats = s
	return out, nil
}

func (e *Encoder) blocksPacket(out []byte, im *image.YCbCr) ([]byte, Stats) {
	w, h := e.w, e.h
	le.PutUint16(out[12:], uint16(len(e.pending)))
	for _, r := range e.pending {
		e.ids[key(r.a, r.b)] = firstID + uint32(len(e.rules))
		e.rules = append(e.rules, r)
		out = putRule(out, r)
	}
	s := Stats{Rules: len(e.rules), NewRules: len(e.pending), DefinitionBytes: len(out) - header}
	e.pending = e.pending[:0]
	start := len(out)
	depth := levels
	if e.Flat {
		depth = 1
	}
	for y := 0; y < h; y += 8 {
		for x := 0; x < w; x += 8 {
			out = e.tile(out, im, x, y, depth, &s)
		}
	}
	if len(e.rules) == 0 || len(out)-start >= 3*w*h {
		s.Raw, s.Literals, s.Refs = true, w*h, [levels]int{}
		out[14] = modeRaw
		out = out[:start]
		for plane, data := range [][]byte{im.Y, im.Cb, im.Cr} {
			stride := im.CStride
			if plane == 0 {
				stride = im.YStride
			}
			for y := 0; y < h; y++ {
				out = append(out, data[y*stride:y*stride+w]...)
			}
		}
	}
	e.selectRules()
	return out, s
}

func (e *Encoder) tile(out []byte, im *image.YCbCr, x, y, depth int, s *Stats) []byte {
	var nodes, best [64]uint32
	for i, p := range order {
		v := missing
		if x+p.x < e.w && y+p.y < e.h {
			xx, yy := x+p.x, y+p.y
			c := yy*im.CStride + xx
			v = uint32(im.Y[yy*im.YStride+xx])<<16 | uint32(im.Cb[c])<<8 | uint32(im.Cr[c])
		}
		nodes[i], best[i] = v, v
	}
	for l := 1; l <= depth; l++ {
		n := 1 << l
		found := false
		for i := 0; i < 64; i += n {
			a, b := nodes[i], nodes[i+n/2]
			nodes[i] = missing
			if a == missing || b == missing {
				continue
			}
			k := key(a, b)
			if id, ok := e.ids[k]; ok {
				nodes[i], best[i] = id, id
				found = true
			} else if len(e.rules) < maxRules {
				e.observe(k, rule{l, a, b})
			}
		}
		if !found {
			break
		}
	}
	if len(e.rules) == 0 {
		return out
	}
	// A high bit denotes a two-byte reference; otherwise a tag precedes
	// 1..64 literal triples. Neither command crosses a tile boundary.
	run := -1
	for i := 0; i < 64; {
		v := best[i]
		switch {
		case v == missing:
			i++
		case v < firstID:
			if run < 0 {
				run = len(out)
				out = append(out, 0)
			} else {
				out[run]++
			}
			out = putPixel(out, v)
			s.Literals++
			i++
		default:
			id := v - firstID
			l := e.rules[id].level
			out = append(out, 0x80|byte(id>>8), byte(id))
			run = -1
			s.Refs[l-1]++
			i += 1 << l
		}
	}
	return out
}
