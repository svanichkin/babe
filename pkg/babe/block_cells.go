package babe

import (
	"bufio"
	"fmt"
	"io"
	"sort"
	"strconv"
	"strings"
	"sync"
)

// Cell statistics of the block mode (the user's idea, 2026-11-21): every
// two-tone block's mask (a 2x2, 4x4 or 8x8 picture of two values, one bit a
// pixel, raster, the first pixel the highest bit) taken as a number, and
// counted: a table of number and count by quality, channel (luma, chroma)
// and side, with the greatest count kept as it grows. Gathered from what BabeCam
// codes, the most frequent cells can later go into a palette of 256, a
// cell then one byte of index instead of its mask.
//
// The encoder hands each block picture it codes over (Encoder.Cells); the
// masks are read back from the payload's size, type and pattern streams in
// the background, so coding is neither slowed nor changed.

// cellSides are the sides of the cells counted.
var cellSides = [3]int{2, 4, 8}

// cellCap is the most cells a table keeps: past it the rarest are dropped
// (the frequent ones are what is wanted).
const cellCap = 1 << 20

// cellTable is one channel's cells of one side: count by mask.
type cellTable struct {
	n     map[uint64]uint32
	max   uint32 // the greatest count
	total uint64 // the cells counted
}

func (t *cellTable) add(m uint64, k uint32) {
	if t.n == nil {
		t.n = map[uint64]uint32{}
	}
	c := t.n[m] + k
	t.n[m] = c
	t.max = max(t.max, c)
	t.total += uint64(k)
	if len(t.n) > cellCap {
		// Drop the rarest until a quarter is free.
		for floor := uint32(1); len(t.n) > cellCap*3/4; floor++ {
			for m, c := range t.n {
				if c <= floor {
					delete(t.n, m)
				}
			}
		}
	}
}

// CellStats counts the block mode's cells (block_cells.go).
type CellStats struct {
	mu   sync.Mutex
	tabs [100][2][len(cellSides)]cellTable // [quality][luma, chroma][side]
	grps [100][2][3]groupTable             // groups of four: 4x4 of 2x2, 8x8 of 4x4, 16x16 of 8x8
	work chan cellJob
}

// groupTable counts groups of four blocks (the user's idea: a second
// palette, of groups): the four 2x2 or 4x4 blocks of a split macroblock,
// or the 16x16 groups of four 8x8 macroblocks; by their four masks (top
// left, top right, bottom left, bottom right; raster, 0 for a solid one).
// all is the groups looked at, whole those of four blocks of the side (for
// 16x16: no macroblock split into 4x4 blocks or merged).
type groupTable struct {
	n          map[[4]uint64]uint32
	max        uint32
	all, whole uint64
}

// cellJob is a raw block payload and the quality it was coded at.
type cellJob struct {
	raw []byte
	q   int
}

// NewCellStats starts the counting of the payloads handed over.
func NewCellStats() *CellStats {
	s := &CellStats{work: make(chan cellJob, 4)}
	go func() {
		for j := range s.work {
			s.count(j.raw, j.q)
		}
	}()
	return s
}

// NewCellStatsSync counts in the encoder's own goroutine, every payload
// (for gathering a palette: tests/tmp/celltrain).
func NewCellStatsSync() *CellStats { return &CellStats{} }

// hand passes a raw block payload coded at quality q (0-99) over, copied;
// dropped when the counting is behind.
func (s *CellStats) hand(raw []byte, q int) {
	if q < 0 || q > 99 {
		return
	}
	if s.work == nil {
		s.count(raw, q)
		return
	}
	select {
	case s.work <- cellJob{append([]byte(nil), raw...), q}:
	default:
	}
}

// count adds the cells of a raw block payload coded at quality q.
func (s *CellStats) count(raw []byte, q int) {
	h, chans, err := splitPayload(raw, 0, true)
	if err != nil || raw[9]&(channelFlagLossless|channelFlagPalette) != 0 {
		return
	}
	quarters := h.macro == 8 && h.small == 4 // 8x8 masks written by 4x4 quarters
	type cell struct {
		side int
		m    uint64
	}
	var cells [2][]cell
	type group struct {
		side  int // 4, 8, 16
		key   [4]uint64
		whole bool
	}
	var groups [2][]group
	for c, ch := range chans {
		sizeR, typeR, patR := newBitReader(ch.st[0]), newBitReader(ch.st[1]), newBitReader(ch.st[2])
		gw := h.fullW / h.macro
		var lead []int8
		if h.merged {
			if lead, err = mergeLayout(&sizeR, gw, h.groups/max(1, gw), nil); err != nil {
				return
			}
		}
		bad := false
		// The 8x8 macroblocks' masks for the groups: -1 split or merged,
		// 0 solid, 1 two-tone (gm its mask).
		gw8, gh8 := 0, 0
		var gs []int8
		var gm []uint64
		if h.macro == 8 && h.small == 4 {
			gw8, gh8 = gw, h.groups/max(1, gw)
			gs, gm = make([]int8, gw8*gh8), make([]uint64, gw8*gh8)
		}
		var last uint64 // the mask one read last (0: none)
		one := func(side int) {
			last = 0
			t, err := typeR.readBit()
			if err != nil {
				bad = true
				return
			}
			if !t || bad {
				return
			}
			if side < 2 || side > 8 {
				bad = true
				return
			}
			k := min(c, 1)
			var m uint64
			for left := side * side; left > 0; {
				k := min(8, left)
				v, err := patR.readBits(uint8(k))
				if err != nil {
					bad = true
					return
				}
				m = m<<k | uint64(v)
				left -= k
			}
			if side == 8 && quarters {
				m = quartersRaster(m)
			}
			last = m
			cells[k] = append(cells[k], cell{side, m})
		}
		for g := 0; g < h.groups && !bad; g++ {
			if gs != nil {
				gs[g] = -1
			}
			if lead != nil && lead[g] != 0 {
				if lead[g] > 0 {
					one(h.macro) // a merged group: one solid value
				}
				continue
			}
			big, err := sizeR.readBit()
			if err != nil {
				return
			}
			if big && h.macro > h.small {
				one(h.macro)
				if gs != nil {
					gs[g], gm[g] = 0, last
					if last != 0 {
						gs[g] = 1
					}
				}
				continue
			}
			var key [4]uint64
			for i := 0; i < (h.macro/h.small)*(h.macro/h.small); i++ {
				one(h.small)
				if i < 4 {
					key[i] = last
				}
			}
			if h.macro == 2*h.small && h.small >= 2 {
				// A split macroblock: a group of its four small blocks.
				groups[min(c, 1)] = append(groups[min(c, 1)], group{h.macro, key, true})
			}
		}
		for i := (h.w4*h.h4 - h.fullW*h.fullH) / (h.small * h.small); i > 0 && !bad; i-- {
			one(h.small)
		}
		if bad {
			return
		}
		if gs != nil {
			k := min(c, 1)
			for y := 0; y+1 < gh8; y += 2 {
				for x := 0; x+1 < gw8; x += 2 {
					i := [4]int{y*gw8 + x, y*gw8 + x + 1, (y+1)*gw8 + x, (y+1)*gw8 + x + 1}
					var key [4]uint64
					whole := true
					for j, g := range i {
						if gs[g] < 0 {
							whole = false
						}
						key[j] = gm[g]
					}
					groups[k] = append(groups[k], group{16, key, whole})
				}
			}
		}
	}
	s.mu.Lock()
	defer s.mu.Unlock()
	for k := range groups {
		for _, g := range groups[k] {
			t := &s.grps[q][k][min(2, g.side/8)]
			t.all++
			if !g.whole {
				continue
			}
			t.whole++
			if t.n == nil {
				t.n = map[[4]uint64]uint32{}
			}
			c := t.n[g.key] + 1
			t.n[g.key] = c
			t.max = max(t.max, c)
		}
	}
	for k := range cells {
		for _, c := range cells[k] {
			s.tabs[q][k][cellSide(c.side)].add(c.m, 1)
		}
	}
}

// quartersRaster is an 8x8 mask written by its 4x4 quarters (top left, top
// right, bottom left, bottom right, each raster) in raster order.
func quartersRaster(m uint64) uint64 {
	var out uint64
	for q := range 4 {
		sub := m >> (48 - 16*q) & 0xffff
		for y := range 4 {
			for x := range 4 {
				if sub>>(15-4*y-x)&1 != 0 {
					yy, xx := (q>>1)*4+y, (q&1)*4+x
					out |= 1 << (63 - 8*yy - xx)
				}
			}
		}
	}
	return out
}

func cellSide(side int) int {
	for i, s := range cellSides {
		if s == side {
			return i
		}
	}
	return len(cellSides) - 1
}

var cellChannels = [2]string{"Y", "C"}

// WriteTo writes the tables as text: for each quality, channel and side
// counted a line "# q channel side cells distinct max", then "q channel
// side mask count" by count, most first (the mask in hex, side*side bits).
func (s *CellStats) WriteTo(w io.Writer) (int64, error) {
	s.mu.Lock()
	defer s.mu.Unlock()
	bw := bufio.NewWriter(w)
	for q := range s.tabs {
		for k := range s.tabs[q] {
			for i, side := range cellSides {
				t := &s.tabs[q][k][i]
				if t.total == 0 {
					continue
				}
				writeCells(bw, t, q, k, side)
			}
			for i, side := range [3]int{4, 8, 16} {
				if g := &s.grps[q][k][i]; g.all > 0 {
					writeGroups(bw, g, q, k, side)
				}
			}
		}
	}
	return 0, bw.Flush()
}

// writeCells writes one table (WriteTo).
func writeCells(bw *bufio.Writer, t *cellTable, q, k, side int) {
	fmt.Fprintf(bw, "# %d %s %d cells %d distinct %d max %d\n", q, cellChannels[k], side, t.total, len(t.n), t.max)
	ms := make([]uint64, 0, len(t.n))
	for m := range t.n {
		ms = append(ms, m)
	}
	sort.Slice(ms, func(a, b int) bool {
		if t.n[ms[a]] != t.n[ms[b]] {
			return t.n[ms[a]] > t.n[ms[b]]
		}
		return ms[a] < ms[b]
	})
	digits := (side*side + 3) / 4
	for _, m := range ms {
		fmt.Fprintf(bw, "%d %s %d %0*x %d\n", q, cellChannels[k], side, digits, m, t.n[m])
	}
}

// writeGroups writes one channel's groups of a side at q (WriteTo): a line
// "# G q channel side all whole distinct max", then "G q channel side m0
// m1 m2 m3 count" by count, most first (the masks in hex).
func writeGroups(bw *bufio.Writer, t *groupTable, q, k, side int) {
	fmt.Fprintf(bw, "# G %d %s %d all %d whole %d distinct %d max %d\n", q, cellChannels[k], side, t.all, t.whole, len(t.n), t.max)
	ks := make([][4]uint64, 0, len(t.n))
	for m := range t.n {
		ks = append(ks, m)
	}
	sort.Slice(ks, func(a, b int) bool {
		if t.n[ks[a]] != t.n[ks[b]] {
			return t.n[ks[a]] > t.n[ks[b]]
		}
		for i := range 4 {
			if ks[a][i] != ks[b][i] {
				return ks[a][i] < ks[b][i]
			}
		}
		return false
	})
	for _, m := range ks {
		fmt.Fprintf(bw, "G %d %s %d %x %x %x %x %d\n", q, cellChannels[k], side, m[0], m[1], m[2], m[3], t.n[m])
	}
}

// ReadFrom adds the tables written by WriteTo (the counting goes on from
// them).
func (s *CellStats) ReadFrom(r io.Reader) (int64, error) {
	s.mu.Lock()
	defer s.mu.Unlock()
	sc := bufio.NewScanner(r)
	for sc.Scan() {
		f := strings.Fields(sc.Text())
		if len(f) != 5 || f[0] == "#" {
			continue
		}
		k := 0
		if f[1] == cellChannels[1] {
			k = 1
		}
		q, err0 := strconv.Atoi(f[0])
		side, err1 := strconv.Atoi(f[2])
		m, err2 := strconv.ParseUint(f[3], 16, 64)
		n, err3 := strconv.ParseUint(f[4], 10, 32)
		if err0 != nil || err1 != nil || err2 != nil || err3 != nil || q < 0 || q > 99 {
			return 0, fmt.Errorf("cells: bad line %q", sc.Text())
		}
		s.tabs[q][k][cellSide(side)].add(m, uint32(n))
	}
	return 0, sc.Err()
}

// CellAt is a block of a block picture: corner, side and mask (raster, the
// first pixel the highest bit; 0 for a solid block).
type CellAt struct {
	X, Y, Side int
	Mask       uint64
}

// LumaCells lists the luma's blocks of a block picture (comp, as coded;
// not with the palette), solid ones with mask 0: for tests
// (tests/tmp/celltime, tests/tmp/palsim).
func LumaCells(comp []byte) ([]CellAt, error) {
	raw, err := decompressPayload(comp, nil, false)
	if err != nil {
		return nil, err
	}
	h, chans, err := splitPayload(raw, 0, true)
	if err != nil {
		return nil, err
	}
	if raw[9]&(channelFlagLossless|channelFlagPalette) != 0 || len(chans) == 0 {
		return nil, fmt.Errorf("cells: lossless or palette")
	}
	quarters := h.macro == 8 && h.small == 4
	ch := chans[0]
	sizeR, typeR, patR := newBitReader(ch.st[0]), newBitReader(ch.st[1]), newBitReader(ch.st[2])
	gw := h.fullW / h.macro
	var lead []int8
	if h.merged {
		if lead, err = mergeLayout(&sizeR, gw, h.groups/max(1, gw), nil); err != nil {
			return nil, err
		}
	}
	var out []CellAt
	one := func(x, y, side int) error {
		t, err := typeR.readBit()
		if err != nil {
			return err
		}
		if !t {
			out = append(out, CellAt{x, y, side, 0})
			return nil
		}
		var m uint64
		for left := side * side; left > 0; {
			k := min(8, left)
			v, err := patR.readBits(uint8(k))
			if err != nil {
				return err
			}
			m = m<<k | uint64(v)
			left -= k
		}
		if side == 8 && quarters {
			m = quartersRaster(m)
		}
		out = append(out, CellAt{x, y, side, m})
		return nil
	}
	for my := 0; my < h.fullH; my += h.macro {
		for mx := 0; mx < h.fullW; mx += h.macro {
			if lead != nil {
				if l := lead[(my/h.macro)*gw+mx/h.macro]; l != 0 {
					if l > 0 {
						if err := one(mx, my, int(l)*h.macro); err != nil {
							return nil, err
						}
					}
					continue
				}
			}
			big, err := sizeR.readBit()
			if err != nil {
				return nil, err
			}
			if big && h.macro > h.small {
				if err := one(mx, my, h.macro); err != nil {
					return nil, err
				}
				continue
			}
			for by := 0; by < h.macro; by += h.small {
				for bx := 0; bx < h.macro; bx += h.small {
					if err := one(mx+bx, my+by, h.small); err != nil {
						return nil, err
					}
				}
			}
		}
	}
	return out, nil
}
