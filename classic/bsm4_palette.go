package classic

import "runtime"

// Level palettes (BSM4 flag bit 7, experimental). Error-split channels with
// a coarse step place their levels where the image's values are: each level
// k sits at k·step plus an offset of o·step/16, o in [-8, 7], fitted by
// k-means on the channel's histogram. The offsets follow the header, 4 bits
// each, per palette channel padded to whole bytes.

var (
	bsm4Palette        = true
	bsm4PaletteMinStep = 16 // smaller steps keep the uniform levels
)

func paletteLevels(step int) int { return (255+step-1)/step + 1 }

func paletteBytes(step int) int { return (paletteLevels(step) + 1) / 2 }

// paletteChans reports which of channels 0-2 carry a palette, given the
// header's flags and level steps.
func paletteChans(magic string, flags byte, steps [3]int) (use [3]bool) {
	if flags&128 == 0 {
		return
	}
	for k := 0; k < 3; k++ {
		if k > 0 && flags&1 == 0 {
			continue
		}
		use[k] = bsmKind(magic, flags, k) == bsm4Split && steps[k] >= bsm4PaletteMinStep
	}
	return
}

// newPaletteMap places the levels of step at the given offsets.
func newPaletteMap(step int, off []int8) levelMap {
	m := newLevelMap(step)
	prev := -1
	for k := 0; k <= m.kmax; k++ {
		v := max(prev+1, min(255, k*step+int(off[k])*step/16))
		m.lvl[k] = byte(min(255, v))
		prev = int(m.lvl[k])
	}
	k := 0
	for v := 0; v < 256; v++ {
		for k < m.kmax && int(m.lvl[k+1]) <= v {
			k++
		}
		m.idx[v] = byte(k)
		n := k
		if k < m.kmax && int(m.lvl[k+1])-v < v-int(m.lvl[k]) {
			n = k + 1
		}
		m.near[v] = byte(n)
	}
	return m
}

// fitPalette fits the offsets of the levels of step to plane.
func fitPalette(plane []byte, step int) []int8 {
	return fitPalettePar(plane, step, false)
}

// fitPalettePar is fitPalette, counting the histogram in parallel bands.
func fitPalettePar(plane []byte, step int, parallel bool) []int8 {
	bands := 1
	if parallel {
		bands = min(runtime.NumCPU(), len(plane)>>16)
	}
	if bands < 1 {
		bands = 1
	}
	parts := make([][256]int64, bands)
	runParallel(bands, bands > 1, func(b int) {
		parts[b] = histogram(plane[b*len(plane)/bands : (b+1)*len(plane)/bands])
	})
	hist := parts[0]
	for _, p := range parts[1:] {
		for v := range hist {
			hist[v] += p[v]
		}
	}
	return fitPaletteHist(&hist, step)
}

// histogram counts the values of p, in four interleaved tables so that
// repeated values do not wait for each other's increments.
func histogram(p []byte) (h [256]int64) {
	var t [4][256]uint32
	i := 0
	for ; i+4 <= len(p); i += 4 {
		t[0][p[i]]++
		t[1][p[i+1]]++
		t[2][p[i+2]]++
		t[3][p[i+3]]++
	}
	for ; i < len(p); i++ {
		t[0][p[i]]++
	}
	for v := range h {
		h[v] = int64(t[0][v]) + int64(t[1][v]) + int64(t[2][v]) + int64(t[3][v])
	}
	return h
}

// fitPaletteHist fits the offsets of the levels of step to a histogram.
func fitPaletteHist(hist *[256]int64, step int) []int8 {
	n := paletteLevels(step)
	off := make([]int8, n)
	for it := 0; it < 12; it++ {
		m := newPaletteMap(step, off)
		var sum, cnt [256]int64
		for v := 0; v < 256; v++ {
			k := m.near[v]
			sum[k] += hist[v] * int64(v)
			cnt[k] += hist[v]
		}
		for k := 0; k < n; k++ {
			if cnt[k] == 0 {
				continue
			}
			c := float64(sum[k]) / float64(cnt[k])
			o := (c - float64(k*step)) * 16 / float64(step)
			off[k] = int8(max(-8, min(7, int(o+0.5+8)-8)))
		}
	}
	return off
}

func packPalette(off []int8) []byte {
	out := make([]byte, (len(off)+1)/2)
	for i, o := range off {
		out[i/2] |= byte(o+8) << (4 * (i % 2))
	}
	return out
}

func unpackPalette(b []byte, n int) []int8 {
	off := make([]int8, n)
	for i := range off {
		off[i] = int8(b[i/2]>>(4*(i%2))&15) - 8
	}
	return off
}
