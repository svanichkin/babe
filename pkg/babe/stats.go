package babe

import (
	"fmt"
	"sort"
	"strings"
)

// File statistics (-stats, temporary): the sections of a BSM4 file and,
// within the context-coded streams, each kind of symbol's share (the sum of
// its bits' -log2 p as coded). Statistics need sequential encoding.

const (
	statOther = iota
	statSplit
	statLuma
	statChroma
	statTexture
	statCurveGeo
	statCurveCol
	statGlyphMask
	statCells
	statGlyphVal
	statTexHead
	statTexMask
	statCCRun
	statCCRef
	statCCCand
	statCCCache
	statCCLit
	statCopy
	statCopyMV
	statCopyOff
	statCopyUse
	statPtsShift
	statPtsKeep
	statPtsIdx
	statPtsView
	statPtsCarve
	statChatSame
	statChatNear
	statChatPal
	statChatY
	statChatC
	statKinds
)

var statNames = [statKinds]string{
	"tree: other (tile, grain, settings)",
	"tree: splits (flags, directions)",
	"tree: luma values",
	"tree: chroma values",
	"tree: textured leaves: flags",
	"curves: geometry",
	"curves: colours",
	"glyphs: masks (context-coded)",
	"glyphs: cell map",
	"glyphs: first values (predicted)",
	"tree: textures: cell size, contrast",
	"tree: textures: masks",
	"cell colours: runs",
	"cell colours: backward references",
	"cell colours: neighbour and recent colours",
	"cell colours: cache",
	"cell colours: pixels coded outright",
	"video: copy flags",
	"video: the tiles' lists of shifts",
	"video: copies' luma offsets",
	"video: copies' choice of shift",
	"pts: shifts",
	"pts: kept / a view / new flags",
	"pts: views' indices",
	"pts: new views (JPEG)",
	"pts: joined points' 8x8s dropped",
	"chat colours: as the one before",
	"chat colours: as above or left",
	"chat colours: the palette (flag, index)",
	"chat colours: Y differences",
	"chat colours: Cb, Cr differences",
}

var (
	statsOn   bool
	statsCat  int
	statsBits [statKinds]float64
	statsSec  = map[string]int{}
)

// SetStats turns the statistics on (clearing them) or off (keeping them).
func SetStats(on bool) {
	if on {
		statsBits = [statKinds]float64{}
		statsSec = map[string]int{}
		statsParts = map[string]int{}
	}
	statsOn = on
}

// StatBits is each kind of symbol's bits so far (by its name).
func StatBits() map[string]float64 {
	m := map[string]float64{}
	for k, v := range statsBits {
		m[statNames[k]] = v
	}
	return m
}

// statKind sets the kind the symbols coded next count as (statistics on).
func statKind(k int) {
	if statsOn {
		statsCat = k
	}
}

// statsParts are the glyph layer's parts (inside its section).
var statsParts = map[string]int{}

func statPart(name string, n int) {
	if statsOn {
		statsParts[name] += n
	}
}

func statSection(name string, n int) {
	if statsOn {
		statsSec[name] += n
	}
}

// Stats is the report of the last encoding.
func Stats() string {
	var b strings.Builder
	total := 0
	var names []string
	for k, v := range statsSec {
		names = append(names, k)
		total += v
	}
	sort.Strings(names)
	fmt.Fprintf(&b, "sections (exact):\n")
	for _, k := range names {
		fmt.Fprintf(&b, "  %-34s %8d B  %5.1f%%\n", k, statsSec[k], 100*float64(statsSec[k])/float64(max(total, 1)))
	}
	fmt.Fprintf(&b, "  %-34s %8d B\n", "total", total)
	if len(statsParts) > 0 {
		fmt.Fprintf(&b, "glyph layer parts (exact, after packing; the rest is lengths and flags):\n")
		var parts []string
		for k := range statsParts {
			parts = append(parts, k)
		}
		sort.Strings(parts)
		for _, k := range parts {
			fmt.Fprintf(&b, "  %-34s %8d B  %5.1f%%\n", k, statsParts[k], 100*float64(statsParts[k])/float64(max(total, 1)))
		}
	}
	fmt.Fprintf(&b, "inside the context-coded streams (estimated from the coded bits):\n")
	for k := 0; k < statKinds; k++ {
		if statsBits[k] > 0 {
			fmt.Fprintf(&b, "  %-34s %8.0f B  %5.1f%%\n", statNames[k], statsBits[k]/8, 100*statsBits[k]/8/float64(max(total, 1)))
		}
	}
	return b.String()
}
