// Package pyr is an experimental lossless video codec for YCbCr 4:4:4.
// A stream starts with an empty dictionary. Rules join two pixels, then
// two rules of equal level, alternately side by side and top to bottom.
package pyr

import "encoding/binary"

const (
	levels          = 6       // 2x1, 2x2, 4x2, 4x4, 8x4, 8x8
	firstID         = 1 << 24 // below: literal packed Y/Cb/Cr
	missing         = ^uint32(0)
	maxRules        = 4096
	maxPixels       = 4096 * 2160
	header          = 15  // PYR1, packet sequence u32, w/h u16, new rules u16, mode
	maxChangesBytes = 384 // bound the sparse probe on busy frames
)

const (
	modeBlocks byte = iota
	modeRaw
	modeSolid   // three bytes: Y, Cb, Cr
	modeChanges // relative to previous packet: (uvarint unchanged count, Y, Cb, Cr)*
	// modeTiles: relative to the previous picture, 8x8 tiles in raster
	// order: (uvarint unchanged tiles, kind)* with the rest unchanged; kind
	// 0 a tile coded as in modeBlocks, else a copy of the previous picture
	// shifted (copyIndex), exact.
	modeTiles
)

// copyReach bounds a copied tile's shift (pixels, each way).
const copyReach = 3

// copyIndex is a shift's kind byte (1..(2 copyReach+1)^2), copyShift its
// inverse.
func copyIndex(dx, dy int) byte {
	return byte(1 + (dx+copyReach)*(2*copyReach+1) + dy + copyReach)
}

func copyShift(k byte) (int, int, bool) {
	n := 2*copyReach + 1
	if k == 0 || int(k) > n*n {
		return 0, 0, false
	}
	i := int(k) - 1
	return i/n - copyReach, i%n - copyReach, true
}

var le = binary.LittleEndian

// Morton order makes every aligned join one contiguous range in a tile.
var order = func() (p [64]struct{ x, y int }) {
	for i := range p {
		p[i].x = i&1 | (i>>1)&2 | (i>>2)&4
		p[i].y = (i>>1)&1 | (i>>2)&2 | (i>>3)&4
	}
	return
}()

type rule struct {
	level int
	a, b  uint32
}

func key(a, b uint32) uint64 { return uint64(a)<<32 | uint64(b) }

func dimensions(w, h int) bool {
	return w > 0 && h > 0 && w <= 65535 && h <= 65535 && w <= maxPixels/h
}

func definitionSize(level int) int {
	if level == 1 {
		return 7
	} // level, two literal triples
	return 5 // level, two 16-bit dictionary indices
}

func putPixel(buf []byte, v uint32) []byte {
	return append(buf, byte(v>>16), byte(v>>8), byte(v))
}

func pixel(p []byte) uint32 { return uint32(p[0])<<16 | uint32(p[1])<<8 | uint32(p[2]) }

func putRule(buf []byte, r rule) []byte {
	buf = append(buf, byte(r.level))
	if r.level == 1 {
		return putPixel(putPixel(buf, r.a), r.b)
	}
	buf = le.AppendUint16(buf, uint16(r.a-firstID))
	return le.AppendUint16(buf, uint16(r.b-firstID))
}
