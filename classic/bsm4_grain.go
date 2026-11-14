package classic

import "math"

// Grain synthesis (experimental). Large error-split leaves lose fine
// texture such as hair and skin pores. After each tile's tree the luma
// stream holds one amplitude: the spread of the source's fine detail (the
// source minus its 3x3 mean) over the tile's leaves of at least
// bsm4GrainMinArea pixels. The decoder adds deterministic noise of that
// amplitude, interpolated between tile centres, to those leaves.

var (
	bsm4Grain        = 0.0 // strength (0: off)
	bsm4GrainMinArea = 16
)

const bsm4GrainMax = 15

// grainDepth is the deepest depth whose leaves receive grain.
func grainDepth() int {
	d := 0
	for 4096>>(d+1) >= bsm4GrainMinArea {
		d++
	}
	return d
}

// codeGrain codes the tile's amplitude after its tree.
func (c *bsm3Coder) codeGrain(x, y int) error {
	ch := c.ch
	var a uint32
	if c.sc.e != nil {
		var sum, sq float64
		n := 0
		maxSize := uint8(grainDepth() + 1)
		for py := y; py < min(y+bsm3Tile, ch.h); py++ {
			for px := x; px < min(x+bsm3Tile, ch.w); px++ {
				i := py*ch.w + px
				if ch.size[i] > maxSize {
					continue
				}
				d := float64(c.src[i]) - float64(c.smooth[i])
				sum += d
				sq += d * d
				n++
			}
		}
		if n > 0 {
			m := sum / float64(n)
			a = uint32(min(bsm4GrainMax, int(math.Sqrt(max(0, sq/float64(n)-m*m))/2+0.5)))
		}
	}
	a = c.sc.uint(&c.m.grain, a)
	if a > bsm4GrainMax {
		return errCtxStream
	}
	tx, ty := x/bsm3Tile, y/bsm3Tile
	ch.grain[ty*((ch.w+bsm3Tile-1)/bsm3Tile)+tx] = uint8(a)
	return nil
}

// grainNoise is deterministic noise in about [-1, 1] at a pixel.
func grainNoise(x, y int) float64 {
	h := func(x, y int) float64 {
		v := uint32(x)*0x9E3779B1 ^ uint32(y)*0x85EBCA77
		v ^= v >> 15
		v *= 0x2C1B3C6D
		v ^= v >> 12
		return float64(v&0xffff)/32768 - 1
	}
	return (2*h(x, y) + h(x+1, y) + h(x, y+1)) / 4 * 1.6
}

// addGrain adds the decoded tiles' grain to the large leaves of ch.
func addGrain(ch *bsm3Channel) {
	tw, th := (ch.w+bsm3Tile-1)/bsm3Tile, (ch.h+bsm3Tile-1)/bsm3Tile
	amp := func(tx, ty int) float64 {
		tx, ty = max(0, min(tw-1, tx)), max(0, min(th-1, ty))
		return float64(ch.grain[ty*tw+tx]) * 2
	}
	maxSize := uint8(grainDepth() + 1)
	for y := 0; y < ch.h; y++ {
		fy := (float64(y)+0.5)/bsm3Tile - 0.5
		ty := int(math.Floor(fy))
		v := fy - float64(ty)
		for x := 0; x < ch.w; x++ {
			i := y*ch.w + x
			if ch.size[i] > maxSize {
				continue
			}
			fx := (float64(x)+0.5)/bsm3Tile - 0.5
			tx := int(math.Floor(fx))
			u := fx - float64(tx)
			a := (1-v)*((1-u)*amp(tx, ty)+u*amp(tx+1, ty)) + v*((1-u)*amp(tx, ty+1)+u*amp(tx+1, ty+1))
			if a == 0 {
				continue
			}
			p := float64(ch.rec[i]) + a*bsm4Grain*grainNoise(x, y)
			ch.rec[i] = byte(max(0, min(255, int(p+0.5))))
		}
	}
}
