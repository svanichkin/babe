package babe

// The blocks of a block picture with their masks (the chat mode,
// block_chat.go).

// CellAt is a block of a block picture: corner, side and mask (raster, the
// first pixel the highest bit; 0 for a solid block).
type CellAt struct {
	X, Y, Side int
	Mask       uint64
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
