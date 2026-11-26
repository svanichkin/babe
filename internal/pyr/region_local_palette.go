package pyr

import (
	"encoding/binary"
	"image"
)

// Each 16x16 neighbourhood names its sixteen most frequent global colour
// ranks with four bits. Only the address depends on position. Regions may
// cross a neighbourhood boundary and retain any supported size.
const atlasPageSide = 16

type atlasPage [16]uint16 // rank plus one, zero marks an unused entry

func (p *atlasPalette) buildPages(src pixels) {
	p.pageStride = (src.w + atlasPageSide - 1) / atlasPageSide
	size := p.pageStride * ((src.h + atlasPageSide - 1) / atlasPageSide)
	if cap(p.pages) < size {
		p.pages = make([]atlasPage, size)
	} else {
		p.pages = p.pages[:size]
		clear(p.pages)
	}
	var frequency [32769]uint16
	var seen [atlasPageSide * atlasPageSide]uint16
	for y := 0; y < src.h; y += atlasPageSide {
		for x := 0; x < src.w; x += atlasPageSide {
			n := 0
			for j := y; j < min(y+atlasPageSide, src.h); j++ {
				for i := x; i < min(x+atlasPageSide, src.w); i++ {
					key := uint16(1 + p.rank[atlasColor(src, j*src.stride+i)])
					if frequency[key] == 0 {
						seen[n] = key
						n++
					}
					frequency[key]++
				}
			}
			page := &p.pages[y/atlasPageSide*p.pageStride+x/atlasPageSide]
			// Stable ties follow first occurrence in raster order.
			for _, key := range seen[:n] {
				for i, v := range page {
					if frequency[key] > frequency[v] {
						copy(page[i+1:], page[i:])
						page[i] = key
						break
					}
				}
			}
			for _, key := range seen[:n] {
				frequency[key] = 0
			}
		}
	}
}
func (p *atlasPalette) page(pos image.Point) *atlasPage {
	return &p.pages[pos.Y/atlasPageSide*p.pageStride+pos.X/atlasPageSide]
}
func (p *atlasPage) id(rank int) int {
	for i, v := range p {
		if int(v) == rank+1 {
			return i
		}
		if v == 0 {
			break
		}
	}
	return -1
}

const (
	localTextureGlobalColor = 55 // source origin equals destination
	localLongShape          = 56 // eight local colours
	localFill               = 64
	localTextureHere        = 80
	localTextureMove        = 96
	localShape              = 112
	localAbsolute           = 128
)
const localChannelToken = 17

// Tokens 55..127 of the local format combine the operation and colour ID.
func readLocalToken(token uint64, b []byte, dst, src pixels, pal *atlasPalette, r image.Rectangle) ([]byte, error) {
	same := atlasToken(r.Min.X, r.Min.Y, r.Min.X, r.Min.Y, src.w)
	if token == localTextureGlobalColor {
		return readRelit(b, dst, src, pal, r, same, -1)
	}
	id := token & 15
	if token < localFill {
		id = token - localLongShape
	}
	rank := int(pal.page(r.Min)[id]) - 1
	if rank < 0 {
		return nil, errRegion
	}
	switch {
	case token < localFill:
		return readShape(b, dst, src, pal, r, true, rank)
	case token < localTextureHere:
		pos := pal.pos[pal.keys[rank]] - 1
		putSolid(view(dst, r), [3]byte{src.p[0][pos], src.p[1][pos], src.p[2][pos]})
		return b, nil
	case token < localTextureMove:
		return readRelit(b, dst, src, pal, r, same, rank)
	case token < localShape:
		return readRelit(b, dst, src, pal, r, 0, rank)
	default:
		return readShape(b, dst, src, pal, r, false, rank)
	}
}
func (p *atlasPalette) readRank(b []byte, rank int) ([]byte, int, bool) {
	if rank >= 0 {
		return b, rank, true
	}
	value, n := binary.Uvarint(b)
	if n <= 0 || value >= uint64(len(p.keys)) {
		return nil, 0, false
	}
	return b[n:], int(value), true
}
