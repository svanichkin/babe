package pyr

import (
	"encoding/binary"
	"image"
)

// Keep origins, not pointers. Evicted variants release their sample immediately.
type fragmentOrigin struct {
	id   uint64
	x, y uint16
}
type fragmentIndex [32768][4]fragmentOrigin

func (c *variantCache) indexFragments(v *regionVariant) {
	p := v.px
	if min(p.w, p.h) < 4 || p.w*p.h <= 16 {
		return
	}
	if c.fragments == nil {
		c.fragments = new(fragmentIndex)
	}
	for y := 0; y <= p.h-4; y += max(2, p.h/8) {
		for x := 0; x <= p.w-4; x += max(2, p.w/8) {
			b := &c.fragments[textureBucket(p, x, y, 4)%32768]
			b[3], b[2], b[1], b[0] = b[2], b[1], b[0], fragmentOrigin{v.id, uint16(x), uint16(y)}
		}
	}
}

func (e *RegionEncoder) fragment(r image.Rectangle, t int) regionEdit {
	c := &e.variants
	if c.fragments == nil || min(r.Dx(), r.Dy()) < 4 {
		return regionEdit{}
	}
	p := view(e.source, r)
	for _, a := range [...]image.Point{{}, image.Pt((p.w-4)/2, (p.h-4)/2), image.Pt(p.w-4, p.h-4)} {
		for _, o := range c.fragments[textureBucket(p, a.X, a.Y, 4)%32768] {
			v := c.byID[o.id]
			if v == nil || !v.confirmed {
				continue
			}
			x, y := int(o.x)-a.X, int(o.y)-a.Y
			if !atlasMatch(p, v.px, x, y, t) {
				continue
			}
			data := binary.AppendUvarint(command(cropVariant, r, e.bounds.Dx()), v.id)
			data = binary.AppendUvarint(data, uint64(y*v.px.w+x))
			return regionEdit{r, data, v.px.at(x, y, p.w, p.h), v.id}
		}
	}
	return regionEdit{}
}
