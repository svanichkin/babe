package babe

import (
	"image"
	"image/color"
	"math"
)

// Block map colours (-blockmap): what codes each part of the image.
var (
	bmLeaf   = color.RGBA{0, 110, 255, 255}   // the tree's smooth leaf
	bmBTC    = color.RGBA{255, 140, 0, 255}   // the tree's textured leaf (two tones)
	bmCC     = color.RGBA{0, 190, 0, 255}     // our cell colour coder's cell
	bmGlyph  = color.RGBA{220, 0, 220, 255}   // a block glyph cell (the hybrid layer)
	bmGlyphB = color.RGBA{255, 170, 255, 255} // a block inside a block cell: of one tone
	bmGlyphT = color.RGBA{150, 0, 255, 255}   // a block inside a block cell: of two tones
	bmBorder = color.RGBA{0, 120, 0, 255}     // our coder's part cells along the border
	bmCurve  = color.RGBA{255, 0, 0, 255}     // an edge curve's path
	bmCopy   = color.RGBA{150, 150, 150, 255} // video: a block copied from the frame before
	bmCopyMV = color.RGBA{0, 220, 220, 255}   // ... moved (or its luma offset)
)

// blockMap draws the decoded image pix enlarged (four times, less for
// large images: at most about 6000 pixels a side, at least twice) with every
// coded block of the luma framed in the colour of its coder: the tree's
// leaves (smooth or textured, each its own size) and the 8x8 cells of the
// hybrid layer (our cell colour coder's or block glyphs, these with their
// blocks inside: light for one tone, violet for two); the edge curves
// drawn over them in red.
func (d *Decoder) blockMap(pix []byte, stride, w, h int) *image.RGBA {
	const s, n = bspHybridSide, bspTile / bspHybridSide
	z := max(2, min(4, 6000/max(w, h, 1)))
	out := image.NewRGBA(image.Rect(0, 0, w*z, h*z))
	for y := 0; y < h*z; y++ {
		for x := 0; x < w*z; x++ {
			p := pix[(y/z)*stride+(x/z)*4:]
			o := y*out.Stride + x*4
			out.Pix[o], out.Pix[o+1], out.Pix[o+2], out.Pix[o+3] = p[0], p[1], p[2], 255
		}
	}
	frame := func(x, y, bw, bh int, c color.RGBA) {
		x0, y0 := x*z, y*z
		x1, y1 := min(w, x+bw)*z-1, min(h, y+bh)*z-1
		for xx := x0; xx <= x1; xx++ {
			out.SetRGBA(xx, y0, c)
			out.SetRGBA(xx, y1, c)
		}
		for yy := y0; yy <= y1; yy++ {
			out.SetRGBA(x0, yy, c)
			out.SetRGBA(x1, yy, c)
		}
	}
	l := d.bspChans[0]
	if l == nil {
		return out
	}
	if l.ref != nil && len(l.copied) >= w*h && len(l.copyID) >= w*h {
		// Video: the blocks copied from the frame before, grey (moved:
		// cyan), each the extent of its copy's pixels.
		type ext struct{ x0, y0, x1, y1 int }
		boxes := map[uint32]*ext{}
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				i := y*w + x
				if l.copied[i] == 0 || l.copyID[i] == 0 {
					continue
				}
				id := l.copyID[i]
				if b := boxes[id]; b == nil {
					boxes[id] = &ext{x, y, x, y}
				} else {
					b.x0, b.y0, b.x1, b.y1 = min(b.x0, x), min(b.y0, y), max(b.x1, x), max(b.y1, y)
				}
			}
		}
		for id, b := range boxes {
			c := bmCopy
			if mv := l.sourceMV[id-1]; mv[0] != 0 || mv[1] != 0 || mv[2] != 0 {
				c = bmCopyMV
			}
			frame(b.x0, b.y0, b.x1-b.x0+1, b.y1-b.y0+1, c)
		}
	}
	tilesX := (w + bspTile - 1) / bspTile
	isCell := func(x, y int) bool {
		if l.cells == nil || x%s != 0 || y%s != 0 {
			return false
		}
		t := (y/bspTile)*tilesX + x/bspTile
		return t < len(l.cells) && l.cells[t]>>((y%bspTile/s)*n+x%bspTile/s)&1 != 0
	}
	for _, b := range l.blocks {
		x, y, bw, bh := int(b.x), int(b.y), int(b.w), int(b.h)
		switch {
		case bw == s && bh == s && b.btc && isCell(x, y):
			// A hybrid cell: drawn below.
		case b.btc:
			frame(x, y, bw, bh, bmBTC)
		default:
			frame(x, y, bw, bh, bmLeaf)
		}
	}
	// Inside the block cells their blocks (the macroblocks, or the small
	// blocks of a split one): decoded again from the layer, not kept by an
	// ordinary decode.
	if l.cells != nil && !l.ccCells && l.hybData != nil && l.hybPlanes > 0 {
		recs := make([][]byte, l.hybPlanes)
		for k := range recs {
			recs[k] = make([]byte, w*h)
		}
		var blocks []hybBlock
		if _, err := decodeHybridLayerRGB(l.hybData, recs, w, h, false, nil, &blocks); err == nil {
			for _, b := range blocks {
				c := bmGlyphB
				if b.two {
					c = bmGlyphT
				}
				frame(int(b.x), int(b.y), int(b.s), int(b.s), c)
			}
		}
	}
	for t, m := range l.cells {
		for ; m != 0; m &= m - 1 {
			c := 0
			for m>>c&1 == 0 {
				c++
			}
			x, y := (t%tilesX)*bspTile+(c%n)*s, (t/tilesX)*bspTile+(c/n)*s
			if l.ccCells {
				frame(x, y, s, s, bmCC)
			} else {
				frame(x, y, s, s, bmGlyph)
			}
		}
	}
	if l.ccCells && l.ccBorder {
		wx, wy := w/s*s, h/s*s
		for y := 0; y < h; y += s {
			for x := 0; x < w; x += s {
				if x >= wx || y >= wy {
					frame(x, y, s, s, bmBorder)
				}
			}
		}
	}
	// The edge curves over everything, red, two pixels wide.
	dot := func(x, y int) {
		for dy := 0; dy < 2; dy++ {
			for dx := 0; dx < 2; dx++ {
				if xx, yy := x+dx, y+dy; xx >= 0 && yy >= 0 && xx < w*z && yy < h*z {
					out.SetRGBA(xx, yy, bmCurve)
				}
			}
		}
	}
	for _, path := range d.curvePaths {
		for i := 0; i+1 < len(path); i++ {
			a, b := path[i], path[i+1]
			n := int(max(math.Abs(b[0]-a[0]), math.Abs(b[1]-a[1]))*float64(z)) + 1
			for k := 0; k <= n; k++ {
				t := float64(k) / float64(n)
				dot(int((a[0]+(b[0]-a[0])*t)*float64(z)), int((a[1]+(b[1]-a[1])*t)*float64(z)))
			}
		}
	}
	return out
}
