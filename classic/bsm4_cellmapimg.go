package classic

import (
	"image"
	"image/color"
	"image/png"
	"os"
)

// writeCellMapPNG (-cellmap=FILE, a look at the encoder's choice) draws the
// source at twice its size with each whole 8x8 cell framed in the colour
// of its kind (cellMap): flat grey, at most four values green, a plain
// ground (segEq) blue, photo-like red; the cells our cell colour coder
// takes tinted yellow, the tree's magenta (the strip of part cells along
// the right and bottom sides is left as it is).
func writeCellMapPNG(path string, src image.Image, m *cellMap, masks []uint64) error {
	const z, s, n = 2, bsm4HybridSide, bsm3Tile / bsm4HybridSide
	b := src.Bounds()
	w, h := b.Dx(), b.Dy()
	out := image.NewRGBA(image.Rect(0, 0, w*z, h*z))
	tilesX := (w + bsm3Tile - 1) / bsm3Tile
	ours := func(cx, cy int) bool {
		if masks == nil {
			return false
		}
		return masks[(cy/n)*tilesX+cx/n]>>(cy%n*n+cx%n)&1 != 0
	}
	for y := 0; y < h*z; y++ {
		for x := 0; x < w*z; x++ {
			c := color.RGBAModel.Convert(src.At(b.Min.X+x/z, b.Min.Y+y/z)).(color.RGBA)
			cx, cy := x/z/s, y/z/s
			switch {
			case cx >= m.cw || cy >= m.ch:
			case ours(cx, cy):
				// Ours: yellow.
				c.R, c.G, c.B = uint8((int(c.R)+255)/2), uint8((int(c.G)+220)/2), uint8(int(c.B)/2)
			default:
				// The tree's: magenta.
				c.R, c.G, c.B = uint8((int(c.R)+255)/2), uint8(int(c.G)/2), uint8((int(c.B)+255)/2)
			}
			c.A = 255
			out.SetRGBA(x, y, c)
		}
	}
	kinds := [...]color.RGBA{{150, 150, 150, 255}, {0, 190, 0, 255}, {0, 90, 255, 255}, {230, 0, 0, 255}}
	for cy := 0; cy < m.ch; cy++ {
		for cx := 0; cx < m.cw; cx++ {
			f := m.f[cy*m.cw+cx]
			k := 3
			switch {
			case f.nv == 1:
				k = 0
			case f.nv <= 4:
				k = 1
			case int(f.eq) >= segEq:
				k = 2
			}
			x0, y0, x1, y1 := cx*s*z, cy*s*z, (cx+1)*s*z-1, (cy+1)*s*z-1
			for x := x0; x <= x1; x++ {
				out.SetRGBA(x, y0, kinds[k])
				out.SetRGBA(x, y1, kinds[k])
			}
			for y := y0; y <= y1; y++ {
				out.SetRGBA(x0, y, kinds[k])
				out.SetRGBA(x1, y, kinds[k])
			}
		}
	}
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	if err := png.Encode(f, out); err != nil {
		f.Close()
		return err
	}
	return f.Close()
}
