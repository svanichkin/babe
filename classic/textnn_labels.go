package classic

import (
	"image"
)

// Per-cell costs of our cell colour coder and of the tree, for labelling
// the text network's training cells (cmd/labeltextmap); not used in coding.

var (
	labelCellBits []float64
	labelCurCell  = -1
	labelForce    int
)

// TextNNCosts is the per 8x8 cell (cw x ch, the grid of (w+7)/8) RGB squared
// error and bits of one coder at one quality, and the image totals.
type TextNNCosts struct {
	SSE, Bits      []float64
	TotSSE, TotBit float64
	CW, CH         int
}

func labelEncoder() *Encoder {
	e := NewEncoder()
	e.SparseCorners, e.LargeGradients, e.CornerMinSize = true, true, 5
	e.GlyphDownscaleAuto, e.PatternLines = true, true
	e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
	e.Fast, e.BTCLeaves, e.BTCFine = true, true, true
	e.Blend = true
	e.Parallel = false
	return e
}

// TextNNCellCosts encodes img at quality q all by our coder (ours) or all by
// the tree, decodes without grain and attributes the error and the bits to
// the cells: ours from the coded symbols' -log2 p by the cell of the pixel
// coded, the tree's bits spread evenly over its luma leaves and each
// leaf's over its cells by area.
func TextNNCellCosts(img image.Image, q int, ours bool) (TextNNCosts, error) {
	b := img.Bounds()
	w, h := b.Dx(), b.Dy()
	cw, ch := (w+7)/8, (h+7)/8
	var c TextNNCosts
	c.CW, c.CH = cw, ch
	c.SSE, c.Bits = make([]float64, cw*ch), make([]float64, cw*ch)
	e := labelEncoder()
	labelForce = 2
	if ours {
		labelForce = 1
		labelCellBits = make([]float64, cw*ch)
		SetStats(true)
	}
	data, err := e.Encode(img, q, false)
	labelForce = 0
	cellBits := labelCellBits
	labelCellBits = nil
	if ours {
		SetStats(false)
	}
	if err != nil {
		return c, err
	}
	d := NewDecoder()
	d.Smooth, d.NoGrain, d.Parallel = true, true, false
	out, err := d.Decode(data, false)
	if err != nil {
		return c, err
	}
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			r0, g0, b0, _ := img.At(b.Min.X+x, b.Min.Y+y).RGBA()
			o := y*out.Stride + x*4
			dr, dg, db := float64(r0>>8)-float64(out.Pix[o]), float64(g0>>8)-float64(out.Pix[o+1]), float64(b0>>8)-float64(out.Pix[o+2])
			v := dr*dr + dg*dg + db*db
			c.SSE[(y/8)*cw+x/8] += v
			c.TotSSE += v
		}
	}
	c.TotBit = float64(len(data)) * 8
	if ours {
		sum := 0.0
		for _, v := range cellBits {
			sum += v
		}
		// The rest (headers, the cell map, the tree) evenly.
		rest := max(0, c.TotBit-sum) / float64(len(cellBits))
		for i, v := range cellBits {
			c.Bits[i] = v + rest
		}
		return c, nil
	}
	l := d.bsm3[0]
	if l == nil || len(l.blocks) == 0 {
		for i := range c.Bits {
			c.Bits[i] = c.TotBit / float64(len(c.Bits))
		}
		return c, nil
	}
	per := c.TotBit / float64(len(l.blocks))
	for _, bl := range l.blocks {
		x0, y0, bw, bh := int(bl.x), int(bl.y), int(bl.w), int(bl.h)
		area := float64(bw * bh)
		for yy := y0 >> 3; yy <= (y0+bh-1)>>3 && yy < ch; yy++ {
			for xx := x0 >> 3; xx <= (x0+bw-1)>>3 && xx < cw; xx++ {
				ox := min(x0+bw, xx*8+8) - max(x0, xx*8)
				oy := min(y0+bh, yy*8+8) - max(y0, yy*8)
				if ox > 0 && oy > 0 {
					c.Bits[yy*cw+xx] += per * float64(ox*oy) / area
				}
			}
		}
	}
	return c, nil
}
