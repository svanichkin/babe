package classic

// The map of cell features: one pass over the luma plane gives each whole
// 8x8 cell its count of values, its equal neighbours and its range; the
// screen detector (screen), the tile rule (tiles), the segmentation
// (Encoder.Segment) and -cellmap all read it.

// cellFeat is one 8x8 luma cell's features.
type cellFeat struct {
	nv  uint8 // distinct values: 1 to 4, 5 for more
	eq  uint8 // pairs of neighbours (left, top, within the cell) of equal value, of 112
	rng uint8 // the range, max - min
}

// screenLike reports whether a cell of more than one value looks like a
// screen: at most four values or a plain ground (segEq).
func (f cellFeat) screenLike() bool {
	return f.nv <= 4 || int(f.eq) >= segEq
}

// segTilePhoto: a tile with at least this share of photo-like cells (more
// than four values, no plain ground) stays with the tree whatever its flat
// and few cells. A page with photos from a JPEG passes the tile rule in its
// photos (smooth parts of few values or equal neighbours): at q20 30 KB
// where the tree takes them in 15 at the same 30.5 dB. Text in a JPEG has
// at most 52% such cells a tile, photos up to 89%. GB82-SC BD-rate -1.5%,
// the mixed pictures -7.1% (0.7: -1.0%, -6.6%; 0.5 loses text tiles).
const segTilePhoto = 0.6

// cellMap is the features of the whole cells of a w x h luma plane.
type cellMap struct {
	cw, ch int
	f      []cellFeat
	key    *byte // the plane it was made of (Encoder.cells)
	w, h   int
}

// newCellMap makes the map of the w x h luma plane y.
func newCellMap(y []byte, w, h int, parallel bool) *cellMap {
	const s = bsm4HybridSide
	m := &cellMap{cw: w / s, ch: h / s, w: w, h: h}
	m.f = make([]cellFeat, m.cw*m.ch)
	if len(y) > 0 {
		m.key = &y[0]
	}
	runParallel(m.ch, parallel, func(r int) {
		for cx := 0; cx < m.cw; cx++ {
			var vals [4]byte
			n, eq := 0, 0
			lo, hi := byte(255), byte(0)
			for py := 0; py < s; py++ {
				o := (r*s+py)*w + cx*s
				row := y[o : o+s]
				for px, v := range row {
					if n < 5 {
						k := 0
						for k < n && vals[k] != v {
							k++
						}
						if k == n {
							if n == 4 {
								n = 5
							} else {
								vals[n] = v
								n++
							}
						}
					}
					lo, hi = min(lo, v), max(hi, v)
					if px > 0 && row[px-1] == v {
						eq++
					}
					if py > 0 && y[o-w+px] == v {
						eq++
					}
				}
			}
			m.f[r*m.cw+cx] = cellFeat{nv: uint8(n), eq: uint8(eq), rng: hi - lo}
		}
	})
	return m
}

// cells is the map of the luma plane y, made once per plane.
func (e *Encoder) cells(y []byte, w, h int) *cellMap {
	if m := e.cellMap; m != nil && len(y) > 0 && m.key == &y[0] && m.w == w && m.h == h {
		return m
	}
	e.cellMap = newCellMap(y, w, h, e.Parallel)
	return e.cellMap
}

// screen reports whether the plane is screen content (the rule in
// bsm4_blend.go), cells of a plain ground (segEq) counted with those of few
// values: text in a JPEG, whose noise gives the letters' cells more values.
func (m *cellMap) screen() bool {
	if m.ch == 0 || m.cw == 0 {
		return false
	}
	nf, nw := 0, 0
	for _, f := range m.f {
		switch {
		case f.nv == 1:
			nf++
		case f.screenLike():
			// Few values, or a plain ground (text in a JPEG: its noise
			// gives the letters' cells more values).
			nw++
		}
	}
	cells := len(m.f)
	return float64(nf) >= screenFlat*float64(cells) && float64(nw) >= screenFew*float64(max(1, cells-nf))
}

// tiles marks the whole cells of the 64x64 tiles that look like a screen
// (the rule of screen within the tile: flat cells at least flat of all,
// cells of at most four values or of a plain ground at least few of the
// rest); the other tiles (photo-like) stay with the tree.
func (m *cellMap) tiles(flat, few float64) []uint64 {
	const n = bsm3Tile / bsm4HybridSide
	tilesX, tilesY := (m.w+bsm3Tile-1)/bsm3Tile, (m.h+bsm3Tile-1)/bsm3Tile
	masks := make([]uint64, tilesX*tilesY)
	for t := range masks {
		tx, ty := t%tilesX, t/tilesX
		var bits uint64
		nf, nw, nc, np := 0, 0, 0, 0
		for j := 0; j < n; j++ {
			cy := ty*n + j
			if cy >= m.ch {
				break
			}
			for i := 0; i < n; i++ {
				cx := tx*n + i
				if cx >= m.cw {
					break
				}
				bits |= 1 << (j*n + i)
				nc++
				switch f := m.f[cy*m.cw+cx]; {
				case f.nv == 1:
					nf++
				case f.screenLike():
					nw++
				default:
					np++
				}
			}
		}
		if nc > 0 && (float64(nf) >= flat*float64(nc) || float64(nw) >= few*float64(max(1, nc-nf))) && float64(np) < segTilePhoto*float64(nc) {
			masks[t] = bits
		}
	}
	return masks
}

// Segmentation (Encoder.Segment, -segment, experimental): instead of whole
// 64x64 tiles, blocks from 256 down to segMinSide are labelled our coder's,
// the tree's or unclear by their cells; unclear blocks split in four. A
// cell is screen-like when it holds at most four values or at least
// segEq of its neighbour pairs are equal (antialiased text on a plain
// ground); else photo-like.
const (
	segPhoto   = 0.125  // at most this share of photo-like cells: our coder's
	segScreen  = 0.0625 // at most this share of screen-like cells: the tree's
	segEq      = 64     // equal pairs (of 112) that make a cell of many values screen-like
	segMinSide = 16     // the smallest block, pixels
)

// segment labels the cells: the masks of our coder's, per 64x64 tile.
func (m *cellMap) segment() []uint64 {
	const n = bsm3Tile / bsm4HybridSide
	tilesX, tilesY := (m.w+bsm3Tile-1)/bsm3Tile, (m.h+bsm3Tile-1)/bsm3Tile
	masks := make([]uint64, tilesX*tilesY)
	// Prefix sums of the screen-like cells.
	pw := m.cw + 1
	ps := make([]int32, pw*(m.ch+1))
	for cy := 0; cy < m.ch; cy++ {
		var run int32
		for cx := 0; cx < m.cw; cx++ {
			f := m.f[cy*m.cw+cx]
			if f.nv == 1 || f.screenLike() {
				run++
			}
			ps[(cy+1)*pw+cx+1] = ps[cy*pw+cx+1] + run
		}
	}
	mark := func(x0, y0, x1, y1 int) {
		for cy := y0; cy < y1; cy++ {
			for cx := x0; cx < x1; cx++ {
				masks[(cy/n)*tilesX+cx/n] |= 1 << (cy%n*n + cx%n)
			}
		}
	}
	minCells := max(1, segMinSide/bsm4HybridSide)
	var label func(x0, y0, side int)
	label = func(x0, y0, side int) {
		x1, y1 := min(m.cw, x0+side), min(m.ch, y0+side)
		if x0 >= x1 || y0 >= y1 {
			return
		}
		cells := (x1 - x0) * (y1 - y0)
		s := int(ps[y1*pw+x1] - ps[y0*pw+x1] - ps[y1*pw+x0] + ps[y0*pw+x0])
		switch {
		case float64(cells-s) <= segPhoto*float64(cells):
			mark(x0, y0, x1, y1)
		case float64(s) <= segScreen*float64(cells):
		case side > minCells:
			h := side / 2
			label(x0, y0, h)
			label(x0+h, y0, h)
			label(x0, y0+h, h)
			label(x0+h, y0+h, h)
		case 2*s >= cells:
			mark(x0, y0, x1, y1)
		}
	}
	const top = 256 / bsm4HybridSide
	for y0 := 0; y0 < m.ch; y0 += top {
		for x0 := 0; x0 < m.cw; x0 += top {
			label(x0, y0, top)
		}
	}
	return masks
}
