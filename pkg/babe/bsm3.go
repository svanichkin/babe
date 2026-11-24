package babe

import (
	"encoding/binary"
	"fmt"
	"hash/crc32"
	"image"
	"sync"
)

// BSM3 stores a lossy split image as one adaptive quadtree per channel.
// The image is cut into 64x64 tiles; each node of 64, 32, 16, 8, 4, 2 or 1
// pixels is either split into four or is a leaf:
//
//	flat      one level                          (single pixels only)
//	mask      two levels and a side x side mask  (2 and larger; masks smaller
//	          than the leaf are enlarged bilinearly, softening the boundary)
//	line      two levels split by a straight line between two perimeter
//	          points, rendered with 4x4-sample coverage (4 and larger)
//	smooth    drawn from the mesh vertices on its border (2 and larger):
//	          every leaf without a mask or line. The encoder takes each
//	          lattice point's value from the source pixels around it
//	          (bsm3MeshVertex). A band codes a vertex once, when a leaf first
//	          needs it as a corner; a drawn leaf also defines every lattice
//	          point along its edges, so later neighbours, smaller ones too,
//	          continue its edges exactly and without bits. The leaf is a Coons
//	          patch whose edges run piecewise linearly through the vertices
//	          already defined on them, so it also follows earlier, smaller
//	          neighbours. Smooth leaves therefore join without seams.
//
// The encoder chooses the tree and the leaves by squared error plus lambda
// times an estimate of their bits, so quality is set by lambda and the level
// steps alone: low qualities keep large leaves, high qualities split down
// to 2x2 and single pixels where detail needs them. Nodes that extend past
// the image are always split and not coded; nodes wholly outside are skipped.
//
// Layout (big-endian):
//
//	0  "BSM3"
//	4  width (4), 8 height (4)
//	12 flags (1): bit 0 chroma channels stored; bit 1 (BSM4 only): luma
//	   uses glyph leaves only, flat, mask or line, without smooth leaves;
//	   bit 2 (BSM4 only): luma is two layers, see below; bit 3 (BSM4
//	   only): luma is an error-split binary tree (bsm4_split.go). At most one
//	   of bits 1-3 is set. Bit 4 (BSM4 only, experimental): Cb and Cr are
//	   error-split trees too.
//	13 level steps Y, Cb, Cr (3), 16 gradient steps Y, Cb, Cr (3)
//	19 bands (1)
//	20 CRC32 of bytes 4-19 and of every byte after this field (4)
//	24 one 4-byte length per stream, then the streams: per channel, per band.
//	   With a single band there is one stream and no length: every channel
//	   (layer) is coded in turn into it, each with its own models.
//
// Bands are horizontal runs of tile rows with independent models, so
// channels and bands are coded in parallel. Context above a band's first
// row is unavailable.
//
// BSM4 uses the same layout and tree. Its chroma channels are pure
// gradients: every leaf is smooth, drawn from the shared vertex mesh, from 64
// down to 2 pixels, so colour has no masks, lines or seams. Luma is coded as
// in BSM3. The decoder aligns chroma edges with luma (guidedChroma).
//
// With flag bit 2, luma is the sum of two layers coded as separate streams.
// The smooth layer is a tree of smooth leaves only, like chroma. The detail
// layer is a tree over the remaining difference, stored with the offset z,
// the level nearest 128, down to 2x2: a leaf is either empty (z, no level)
// or a glyph, a mask or a line that adds one signed offset (in level steps)
// where it covers and nothing elsewhere, so a glyph never shifts its whole
// leaf. Single pixels at odd image edges are empty and not coded. Luma is
// smooth + detail - z, clamped. Streams are, per band: the smooth layer,
// the detail layer, Cb, Cr.
const bsm4Magic = "BSM4"

// Channel kinds of a band coder.
const (
	bsm3Plain  = iota // BSM3 channels and BSM4 luma
	bsm4Chroma        // smooth leaves only, down to 2x2
	bsm4Glyph         // BSM4 luma with flag bit 1: flat and two-level leaves only
	bsm4Detail        // BSM4 luma detail layer (flag bit 2)
	bsm4Split         // BSM4 luma error-split binary tree (flag bit 3)
)

const (
	bsm3Magic      = "BSM3"
	bsm3Tile       = 64
	bsm3Levels     = 7
	bsm3HeaderSize = 24
)

const (
	bsm3Flat = iota
	bsm3Mask
	bsm3Line
	bsm3Grad
)

type bsm3Leaf struct {
	od     int8 // BSM4 detail glyph: offset where the mask or line is, in level steps
	mode   uint8
	side   uint8 // mask side
	fg, bg uint8 // levels; flat uses fg
	la, lb uint8 // line points
	c      [4]uint8
	bits   uint64 // mask, side*side bits in raster order
}

// bsm3Token is the encoder's decision for one coded node, in coding order.
type bsm3Token struct {
	split bool
	leaf  bsm3Leaf
}

type bsm3Channel struct {
	blocks     []bsm4Block   // error-split luma: the decoded filled blocks
	bandBlocks [][]bsm4Block // reusable per-band decode storage
	curves     []byte        // BSM4: the edge curves' section (nil: none)
	cells      []uint64      // BSM4 luma: the block cells with their own chroma, by tile (nil: none)
	ccCells    bool          // the cells are coded by our cell colour coder: exact, no seams
	ccRGB      [3][]byte     // luma: their exact R, G, B (nil: coded in Y, Cb, Cr)
	ccBorder   bool          // luma: ccRGB also holds the part cells along the border
	hybData    []byte        // luma: the block layer as coded (-blockmap reads its blocks)
	hybPlanes  int           // luma: the planes the layer codes
	w, h       int
	zero       byte     // the level nearest 128, a detail layer's zero
	lv, gl     levelMap // levels and gradient corner levels
	rec        []byte
	size       []uint8   // log2(leaf side)+1 per decoded pixel, 0 before
	grain      []uint8   // error-split luma: grain amplitude per tile
	fg         filmGrain // error-split luma: film grain model
	// Video (SplitVideoEncoder): the reference frame's plane (nil: a picture
	// alone). A block of an error-split tree may then copy it (a bit before
	// its split flag); copied marks those pixels.
	ref      []byte
	copyOnly []bool // video: the 64 x 64 tiles copied whole (Encoder.CopyOnly)
	copied   []uint8
	copyVal  []byte     // what the copies put there (the reference, moved)
	copyID   []uint32   // the copy each pixel is of (its corner, 1+y*w+x; 0: none)
	copyMV   [][3]int8  // CopyLog: a copy's shift and offset, at its corner
	sourceMV [][3]int16 // copied pixels' source displacement and luma offset
}

// startFrame sets the channel's reference for the frame (nil: a picture
// alone), nothing copied yet.
func (ch *bsm3Channel) startFrame(ref []byte, n int) {
	ch.ref = nil
	if ref != nil {
		ch.ref = ref[:n]
		ch.copied = grow(ch.copied, n)
		clear(ch.copied[:n])
		ch.copyVal = grow(ch.copyVal, n)
		if cap(ch.copyID) < n {
			ch.copyID = make([]uint32, n)
		}
		ch.copyID = ch.copyID[:n]
		clear(ch.copyID)
		ch.sourceMV = grow(ch.sourceMV, n)
	}
}

func newBSM3Channel(w, h, step, gstep int, ch *bsm3Channel) *bsm3Channel {
	if ch == nil {
		ch = &bsm3Channel{}
	}
	ch.w, ch.h, ch.lv, ch.gl = w, h, newLevelMap(step), newLevelMap(gstep)
	ch.zero = ch.lv.lvl[min((128+step/2)/step, ch.lv.kmax)]
	ch.rec = grow(ch.rec, w*h)
	ch.size = grow(ch.size, w*h)
	ch.grain = grow(ch.grain, ((w+bsm3Tile-1)/bsm3Tile)*((h+bsm3Tile-1)/bsm3Tile))
	clear(ch.grain)
	ch.fg = filmGrain{tiles: grow(ch.fg.tiles, len(ch.grain))}
	clear(ch.fg.tiles)
	clear(ch.size)
	return ch
}

type bsm3Models struct {
	split    [bsm3Levels * 3]bitModel
	notFlat  [bsm3Levels]bitModel
	grad     [bsm3Levels]bitModel
	line     [bsm3Levels]bitModel
	side     [bsm3Levels * 2]bitModel
	zero     [3 * 5]bitModel
	sign     [3 * 5]bitModel
	mag      [3 * 5]uintModel
	con      [6]uintModel
	gzero    [4]bitModel
	gsign    [4]bitModel
	gmag     [4]uintModel
	dsign    [bsm3Levels]bitModel
	dmag     [bsm3Levels]uintModel
	bsplit   [bsm4SplitDepths * 3 * 4]bitModel
	bzero    [bsm4SplitDepths]bitModel
	bsign    [bsm4SplitDepths]bitModel
	bmag     [bsm4SplitDepths]uintModel
	bdir     [bsm4SplitDepths * 3]bitModel
	grain    uintModel
	bchere   [bsm4SplitDepths]bitModel
	hzero    [2][bsm4SplitDepths * 2]bitModel
	hsign    [2][bsm4SplitDepths * 2]bitModel
	hmag     [2][bsm4SplitDepths * 2]uintModel
	jzero    [2][bsm4SplitDepths * 2]bitModel
	jsign    [2][bsm4SplitDepths * 2]bitModel
	jmag     [2][bsm4SplitDepths * 2]uintModel
	pattern  [3 * 4 * 81]bitModel
	czero    [12]bitModel
	csign    [12]bitModel
	cmag     [12]uintModel
	btern    [bsm4SplitDepths]bitModel
	fgTile   [3]bitModel // film grain tile factor: high bit, low bit by high
	btcLeaf  [3]bitModel // two-tone leaf, by size class
	btcShift [1]bitModel // textured leaf: log2 cell side
	btcD     uintModel   // textured leaf: half difference in steps - 1
	btcMask  [9]bitModel // two-tone leaf: mask bit by left and top bits
	// Textured leaf mask bits (bsm4BTCCtx2) by the cell side and the left,
	// top, top-left and top-right cells (0, 1; 2: none), outside the mask
	// from the coded pixels there against the leaf's level. Last: the
	// priors index the models before them.
	btcMask2 [2][81]bitModel
	// Video: the block copies the reference. After every model the priors
	// (bsm4_prior.go) index: a model put before them would shift them.
	bcopy [bsm4SplitDepths * 3]bitModel
	// Video: the tile's shifts of the reference (coded at its first copy):
	// how many, each one's x and y; a copy moved or not (by depth), by
	// which of them.
	bmvN    uintModel
	bmvZero [2]bitModel
	bmvSign [2]bitModel
	bmvMag  [2]uintModel
	bmvUse  [bsm4SplitDepths]bitModel
	bmvIdx  uintModel
	// A copy's luma moved by an offset (by depth), its sign and size.
	boff     [bsm4SplitDepths]bitModel
	boffSign [1]bitModel
	boffMag  uintModel
	// Hybrid block cells: the cell flags by left and top cells, luma
	// blocks' modes, levels, contrasts and mask bits by size class, chroma.
}

// bsm3ModelsInit is a coder's models as they start (initBSM3Models);
// newBSM3Models copies it into models from bsm3ModelsPool, so a frame of
// video does not allocate, clear and set some 40 KB a band anew.
var bsm3ModelsInit = *initBSM3Models()

var bsm3ModelsPool sync.Pool

// newBSM3Models is a coder's models as they start.
func newBSM3Models() *bsm3Models {
	m, _ := bsm3ModelsPool.Get().(*bsm3Models)
	if m == nil {
		m = new(bsm3Models)
	}
	*m = bsm3ModelsInit
	return m
}

// releaseModels returns the coder's models to the pool once it is done
// (not while bsm4TrainHook is to read them).
func (c *bsm3Coder) releaseModels() {
	if c.m != nil && bsm4TrainHook == nil {
		bsm3ModelsPool.Put(c.m)
		c.m = nil
	}
}

func initBSM3Models() *bsm3Models {
	m := &bsm3Models{}
	for _, s := range [][]bitModel{m.split[:], m.notFlat[:], m.grad[:], m.line[:], m.side[:], m.zero[:], m.sign[:], m.gzero[:], m.gsign[:], m.pattern[:], m.dsign[:], m.bsplit[:], m.bzero[:], m.bsign[:], m.bdir[:]} {
		resetBitModels(s)
	}
	for i := range m.mag {
		resetBitModels(m.mag[i][:])
	}
	for i := range m.con {
		resetBitModels(m.con[i][:])
	}
	for i := range m.gmag {
		resetBitModels(m.gmag[i][:])
	}
	for i := range m.dmag {
		resetBitModels(m.dmag[i][:])
	}
	for i := range m.bmag {
		resetBitModels(m.bmag[i][:])
	}
	resetBitModels(m.grain[:])
	resetBitModels(m.czero[:])
	resetBitModels(m.btern[:])
	resetBitModels(m.fgTile[:])
	// Textured leaves are rare: their flags start at 1/16.
	for i := range m.btcLeaf {
		m.btcLeaf[i] = bitModel{prob: 1 << 12, n: 4}
	}
	resetBitModels(m.btcD[:])
	resetBitModels(m.btcShift[:])
	resetBitModels(m.btcMask[:])
	for k := range m.btcMask2 {
		for c := range m.btcMask2[k] {
			m.btcMask2[k][c] = bitModel{prob: max(1024, min(64512, btcMask2Init[2+k][c])), n: btcMask2Trust}
		}
	}
	resetBitModels(m.csign[:])
	for i := range m.cmag {
		resetBitModels(m.cmag[i][:])
	}
	resetBitModels(m.bchere[:])
	resetBitModels(m.bcopy[:])
	resetBitModels(m.bmvN[:])
	resetBitModels(m.bmvZero[:])
	resetBitModels(m.bmvSign[:])
	for i := range m.bmvMag {
		resetBitModels(m.bmvMag[i][:])
	}
	resetBitModels(m.bmvUse[:])
	resetBitModels(m.bmvIdx[:])
	resetBitModels(m.boff[:])
	resetBitModels(m.boffSign[:])
	resetBitModels(m.boffMag[:])
	for n := range m.hzero {
		resetBitModels(m.hzero[n][:])
		resetBitModels(m.hsign[n][:])
		for i := range m.hmag[n] {
			resetBitModels(m.hmag[n][i][:])
		}
	}
	for n := range m.jzero {
		resetBitModels(m.jzero[n][:])
		resetBitModels(m.jsign[n][:])
		for i := range m.jmag[n] {
			resetBitModels(m.jmag[n][i][:])
		}
	}
	return m
}

// bsm3MaskSides lists the mask sides a leaf of side n may use, largest first.
func bsm3MaskSides(n int) []int {
	switch {
	case n == 2:
		return []int{2}
	case n == 4:
		return []int{4, 2}
	case n == 8:
		return []int{8, 4, 2}
	case n >= 16:
		return []int{8, 4}
	}
	return nil
}

func bsm3SizeClass(side int) int {
	switch side {
	case 4:
		return 1
	case 8:
		return 2
	}
	return 0
}

func log2Int(n int) int {
	k := 0
	for 1<<k < n {
		k++
	}
	return k
}

// renderLeaf writes the n x n reconstruction of l into out (raster order).
func renderLeaf(n int, l *bsm3Leaf, out []byte) {
	switch l.mode {
	case bsm3Flat:
		for i := range out[:n*n] {
			out[i] = l.fg
		}
	case bsm3Mask:
		side := int(l.side)
		if side == n {
			k := uint(n*n - 1)
			for i := 0; i < n*n; i++ {
				v := l.bg
				if l.bits>>k&1 != 0 {
					v = l.fg
				}
				k--
				out[i] = v
			}
			return
		}
		f := n / side
		den := 4 * f * f
		diff := int(l.fg) - int(l.bg)
		var cells [64]int
		for i := 0; i < side*side; i++ {
			cells[i] = int(l.bits>>(side*side-1-i)) & 1
		}
		var tx [64][3]int
		for p := 0; p < n; p++ {
			i0, i1, w := upscaleTap(p, f, side)
			tx[p] = [3]int{i0, i1, w}
		}
		for py := 0; py < n; py++ {
			j0, j1, wy := tx[py][0], tx[py][1], tx[py][2]
			for px := 0; px < n; px++ {
				i0, i1, wx := tx[px][0], tx[px][1], tx[px][2]
				num := (2*f-wx)*(2*f-wy)*cells[j0*side+i0] + wx*(2*f-wy)*cells[j0*side+i1] +
					(2*f-wx)*wy*cells[j1*side+i0] + wx*wy*cells[j1*side+i1]
				out[py*n+px] = byte(int(l.bg) + (diff*num+den/2)/den)
			}
		}
	case bsm3Line:
		lineRender(n, int(l.la), int(l.lb), l.fg, l.bg, out)
	case bsm3Grad:
		if n == 1 {
			out[0] = l.c[0]
			return
		}
		// Corners are the leaf's outer lattice points; pixel centres lie at
		// (2p+1)/2n of the side.
		den := 4 * n * n
		a, b, c, d := int(l.c[0]), int(l.c[1]), int(l.c[2]), int(l.c[3])
		for y := 0; y < n; y++ {
			v := 2*y + 1
			for x := 0; x < n; x++ {
				u := 2*x + 1
				val := a*(2*n-u)*(2*n-v) + b*u*(2*n-v) + c*(2*n-u)*v + d*u*v
				out[y*n+x] = byte((val + den/2) / den)
			}
		}
	}
}

// lineRender blends fg and bg by each pixel's coverage of 16 sub-samples on
// the left of the line from perimeter point a to b. fg > bg.
func lineRender(n, a, b int, fg, bg uint8, out []byte) {
	ax, ay := perimeterPoint(n, a)
	bx, by := perimeterPoint(n, b)
	ax, ay, bx, by = ax*8, ay*8, bx*8, by*8
	dx, dy := bx-ax, by-ay
	diff := int(fg) - int(bg)
	for y := 0; y < n; y++ {
		for x := 0; x < n; x++ {
			cov := 0
			for j := 0; j < 4; j++ {
				c := dx*(y*8+2*j+1-ay) - dy*(x*8+1-ax)
				for i := 0; i < 4; i++ {
					if c > 0 {
						cov++
					}
					c -= 2 * dy
				}
			}
			out[y*n+x] = byte(int(bg) + (diff*cov+8)/16)
		}
	}
}

// lineMaskCells samples the line's side at the centres of a cells x cells
// grid over an n x n block.
func lineMaskCells(n, a, b, cells int) uint64 {
	ax, ay := perimeterPoint(n, a)
	bx, by := perimeterPoint(n, b)
	ax, ay, bx, by = ax*8, ay*8, bx*8, by*8
	f := n / cells
	var bits uint64
	for y := 0; y < cells; y++ {
		for x := 0; x < cells; x++ {
			bits <<= 1
			if lineSide(ax, ay, bx, by, 8*x*f+4*f, 8*y*f+4*f) {
				bits |= 1
			}
		}
	}
	return bits
}

// bsm3Coder codes the nodes of one channel band.
type bsm3Coder struct {
	sc      *symCoder
	m       *bsm3Models
	ch      *bsm3Channel
	y0      int // first row of the band
	tokens  []bsm3Token
	k       int
	lastIdx int
	block   [4096]byte
	// vert holds the band's lattice vertices, rows y0..y1 inclusive, as
	// sample value * 64 + 1 (0: not yet defined). Each band keeps its own,
	// so bands stay independent.
	vert []uint16
	y1   int
	kind int
	// Error-split luma, encoder only: the source plane and the largest mean
	// squared error of a filled block.
	src, smooth    []byte
	splitT, splitD float64
	blocks         []bsm4Block // decoded error-split leaves, in band order
	splitPlan      *bsm4Plan
	optimizeSplit  bool
	ternSide8      bool    // the plan searches ternary splits of sides >= 8 only
	dirQ           int     // the direction table's quality bucket
	dirLimit       float64 // the direction table's least share of a searched cut
	dirMinArea     int     // and the least area of a node it decides for
	splitRate      float64
	joint          []*bsm4Joint // chroma coded in this tree
	tileX, tileY   int          // the current tile
	rects          *bsm4RectTable
	tilePlans      []tilePlan // encoder: plans made before coding, by tile
	tilePlan       tilePlan
	tilePlanPos    int        // next preorder decision while emitting a kept plan
	wpTop          [4][]uint8 // last coded error in each column
	wpLeft         [4][]uint8 // last coded error in each row of this band
	wpWeights      *[511]uint64
	inherit        bool // joint chroma of the leaves is inh
	inh            [2]int
	cbRes          int // the leaf's Cb correction (Cr contexts)
	grainOn        bool
	fgOn           bool       // film grain: a factor follows each tile
	btcOn          bool       // leaves may be textured (BTC)
	btcFine        bool       // encoder: textures may have one-pixel cells
	curveW         float64    // encoder: the error weight of cells on edge curves (CurveWeight)
	curveMasks     []uint64   // encoder: those cells, per tile (nil: none)
	minSide        int        // no block splits into a side below this (0, 1: none)
	noisyCells     uint64     // hybrid: the tile's block 8x8 cells
	noisyMasks     []uint64   // hybrid: every tile's block cells (nil: none)
	fast           bool       // encoder: no ternary splits
	copyTile       bool       // encoder, video: the tile's blocks may copy the reference
	planArena      *planArena // encoder: where keepPlan keeps the tiles' plans (nil: slices of their own)
	copyOffMin     int        // encoder: the least side of a copy with a luma offset (copyOffMinAt)
	smallK         float64    // encoder: splits into a side below 4 weighed only where the luma errs smallK times what a split needs (smallSplitKAt; 0: always)
	copySat        *[3][65 * 65]uint32
	copySatMV      []*[3][65 * 65]uint32 // as copySat, the reference moved by each of planMVs
	planMVs        [][2]int              // encoder, video: the tile's shifts found
	mvBits         float64               // the plan's price of a moved copy's flags
	tileStatic     bool                  // encoder, video: the tile copied whole, not planned
	copySums       []*[65 * 65]uint32    // encoder, video: luma's sums: the tile's, the reference's unmoved and by planMVs
	tileMVLists    [][][2]int            // encoder: planMVs made before coding, by tile
	tileMVs        [][2]int              // video: the tile's shifts as coded
	mvMap          []int                 // encoder: a plan's shift's place in tileMVs (-1: unused)
	mvCoded        bool                  // the tile's shifts are coded (at its first copy)
}

func (c *bsm3Coder) vertexIndex(vx, vy int) int {
	if vy < c.y0 || vy > c.y1 || vx < 0 || vx > c.ch.w {
		return -1
	}
	return (vy-c.y0)*(c.ch.w+1) + vx
}

// vertex returns a defined vertex value, in 1/64 sample units.
func (c *bsm3Coder) vertex(vx, vy int) (int, bool) {
	if i := c.vertexIndex(vx, vy); i >= 0 && c.vert[i] != 0 {
		return int(c.vert[i]) - 1, true
	}
	return 0, false
}

func (c *bsm3Coder) setVertex(vx, vy, v64 int) {
	if i := c.vertexIndex(vx, vy); i >= 0 && c.vert[i] == 0 {
		c.vert[i] = uint16(v64 + 1)
	}
}

// edgeValues fills e[0..n] with the values (1/64 units) along the lattice
// edge from (x, y) in direction (dx, dy): defined vertices are kept, the
// rest are linear between their defined neighbours. Both ends are defined.
func (c *bsm3Coder) edgeValues(x, y, dx, dy, n int, e []int) {
	last := 0
	e[0], _ = c.vertex(x, y)
	for k := 1; k <= n; k++ {
		v, ok := c.vertex(x+k*dx, y+k*dy)
		if !ok {
			continue
		}
		e[k] = v
		for j := last + 1; j < k; j++ {
			e[j] = (e[last]*(k-j) + v*(j-last)) / (k - last)
		}
		last = k
	}
}

// renderSmooth draws the leaf as a Coons patch of its four edges and
// defines every lattice point along them.
func (c *bsm3Coder) renderSmooth(x, y, n int, out []byte) {
	var top, bottom, left, right [65]int
	c.edgeValues(x, y, 1, 0, n, top[:])
	c.edgeValues(x, y+n, 1, 0, n, bottom[:])
	c.edgeValues(x, y, 0, 1, n, left[:])
	c.edgeValues(x+n, y, 0, 1, n, right[:])
	c0, c1, c2, c3 := int64(top[0]), int64(top[n]), int64(bottom[0]), int64(bottom[n])
	n2 := int64(2 * n)
	den := n2 * n2 * 128 // pixel = num / den
	for py := 0; py < n; py++ {
		V := int64(2*py + 1)
		L, R := int64(left[py]+left[py+1]), int64(right[py]+right[py+1]) // 1/128 units
		for px := 0; px < n; px++ {
			U := int64(2*px + 1)
			T, B := int64(top[px]+top[px+1]), int64(bottom[px]+bottom[px+1])
			num := n2*((n2-V)*T+V*B+(n2-U)*L+U*R) -
				2*(c0*(n2-U)*(n2-V)+c1*U*(n2-V)+c2*(n2-U)*V+c3*U*V)
			num = max(0, num)
			out[py*n+px] = byte(min(255, (num+den/2)/den))
		}
	}
	for k := 0; k <= n; k++ {
		c.setVertex(x+k, y, top[k])
		c.setVertex(x+k, y+n, bottom[k])
		c.setVertex(x, y+k, left[k])
		c.setVertex(x+n, y+k, right[k])
	}
}

// vertexEstimate averages the decoded pixels touching a lattice point.
func (c *bsm3Coder) vertexEstimate(vx, vy int) (int, bool) {
	sum, n := 0, 0
	for _, p := range [4][2]int{{vx - 1, vy - 1}, {vx, vy - 1}, {vx - 1, vy}, {vx, vy}} {
		if c.avail(p[0], p[1]) {
			sum += int(c.ch.rec[p[1]*c.ch.w+p[0]])
			n++
		}
	}
	if n == 0 {
		return 0, false
	}
	return (sum + n/2) / n, true
}

func newBSM3Coder(sc *symCoder, ch *bsm3Channel, y0, y1, kind int) *bsm3Coder {
	c := &bsm3Coder{sc: sc, m: newBSM3Models(), ch: ch, y0: y0, y1: y1, lastIdx: ch.lv.kmax / 2, kind: kind}
	if kind != bsm4Split {
		c.vert = make([]uint16, (y1-y0+1)*(ch.w+1))
	}
	return c
}

// avail reports a decoded pixel of this band. Rows of other bands are never
// read: they are coded concurrently.
func (c *bsm3Coder) avail(x, y int) bool {
	ch := c.ch
	return x >= 0 && y >= c.y0 && x < ch.w && y < c.y1 && ch.size[y*ch.w+x] != 0
}

// codeTile codes (or decodes) the tile at (x, y).
func (c *bsm3Coder) codeTile(x, y int) error {
	statsCat = statOther
	if c.kind == bsm4Split {
		c.tileX, c.tileY = x, y
		c.noisyCells = 0
		c.tileMVs, c.mvCoded = c.tileMVs[:0], false
		if c.noisyMasks != nil {
			c.noisyCells = c.noisyMasks[(y/bsm3Tile)*((c.ch.w+bsm3Tile-1)/bsm3Tile)+x/bsm3Tile]
		}
		if c.tilePlans != nil {
			c.tilePlan = c.tilePlans[(y/bsm3Tile)*((c.ch.w+bsm3Tile-1)/bsm3Tile)+x/bsm3Tile]
			c.tilePlanPos = 0
		} else if c.sc.e != nil && c.optimizeSplit {
			if c.splitPlan == nil {
				c.usePlan(getBSM4Plan())
			}
			c.splitPlan.cur++
			c.tileX, c.tileY = x, y
			c.preparePlanStats(x, y)
			c.planSplit(x, y, bsm3Tile, bsm3Tile, 0, 0)
			if bsm4ChromaInherit && len(c.joint) > 0 && !bsm4JointPlan {
				c.planChroma(x, y, bsm3Tile, bsm3Tile, 0)
			}
		}
		if c.sc.e != nil && c.hasPlan() && c.ch.ref != nil {
			c.plannedMVs((y/bsm3Tile)*((c.ch.w+bsm3Tile-1)/bsm3Tile) + x/bsm3Tile)
		}
		_, err := c.splitNode(x, y, bsm3Tile, bsm3Tile, 0, 0, splitSib{})
		if err == nil && c.grainOn {
			err = c.codeGrain(x, y)
		}
		if err == nil && c.fgOn {
			c.codeFilmGrainTile(x, y)
		}
		return err
	}
	return c.node(x, y, 0)
}

func (c *bsm3Coder) node(x, y, lev int) error {
	n := bsm3Tile >> lev
	ch := c.ch
	if x >= ch.w || y >= ch.h {
		return nil
	}
	if x+n > ch.w || y+n > ch.h {
		h := n / 2
		for _, d := range [4][2]int{{0, 0}, {h, 0}, {0, h}, {h, h}} {
			if err := c.node(x+d[0], y+d[1], lev+1); err != nil {
				return err
			}
		}
		return nil
	}
	var tok *bsm3Token
	if c.sc.e != nil {
		if c.k >= len(c.tokens) {
			return fmt.Errorf("bsm3: missing token")
		}
		tok = &c.tokens[c.k]
		c.k++
	}
	if n > c.minLeaf() {
		ctx := 0
		if c.avail(x-1, y) && 1<<(ch.size[y*ch.w+x-1]-1) < n {
			ctx++
		}
		if c.avail(x, y-1) && 1<<(ch.size[(y-1)*ch.w+x]-1) < n {
			ctx++
		}
		var v uint32
		if tok != nil && tok.split {
			v = 1
		}
		if c.sc.bit(&c.m.split[lev*3+ctx], v) != 0 {
			h := n / 2
			for _, d := range [4][2]int{{0, 0}, {h, 0}, {0, h}, {h, h}} {
				if err := c.node(x+d[0], y+d[1], lev+1); err != nil {
					return err
				}
			}
			return nil
		}
	}
	var l bsm3Leaf
	if tok != nil {
		l = tok.leaf
	}
	return c.leaf(x, y, n, lev, &l)
}

// minLeaf is the smallest leaf side: BSM4 chroma, smooth luma and detail
// layers stop at 2x2. Single pixels then only occur at odd image edges.
func (c *bsm3Coder) minLeaf() int {
	if c.kind == bsm4Chroma || c.kind == bsm4Detail {
		return 2
	}
	return 1
}

// edgeStats returns the mean of the available reconstructed pixels along the
// top and left edges, and the means of those at or above and below it.
func (c *bsm3Coder) edgeStats(x, y, n int) (count, mean, hi, lo int, both bool) {
	ch := c.ch
	sum, ne := 0, 0
	var buf [128]int
	lAvail, tAvail := c.avail(x-1, y), c.avail(x, y-1)
	if lAvail {
		for i := 0; i < n; i++ {
			buf[ne] = int(ch.rec[(y+i)*ch.w+x-1])
			sum += buf[ne]
			ne++
		}
	}
	if tAvail {
		for i := 0; i < n; i++ {
			buf[ne] = int(ch.rec[(y-1)*ch.w+x+i])
			sum += buf[ne]
			ne++
		}
	}
	if ne == 0 {
		return 0, 0, 0, 0, false
	}
	mean = (sum + ne/2) / ne
	hs, hn, ls, ln := 0, 0, 0, 0
	for _, v := range buf[:ne] {
		if v*ne >= sum {
			hs, hn = hs+v, hn+1
		} else {
			ls, ln = ls+v, ln+1
		}
	}
	hi, lo = mean, mean
	if hn > 0 {
		hi = (hs + hn/2) / hn
	}
	if ln > 0 {
		lo = (ls + ln/2) / ln
	}
	return ne, mean, hi, lo, lAvail && tAvail
}

func (c *bsm3Coder) level(kind, pred, bucket, idx int, lv *levelMap) (int, error) {
	ctx := kind*5 + bucket
	v := pred + c.sc.signed(&c.m.zero[ctx], &c.m.sign[ctx], &c.m.mag[ctx], idx-pred)
	if v < 0 || v > lv.kmax {
		return 0, errCtxStream
	}
	return v, nil
}

func (c *bsm3Coder) leaf(x, y, n, lev int, l *bsm3Leaf) error {
	sc, m, ch := c.sc, c.m, c.ch
	enc := sc.e != nil
	mode := bsm3Flat
	if enc {
		mode = int(l.mode)
	}
	if c.kind == bsm4Chroma {
		mode = bsm3Grad
	} else if n > 1 {
		// Leaves of 2 and larger are smooth (flat for glyph-only luma)
		// unless they carry two levels.
		var v uint32
		if mode == bsm3Mask || mode == bsm3Line {
			v = 1
		}
		mode = bsm3Grad
		if c.kind == bsm4Glyph || c.kind == bsm4Detail {
			mode = bsm3Flat
		}
		if sc.bit(&m.notFlat[lev], v) != 0 {
			mode = bsm3Mask
			if n >= 4 {
				v = 0
				if enc && l.mode == bsm3Line {
					v = 1
				}
				if sc.bit(&m.line[lev], v) != 0 {
					mode = bsm3Line
				}
			}
		}
	}
	if enc && mode != int(l.mode) {
		return fmt.Errorf("bsm3: mode %d not codable at size %d", l.mode, n)
	}
	l.mode = uint8(mode)
	lv := &ch.lv
	near := func(v int, lv *levelMap) int { return min((v+lv.step/2)/lv.step, lv.kmax) }
	count, mean, hi, lo, both := c.edgeStats(x, y, n)
	pred, bucket, conPred := c.lastIdx, 4, -1
	if count > 0 {
		pred = near(mean, lv)
		conPred = near(hi, lv) - near(lo, lv)
		bucket = bucketOf(conPred)
		if !both {
			bucket = min(bucket+1, 3)
		}
	}
	switch mode {
	case bsm3Flat:
		if c.kind == bsm4Detail {
			l.fg = ch.zero // an empty detail leaf; single pixels are always empty
			break
		}
		if enc && !lv.valid(l.fg) {
			return fmt.Errorf("bsm3: level %d off step %d", l.fg, lv.step)
		}
		idx, err := c.level(0, pred, bucket, int(lv.idx[l.fg]), lv)
		if err != nil {
			return err
		}
		c.lastIdx, l.fg = idx, lv.lvl[idx]
	case bsm3Mask, bsm3Line:
		if c.kind == bsm4Detail {
			return c.detailGlyph(x, y, n, lev, l, mode)
		}
		if count > 0 {
			pred = near(hi, lv)
		}
		if enc && (!lv.valid(l.fg) || !lv.valid(l.bg) || lv.idx[l.bg] >= lv.idx[l.fg]) {
			return fmt.Errorf("bsm3: two-tone levels")
		}
		fgIdx, err := c.level(1, pred, bucket, int(lv.idx[l.fg]), lv)
		if err != nil {
			return err
		}
		pb := 5
		if conPred >= 0 {
			pb = min(bucketOf(conPred), 3)
			if conPred > 7 {
				pb = 4
			}
		}
		con := int(sc.uint(&m.con[pb], uint32(max(int(lv.idx[l.fg])-int(lv.idx[l.bg]), 1)-1))) + 1
		if con > fgIdx {
			return errCtxStream
		}
		c.lastIdx, l.fg, l.bg = fgIdx, lv.lvl[fgIdx], lv.lvl[fgIdx-con]
		if mode == bsm3Line {
			nb := log2Int(4 * n)
			la := int(sc.direct(uint32(l.la), nb))
			lb := int(sc.direct(uint32(l.lb), nb))
			if !validLine(n, la, lb) {
				return errCtxStream
			}
			cells := min(n, 8)
			if mk := lineMaskCells(n, la, lb, cells); mk == 0 || cells < 8 && mk == 1<<(cells*cells)-1 || cells == 8 && mk == ^uint64(0) {
				return errCtxStream
			}
			l.la, l.lb = uint8(la), uint8(lb)
		} else if err := c.mask(x, y, n, lev, l); err != nil {
			return err
		}
	case bsm3Grad:
		if err := c.baseCorners(x, y, n, l, count, mean); err != nil {
			return err
		}
	}
	// Reconstruct and mark the leaf.
	block := c.block[:n*n]
	if mode == bsm3Grad {
		c.renderSmooth(x, y, n, block)
	} else {
		renderLeaf(n, l, block)
	}
	s := uint8(log2Int(n) + 1)
	for py := 0; py < n; py++ {
		copy(ch.rec[(y+py)*ch.w+x:(y+py)*ch.w+x+n], block[py*n:py*n+n])
		row := ch.size[(y+py)*ch.w+x : (y+py)*ch.w+x+n]
		for i := range row {
			row[i] = s
		}
	}
	return nil
}

// baseCorners codes the mesh vertices at a smooth leaf's corners: a vertex
// defined by an earlier leaf is reused without bits, a new one is predicted
// and coded. l.c receives the corner values.
func (c *bsm3Coder) baseCorners(x, y, n int, l *bsm3Leaf, count, mean int) error {
	sc, m, ch := c.sc, c.m, c.ch
	enc := sc.e != nil
	lv, gl := &ch.lv, &ch.gl
	near := func(v int, lv *levelMap) int { return min((v+lv.step/2)/lv.step, lv.kmax) }
	corners := [4][2]int{{x, y}, {x + n, y}, {x, y + n}, {x + n, y + n}}
	var idx [4]int
	for i, p := range corners {
		if v, ok := c.vertex(p[0], p[1]); ok {
			// Defined by an earlier leaf: shared, no bits.
			idx[i] = near((v+32)/64, gl)
			continue
		}
		// A new vertex: predict from the pixels around the lattice point,
		// or from the corners already known.
		var pv int
		if v, ok := c.vertexEstimate(p[0], p[1]); ok && i < 3 {
			pv = near(v, gl)
		} else {
			switch i {
			case 0:
				pv = near(int(lv.lvl[c.lastIdx]), gl)
				if count > 0 {
					pv = near(mean, gl)
				}
			case 1, 2:
				pv = idx[0]
			case 3:
				pv = max(0, min(gl.kmax, idx[1]+idx[2]-idx[0]))
			}
		}
		var want int
		if enc {
			if !gl.valid(l.c[i]) {
				return fmt.Errorf("bsm3: gradient level %d off step %d", l.c[i], gl.step)
			}
			want = int(gl.idx[l.c[i]])
		}
		v := pv + sc.signed(&m.gzero[i], &m.gsign[i], &m.gmag[i], want-pv)
		if v < 0 || v > gl.kmax {
			return errCtxStream
		}
		idx[i] = v
		c.setVertex(p[0], p[1], int(gl.lvl[v])*64)
	}
	c.lastIdx = near(int(gl.lvl[idx[3]]), lv)
	for i := range idx {
		l.c[i] = gl.lvl[idx[i]]
	}
	return nil
}

// detailGlyph codes a BSM4 detail glyph: its signed offset, then its mask
// or line, and draws it over the layer's zero.
func (c *bsm3Coder) detailGlyph(x, y, n, lev int, l *bsm3Leaf, mode int) error {
	sc, m, ch := c.sc, c.m, c.ch
	step, z := ch.lv.step, int(ch.zero)
	var neg uint32
	if l.od < 0 {
		neg = 1
	}
	neg = sc.bit(&m.dsign[lev], neg)
	mag := int(sc.uint(&m.dmag[lev], uint32(max(absInt(int(l.od)), 1)-1))) + 1
	if mag > 127 || mag*step > 255 {
		return errCtxStream
	}
	od := mag
	if neg != 0 {
		od = -mag
	}
	l.od = int8(od)
	// Mask contexts compare neighbours with the zero and the glyph level.
	a, b := z, max(0, min(255, z+od*step))
	l.fg, l.bg = byte(max(a, b)), byte(min(a, b))
	if l.fg == l.bg {
		if l.bg == 255 {
			l.bg = 254
		} else {
			l.fg = l.bg + 1
		}
	}
	if mode == bsm3Line {
		nb := log2Int(4 * n)
		la := int(sc.direct(uint32(l.la), nb))
		lb := int(sc.direct(uint32(l.lb), nb))
		if !validLine(n, la, lb) {
			return errCtxStream
		}
		cells := min(n, 8)
		if mk := lineMaskCells(n, la, lb, cells); mk == 0 || cells < 8 && mk == 1<<(cells*cells)-1 || cells == 8 && mk == ^uint64(0) {
			return errCtxStream
		}
		l.la, l.lb = uint8(la), uint8(lb)
	} else if err := c.mask(x, y, n, lev, l); err != nil {
		return err
	}
	block := c.block[:n*n]
	detailBlock(n, l, z, step, block)
	s := uint8(log2Int(n) + 1)
	for py := 0; py < n; py++ {
		copy(ch.rec[(y+py)*ch.w+x:(y+py)*ch.w+x+n], block[py*n:py*n+n])
		row := ch.size[(y+py)*ch.w+x : (y+py)*ch.w+x+n]
		for i := range row {
			row[i] = s
		}
	}
	return nil
}

// detailBlock draws a detail glyph: zero plus the offset weighted by the
// mask or line coverage.
func detailBlock(n int, l *bsm3Leaf, z, step int, out []byte) {
	wl := *l
	wl.fg, wl.bg = 255, 0
	renderLeaf(n, &wl, out)
	d := int(l.od) * step
	for i, w := range out[:n*n] {
		off := (absInt(d)*int(w) + 127) / 255
		if d < 0 {
			off = -off
		}
		out[i] = byte(max(0, min(255, z+off)))
	}
}

// mask codes the side choice and the mask bits of a mask leaf.
func (c *bsm3Coder) mask(x, y, n, lev int, l *bsm3Leaf) error {
	sc, m, ch := c.sc, c.m, c.ch
	sides := bsm3MaskSides(n)
	si := 0
	if sc.e != nil {
		for si < len(sides) && sides[si] != int(l.side) {
			si++
		}
		if si == len(sides) {
			return fmt.Errorf("bsm3: mask side %d for size %d", l.side, n)
		}
	}
	got := 0
	for got < len(sides)-1 {
		var v uint32
		if si > got {
			v = 1
		}
		if sc.bit(&m.side[lev*2+got], v) == 0 {
			break
		}
		got++
	}
	side := sides[got]
	l.side = uint8(side)
	f := n / side
	state := func(px, py int) uint32 {
		if !c.avail(px, py) {
			return 2
		}
		if 2*int(ch.rec[py*ch.w+px]) > int(l.fg)+int(l.bg) {
			return 1
		}
		return 0
	}
	var grid [9][10]uint32
	for i := 0; i < side+2; i++ {
		px := x + (i-1)*f + f/2
		switch i {
		case 0:
			px = x - 1
		case side + 1:
			px = x + n
		}
		grid[0][i] = state(px, y-1)
	}
	for py := 0; py < side; py++ {
		grid[py+1][0] = state(x-1, y+py*f+f/2)
		grid[py+1][side+1] = 2
	}
	models := m.pattern[bsm3SizeClass(side)*4*81 : (bsm3SizeClass(side)+1)*4*81]
	total := side * side
	var out uint64
	for py := 0; py < side; py++ {
		up, row := &grid[py], &grid[py+1]
		parity := (py & 1) * 2
		for px := 0; px < side; px++ {
			mdl := &models[(parity+px&1)*81+int(row[px]*27+up[px+1]*9+up[px]*3+up[px+2])]
			bit := uint32(l.bits>>(total-1-(py*side+px))) & 1
			bit = sc.bit(mdl, bit)
			row[px+1] = bit
			out = out<<1 | uint64(bit)
		}
	}
	if out == 0 || total < 64 && out == 1<<total-1 || total == 64 && out == ^uint64(0) {
		return errCtxStream
	}
	l.bits = out
	return nil
}

func bsm3Bands(w, h int) int {
	rows := (h + bsm3Tile - 1) / bsm3Tile
	return max(1, min(rows, min(16, w*h/(1<<19))))
}

func bsm3BandRows(h, bands, b int) (int, int) {
	rows := (h + bsm3Tile - 1) / bsm3Tile
	return rows * b / bands, rows * (b + 1) / bands
}

// unpackBSM3 decodes every layer band of data into chans: slots 0-2 hold
// Y, Cb and Cr; with layered luma, slot 0 is first its smooth layer and slot
// 3 its detail, and slot 0 then receives their sum.
func unpackBSM3(data []byte, chans *[4]*bsm3Channel, parallel bool, refs ...[]byte) (w, h int, color bool, err error) {
	if len(data) < bsm3HeaderSize || string(data[:4]) != bsm3Magic && string(data[:4]) != bsm4Magic {
		return 0, 0, false, fmt.Errorf("bsm3: invalid header")
	}
	w, h = int(binary.BigEndian.Uint32(data[4:])), int(binary.BigEndian.Uint32(data[8:]))
	if err := checkImageSize(w, h); err != nil {
		return 0, 0, false, err
	}
	flags := data[12]
	if flags&^255 != 0 || flags&254 != 0 && string(data[:4]) != bsm4Magic || flags&128 != 0 && flags&8 == 0 || checkSplitFlags(flags) != nil || flags&32 != 0 && flags&24 == 0 || flags&64 != 0 && flags&25 != 25 {
		return 0, 0, false, fmt.Errorf("bsm3: invalid flags")
	}
	color = flags&1 != 0
	bands := int(data[19])
	// BSM4 encoders choose the bands by the expected stream (bsmCodeLayer):
	// at least one, at most one per tile row and bsm4MaxBands.
	if string(data[:4]) == bsm4Magic && (bands < 1 || bands > min((h+bsm3Tile-1)/bsm3Tile, max(bsm4MaxBands, bsm3Bands(w, h)))) ||
		string(data[:4]) != bsm4Magic && bands != bsm3Bands(w, h) {
		return 0, 0, false, fmt.Errorf("bsm3: invalid band count")
	}
	if bsm3Checksum(data) != binary.BigEndian.Uint32(data[20:]) {
		return 0, 0, false, fmt.Errorf("bsm3: checksum mismatch")
	}
	slots := bsmSlots(flags)
	nstreams := len(slots) * bands
	var steps [3]int
	for k := 0; k < 3; k++ {
		steps[k] = int(data[16+k])
	}
	use := paletteChans(string(data[:4]), flags, steps)
	var pals [3]*levelMap
	base := bsm3HeaderSize
	for k := 0; k < 3; k++ {
		if !use[k] {
			continue
		}
		n := paletteBytes(steps[k])
		if len(data) < base+n {
			return 0, 0, false, fmt.Errorf("bsm3: truncated")
		}
		m := newPaletteMap(steps[k], unpackPalette(data[base:base+n], paletteLevels(steps[k])))
		pals[k] = &m
		base += n
	}
	// BSM4: the block layer of the hybrid (its length, 0: none).
	var hybData, crvData []byte
	if string(data[:4]) == bsm4Magic {
		v, k := binary.Uvarint(data[base:])
		n := v >> 1
		if k <= 0 || n > uint64(len(data)-base-k) {
			return 0, 0, false, fmt.Errorf("bsm3: truncated")
		}
		base += k
		hybData = data[base : base+int(n)]
		base += int(n)
		if v&1 != 0 {
			n, k := binary.Uvarint(data[base:])
			if k <= 0 || n > uint64(len(data)-base-k) {
				return 0, 0, false, fmt.Errorf("bsm4: truncated curves")
			}
			base += k
			crvData = data[base : base+int(n)]
			base += int(n)
		}
	}
	var streams [][]byte
	if bands == 1 {
		streams = [][]byte{data[base:]}
	} else {
		pos := base + 4*nstreams
		if len(data) < pos {
			return 0, 0, false, fmt.Errorf("bsm3: truncated")
		}
		streams = make([][]byte, nstreams)
		for i := range streams {
			n := uint64(binary.BigEndian.Uint32(data[base+4*i:]))
			if n > uint64(len(data)-pos) {
				return 0, 0, false, fmt.Errorf("bsm3: truncated stream")
			}
			streams[i] = data[pos : pos+int(n)]
			pos += int(n)
		}
		if pos != len(data) {
			return 0, 0, false, fmt.Errorf("bsm3: trailing data")
		}
	}
	for _, c := range slots {
		k := c % 3 // the detail layer uses the luma steps
		step, gstep := int(data[13+k]), int(data[16+k])
		if step < 1 || step > 128 || gstep < 1 || gstep > 128 {
			return 0, 0, false, fmt.Errorf("bsm3: invalid step")
		}
		if bsmKind(string(data[:4]), flags, c) == bsm4Split {
			step = gstep // filled blocks use the finer step
		}
		chans[c] = newBSM3Channel(w, h, step, gstep, chans[c])
		if c < 3 && pals[c] != nil {
			chans[c].lv = *pals[c]
		}
	}
	if flags&64 != 0 {
		for k := 1; k <= 2; k++ {
			gstep := int(data[16+k])
			if gstep < 1 || gstep > 128 {
				return 0, 0, false, fmt.Errorf("bsm3: invalid step")
			}
			chans[k] = newBSM3Channel(w, h, gstep, gstep, chans[k])
			if pals[k] != nil {
				chans[k].lv = *pals[k]
			}
		}
	}
	if chans[0] != nil {
		chans[0].curves = crvData
	}
	var masks []uint64
	if len(hybData) > 0 {
		if flags&8 == 0 {
			return 0, 0, false, fmt.Errorf("bsm3: block layer without a split luma")
		}
		recs := [][]byte{nil}
		if flags&64 != 0 {
			recs = append(recs, nil, nil)
		}
		for k := range recs {
			recs[k] = chans[k].rec
		}
		chans[0].ccRGB = [3][]byte{}
		if masks, err = decodeHybridLayerRGB(hybData, recs, w, h, parallel, &chans[0].ccRGB, nil); err != nil {
			return 0, 0, false, err
		}
		chans[0].hybData, chans[0].hybPlanes = hybData, len(recs)
	}
	cc := len(hybData) >= 3 && hybData[2] == 64
	if chans[0] != nil {
		chans[0].ccBorder = cc && hybData[1]&32 != 0
	}
	for _, c := range chans {
		if c != nil {
			c.ccCells = cc
		}
	}
	if chans[0] != nil {
		chans[0].cells = nil
		if len(masks) > 0 && flags&64 != 0 {
			chans[0].cells = masks
		}
	}
	// Video: the reference planes, a frame coded against them.
	for c := 0; c < 3; c++ {
		if chans[c] == nil {
			continue
		}
		var ref []byte
		if c < len(refs) && refs[c] != nil {
			if len(refs[c]) < w*h {
				return 0, 0, false, fmt.Errorf("bsm3: the reference is %d pixels, the frame %d", len(refs[c]), w*h)
			}
			ref = refs[c]
		}
		chans[c].startFrame(ref, w*h)
	}
	errs := make([]error, nstreams)
	coders := make([]*bsm3Coder, nstreams)
	for c := 0; c < len(chans); c++ {
		if chans[c] == nil || bsmKind(string(data[:4]), flags, c) != bsm4Split {
			continue
		}
		chans[c].bandBlocks = grow(chans[c].bandBlocks, bands)
	}
	var single *ctxDecoder // one stream for every layer of a single band
	if bands == 1 {
		single = newCtxDecoder(streams[0])
		parallel = false // the layers follow each other in the stream
	}
	runParallel(nstreams, parallel, func(i int) {
		c, b := slots[i/bands], i%bands
		r0, r1 := bsm3BandRows(h, bands, b)
		d := single
		if d == nil {
			d = newCtxDecoder(streams[i])
		}
		cd := newBSM3Coder(&symCoder{d: d}, chans[c], r0*bsm3Tile, min(h, r1*bsm3Tile), bsmKind(string(data[:4]), flags, c))
		coders[i] = cd
		// The band's block lists sized at once by its stream (a leaf takes
		// at least about two bits; at most a block a pixel): appending did
		// not grow and copy them (most of the decoder's allocations).
		est := 0
		if cd.kind == bsm4Split {
			est = min(w*(min(h, r1*bsm3Tile)-r0*bsm3Tile), 4*len(streams[i]))
			cd.blocks = reserveBlocks(chans[c].bandBlocks[b], est)
		}
		if cd.kind == bsm4Split && c == 0 {
			applyPrior(cd.m, chans[c].lv.step)
		}
		cd.optimizeSplit = flags&32 != 0
		cd.grainOn = bsm4Grain > 0 && c == 0 && cd.kind == bsm4Split
		if cd.kind == bsm4Split && c == 0 {
			// Every band says whether there is grain; the first holds the
			// model.
			cd.fgOn = cd.sc.codeFilmGrainOn(false)
			cd.btcOn = cd.sc.direct(0, 1) != 0
			cd.minSide = minSideOf(cd.sc.direct(0, minSideBits))
			cd.noisyMasks = masks
			if cd.fgOn && b == 0 {
				cd.sc.codeFilmGrainParams(&chans[c].fg)
				chans[c].fg.on = true
			}
		}
		if flags&64 != 0 {
			for k := 1; k <= 2; k++ {
				cd.joint = append(cd.joint, &bsm4Joint{ch: chans[k], lastIdx: chans[k].lv.kmax / 2, blocks: reserveBlocks(chans[k].bandBlocks[b], est)})
			}
		}
		for ty := r0; ty < r1; ty++ {
			for tx := 0; tx*bsm3Tile < w; tx++ {
				if err := cd.codeTile(tx*bsm3Tile, ty*bsm3Tile); err != nil {
					errs[i] = err
					return
				}
			}
		}
		errs[i] = d.err()
		cd.releaseModels()
	})
	for _, e := range errs {
		if e != nil {
			return 0, 0, false, e
		}
	}
	if flags&4 != 0 {
		addDetail(chans[0], chans[3], parallel)
	}
	for si, c := range slots {
		if bsmKind(string(data[:4]), flags, c) != bsm4Split {
			continue
		}
		chans[c].blocks = chans[c].blocks[:0]
		if bands > 1 {
			chans[c].blocks = reserveBlocks(chans[c].blocks, bandsTotal(coders[si*bands:si*bands+bands], -1))
		}
		for b := 0; b < bands; b++ {
			blocks := coders[si*bands+b].blocks
			chans[c].bandBlocks[b] = blocks
			if bands == 1 {
				chans[c].blocks = blocks
			} else {
				chans[c].blocks = append(chans[c].blocks, blocks...)
			}
		}
		if flags&64 != 0 && c == 0 {
			for k := 1; k <= 2; k++ {
				chans[k].blocks = chans[k].blocks[:0]
				if bands > 1 {
					chans[k].blocks = reserveBlocks(chans[k].blocks, bandsTotal(coders[si*bands:si*bands+bands], k-1))
				}
				for b := 0; b < bands; b++ {
					blocks := coders[si*bands+b].joint[k-1].blocks
					chans[k].bandBlocks[b] = blocks
					if bands == 1 {
						chans[k].blocks = blocks
					} else {
						chans[k].blocks = append(chans[k].blocks, blocks...)
					}
				}
			}
		}
	}
	return w, h, color, nil
}

// reserveBlocks is b emptied with room for n blocks.
func reserveBlocks(b []bsm4Block, n int) []bsm4Block {
	if cap(b) < n {
		return make([]bsm4Block, 0, n)
	}
	return b[:0]
}

// bandsTotal is the bands' blocks together: the luma's (k -1) or joint
// chroma k's.
func bandsTotal(coders []*bsm3Coder, k int) int {
	n := 0
	for _, cd := range coders {
		if k < 0 {
			n += len(cd.blocks)
		} else {
			n += len(cd.joint[k].blocks)
		}
	}
	return n
}

// decodeBSM3 reconstructs a BSM3 image as RGBA.
// bsm4PlanesPixels is the largest image whose planes are drawn in parallel.
const bsm4PlanesPixels = 1 << 20

func (d *Decoder) decodeBSM3(data []byte) (*image.RGBA, error) {
	w, h, color, crvRef, err := d.bsm4Draw(data)
	if err != nil {
		return nil, err
	}
	return d.bsm4RGB(data, w, h, color, crvRef)
}

// DecodePlanes decodes a lossy split image (BSM3 or BSM4) into copies of
// its Y, Cb and Cr planes as drawn, before the RGB stages (guided chroma,
// film grain, curves): what a video coder keeps as its reference
// (cmd/babecam). Without colour Cb and Cr are 128.
func (d *Decoder) DecodePlanes(data []byte) (w, h int, y, cb, cr []byte, err error) {
	if len(data) < 4 || string(data[:4]) != bsm3Magic && string(data[:4]) != bsm4Magic {
		return 0, 0, nil, nil, nil, fmt.Errorf("not a BSM3 or BSM4 image")
	}
	w, h, color, crvRef, err := d.bsm4Draw(data)
	if err != nil {
		d.drawn = drawnPlanes{}
		return 0, 0, nil, nil, nil, err
	}
	d.drawn = drawnPlanes{data: data, w: w, h: h, color: color, crv: crvRef, ok: true}
	y = append([]byte(nil), d.bsm3[0].rec[:w*h]...)
	if color {
		cb = append([]byte(nil), d.bsm3[1].rec[:w*h]...)
		cr = append([]byte(nil), d.bsm3[2].rec[:w*h]...)
	} else {
		cb, cr = make([]byte, w*h), make([]byte, w*h)
		for i := range cb {
			cb[i], cr[i] = 128, 128
		}
	}
	return w, h, y, cb, cr, nil
}

// drawnPlanes is the image DecodePlanes drew last, for Picture.
type drawnPlanes struct {
	data  []byte
	w, h  int
	color bool
	crv   *crvPlanes
	ok    bool
}

// Picture is the image DecodePlanes drew last, through the RGB stages
// (guided chroma, film grain, curves) as Decode shows it: a frame of video
// shown as the picture would be, its planes (the next frame's reference)
// as they were. Once a frame: the stages work on the drawn planes.
func (d *Decoder) Picture() (*image.RGBA, error) {
	p := d.drawn
	d.drawn = drawnPlanes{}
	if !p.ok {
		return nil, fmt.Errorf("no planes drawn")
	}
	return d.bsm4RGB(p.data, p.w, p.h, p.color, p.crv)
}

// bsm4Draw unpacks a BSM3 or BSM4 image and draws its planes
// (d.bsm3[k].rec): decoding up to the RGB stages. crvRef holds the planes as
// unpacked, for the curves (nil without).
func (d *Decoder) bsm4Draw(data []byte) (w, h int, color bool, crvRef *crvPlanes, err error) {
	w, h, color, err = unpackBSM3(data, &d.bsm3, d.Parallel, d.Ref[:]...)
	if err != nil {
		return 0, 0, false, nil, err
	}
	// Curves predicted from the planes as unpacked keep them before drawing.
	if c := d.bsm3[0].curves; c != nil && !d.GlyphsOnly {
		crvRef = &crvPlanes{}
		for k, dst := range []*[]byte{&crvRef.y, &crvRef.cb, &crvRef.cr} {
			if k == 0 || color {
				d.crvRef[k] = append(d.crvRef[k][:0], d.bsm3[k].rec[:w*h]...)
				*dst = d.crvRef[k]
			}
		}
	}
	// The planes of a small image are drawn in parallel, each with its own
	// scratch (a large one's blocks are, one plane at a time: luma last,
	// its vertex map is the one -vertices shows).
	plane := func(c, s int) {
		if (c == 0 || color) && bsmKind(string(data[:4]), data[12], c) == bsm4Split {
			d.renderSplitCorners(d.bsm3[c], data[12]&32 != 0, s)
			if c > 0 && d.ChromaBlur >= 0 {
				// Coarse chroma levels leave coloured rectangles: blurred
				// by three quarters of the level step (up to 6).
				r := min(6, d.bsm3[c].lv.step*3/4)
				if d.ChromaBlur > 0 {
					r = d.ChromaBlur
				}
				if r > 0 {
					ch := d.bsm3[c]
					var keep []byte
					if ch.ccCells && d.bsm3[0].cells != nil {
						// Our coder's cells are exact: their chroma stays.
						keep = append([]byte(nil), ch.rec[:ch.w*ch.h]...)
					}
					boxBlurPlane(ch.rec, ch.w, ch.h, r, d.Parallel)
					if keep != nil {
						keepCells(ch.rec, keep, d.bsm3[0].cells, ch.w, ch.h)
					}
				}
			}
		}
	}
	if d.Parallel && w*h <= bsm4PlanesPixels {
		runParallel(3, true, func(c int) { plane(c, c) })
	} else {
		for c := 2; c >= 0; c-- {
			plane(c, 0)
		}
	}
	if bsm4Grain > 0 && bsmKind(string(data[:4]), data[12], 0) == bsm4Split {
		addGrain(d.bsm3[0])
	}
	// Copied blocks are the reference exactly: the drawing and the chroma
	// blur above must not move them, or a still picture would blur frame
	// after frame.
	for c := 0; c < 3; c++ {
		if ch := d.bsm3[c]; ch != nil && ch.ref != nil && len(ch.copied) >= w*h && (c == 0 || color) {
			for i, m := range ch.copied[:w*h] {
				if m != 0 {
					ch.rec[i] = ch.copyVal[i]
				}
			}
			if bsm4CopyDeblock {
				deblockCopies(ch)
			}
		}
	}
	return w, h, color, crvRef, nil
}

// bsm4RGB is the RGB stages of decoding a drawn BSM3 or BSM4 image.
func (d *Decoder) bsm4RGB(data []byte, w, h int, color bool, crvRef *crvPlanes) (*image.RGBA, error) {
	if d.dst == nil || d.dst.Bounds().Dx() != w || d.dst.Bounds().Dy() != h {
		d.dst = image.NewRGBA(image.Rect(0, 0, w, h))
	}
	pix, stride := d.dst.Pix, d.dst.Stride
	split := bsmKind(string(data[:4]), data[12], 0) == bsm4Split
	guided := color && !d.GlyphsOnly && (bsm3GuidedChroma || string(data[:4]) == bsm4Magic && guideSplit(d.bsm3[0]))
	if !guided {
		// One pass from the planes: grain into them, then RGB.
		if d.GlyphsOnly {
			color = false
		}
		if split {
			d.addFilmGrainPlanes(d.bsm3[0], d.bsm3[1], d.bsm3[2], &d.bsm3[0].fg, color)
		}
		if d.yccWanted && !d.bsm4Overlays() {
			// DecodeNative: the planes as they are.
			cb, cr := d.greyChroma(w*h), d.greyChroma(w*h)
			if color {
				cb, cr = d.bsm3[1].rec[:w*h], d.bsm3[2].rec[:w*h]
			}
			d.setYCCCells(d.bsm3[0].rec[:w*h], cb, cr, w, w, h)
			return d.dst, nil
		}
		parallelRows(d.Parallel, w, h, func(y0, y1 int) {
			for y := y0; y < y1; y++ {
				row := pix[y*stride : y*stride+w*4]
				ys := d.bsm3[0].rec[y*w : (y+1)*w]
				if !color {
					for x, v := range ys {
						p := row[x*4 : x*4+4 : x*4+4]
						p[0], p[1], p[2], p[3] = v, v, v, 255
					}
					continue
				}
				ycc2rgba(ys, d.bsm3[1].rec[y*w:(y+1)*w], d.bsm3[2].rec[y*w:(y+1)*w], row)
			}
		})
		if c := d.bsm3[0].curves; c != nil && !d.GlyphsOnly {
			if err := drawCurves(c, pix, stride, w, h, crvRef, d.CurveIter, d.CurveBand, d.Parallel, d.curvePathsFor()); err != nil {
				return nil, err
			}
		}
		if d.ShowVertices && len(d.bsm3[0].blocks) != 0 {
			d.drawVertices(pix, stride, w, h)
		}
		d.pasteCCRGB(pix, stride, w, h)
		if d.BlockMap {
			d.BlockMapImg = d.blockMap(pix, stride, w, h)
		}
		return d.dst, nil
	}
	parallelRows(d.Parallel, w, h, func(y0, y1 int) {
		for y := y0; y < y1; y++ {
			// Guided chroma implies colour.
			planes2rgba(d.bsm3[0].rec[y*w:(y+1)*w], d.bsm3[1].rec[y*w:(y+1)*w], d.bsm3[2].rec[y*w:(y+1)*w], pix[y*stride:y*stride+w*4])
		}
	})
	if d.GlyphsOnly {
		color = false // luma only, as grey
	}
	out := d.guidedChromaOut(pix, stride, w, h)
	if out != nil && d.bsm3[0].cells != nil {
		// The block cells' chroma is coded per pixel: as decoded.
		keepCellChroma(out, d.bsm3[1].rec, d.bsm3[2].rec, d.bsm3[0].cells, w, h)
	}
	grain := split && d.bsm3[0].fg.on && bsm4FilmGrain > 0 && !d.NoGrain
	if out != nil && (!grain || color) {
		if grain {
			// The grain into the luma plane and the filtered chroma.
			d.addFilmGrainRows(d.bsm3[0], &d.bsm3[0].fg, true, 1, func(y int) (yr, cbr, crr []byte) {
				return d.bsm3[0].rec[y*w : (y+1)*w], out[2*y*w : 2*y*w+w], out[2*y*w+w : 2*y*w+2*w]
			})
		}
		if d.yccWanted && !d.bsm4Overlays() {
			// DecodeNative: the luma plane and the filtered chroma (its rows
			// Cb then Cr, 2w a row).
			d.setYCCCells(d.bsm3[0].rec[:w*h], out[:2*w*h], out[w:2*w*h], 2*w, w, h)
			return d.dst, nil
		}
		// RGB straight from the luma plane and the filtered chroma.
		parallelRows(d.Parallel, w, h, func(y0, y1 int) {
			for y := y0; y < y1; y++ {
				ycc2rgba(d.bsm3[0].rec[y*w:(y+1)*w], out[2*y*w:2*y*w+w], out[2*y*w+w:2*y*w+2*w], pix[y*stride:y*stride+w*4])
			}
		})
	} else {
		if out != nil {
			parallelRows(d.Parallel, w, h, func(y0, y1 int) {
				for y := y0; y < y1; y++ {
					row := pix[y*stride:]
					cb, cr := out[2*y*w:2*y*w+w], out[2*y*w+w:2*y*w+2*w]
					for x := 0; x < w; x++ {
						row[x*4+1], row[x*4+2] = cb[x], cr[x]
					}
				}
			})
		}
		if split {
			d.addFilmGrain(pix, stride, d.bsm3[0], &d.bsm3[0].fg, color)
		}
		parallelRows(d.Parallel, w, h, func(y0, y1 int) {
			ycbcrToRGB(pix, stride, w, y0, y1, color, color)
		})
	}
	if c := d.bsm3[0].curves; c != nil && !d.GlyphsOnly {
		if err := drawCurves(c, pix, stride, w, h, crvRef, d.CurveIter, d.CurveBand, d.Parallel, d.curvePathsFor()); err != nil {
			return nil, err
		}
	}
	d.pasteCCRGB(pix, stride, w, h)
	if d.BlockMap {
		d.BlockMapImg = d.blockMap(pix, stride, w, h)
	}
	return d.dst, nil
}

// curvePathsFor is where drawCurves leaves the curves' paths: the block
// map's (-blockmap), else nowhere.
func (d *Decoder) curvePathsFor() *[][][2]float64 {
	if !d.BlockMap {
		return nil
	}
	d.curvePaths = d.curvePaths[:0]
	return &d.curvePaths
}

// pasteCCRGB writes our cell colour coder's exact RGB cells over the image.
// bsm4Overlays reports whether a drawn BSM4 picture gets more drawn over
// its RGB (curves, -vertices, -blockmap): then DecodeNative hands over the
// RGBA. (The cells' exact colours go into the planes: setYCCCells.)
func (d *Decoder) bsm4Overlays() bool {
	l := d.bsm3[0]
	return l.curves != nil && !d.GlyphsOnly || d.ShowVertices || d.BlockMap
}

// setYCCCells hands over the planes y, cb, cr (cb and cr cStride a row) of
// a w x h picture as DecodeNative's, with our cell colour coder's exact
// RGB cells (pasteCCRGB's) in them as Y, Cb, Cr (rgba2ycc's rounding:
// within a level of their RGB). The planes are the decoder's (a video's
// reference): the cells go into a copy of them.
func (d *Decoder) setYCCCells(y, cb, cr []byte, cStride, w, h int) {
	l := d.bsm3[0]
	if l == nil || l.ccRGB[0] == nil || l.cells == nil || d.GlyphsOnly {
		d.setYCC(y, cb, cr, w, cStride, w, h)
		return
	}
	for k := range d.yccBuf {
		d.yccBuf[k] = grow(d.yccBuf[k], w*h)
	}
	yp, cbp, crp := d.yccBuf[0], d.yccBuf[1], d.yccBuf[2]
	copy(yp, y[:w*h])
	for r := 0; r < h; r++ {
		copy(cbp[r*w:(r+1)*w], cb[r*cStride:])
		copy(crp[r*w:(r+1)*w], cr[r*cStride:])
	}
	pasteCellYCC(yp, cbp, crp, l.ccRGB, l.cells, w, h, l.ccBorder)
	d.setYCC(yp, cbp, crp, w, w, w, h)
}

func (d *Decoder) pasteCCRGB(pix []byte, stride, w, h int) {
	l := d.bsm3[0]
	if l == nil || l.ccRGB[0] == nil || l.cells == nil || d.GlyphsOnly {
		return
	}
	pasteCellRGB(pix, stride, l.ccRGB, l.cells, w, h, l.ccBorder)
}

// drawVertices replaces the image by the vertex map of error-split luma: a
// black background and, at each junction (the pixel whose top-left corner
// it is, clamped to the image), its value in grey.
func (d *Decoder) drawVertices(pix []byte, stride, w, h int) {
	for y := 0; y < h; y++ {
		row := pix[y*stride : y*stride+w*4]
		for x := 0; x < w; x++ {
			row[x*4], row[x*4+1], row[x*4+2], row[x*4+3] = 0, 0, 0, 255
		}
	}
	for vy := 0; vy <= h; vy++ {
		for vx := 0; vx <= w; vx++ {
			v := d.bsm4Vertex[0][vy*(w+1)+vx]
			if v == 0 {
				continue
			}
			o := min(vy, h-1)*stride + min(vx, w-1)*4
			g := byte((int(v) - 1 + 32) / 64)
			pix[o], pix[o+1], pix[o+2] = g, g, g
		}
	}
}

var bsm3GuidedChroma = false

// bsm3Checksum covers the header fields and everything after the checksum.
func bsm3Checksum(data []byte) uint32 {
	return crc32.Update(crc32.ChecksumIEEE(data[4:20]), crc32.IEEETable, data[24:])
}

// bsmKind is the coder kind of a channel in a BSM3 or BSM4 image.
func bsmKind(magic string, flags byte, channel int) int {
	switch {
	case magic != bsm4Magic:
		return bsm3Plain
	case channel == 3:
		return bsm4Detail
	case channel > 0 && flags&16 != 0:
		return bsm4Split // experimental error-split chroma
	case channel > 0 || flags&4 != 0:
		return bsm4Chroma // chroma and the smooth luma layer
	case flags&2 != 0:
		return bsm4Glyph
	case flags&8 != 0:
		return bsm4Split
	}
	return bsm3Plain
}

// bsmSlots lists the channel slots of an image's layers in stream order.
func bsmSlots(flags byte) []int {
	switch {
	case flags&64 != 0:
		return []int{0} // joint chroma rides in the luma stream
	case flags&4 != 0 && flags&1 != 0:
		return []int{0, 3, 1, 2}
	case flags&4 != 0:
		return []int{0, 3}
	case flags&1 != 0:
		return []int{0, 1, 2}
	}
	return []int{0}
}

// addDetail adds a detail layer to the smooth luma layer.
func addDetail(smooth, detail *bsm3Channel, parallel bool) {
	z := int(detail.zero)
	parallelRows(parallel, smooth.w, smooth.h, func(y0, y1 int) {
		for i := y0 * smooth.w; i < y1*smooth.w; i++ {
			smooth.rec[i] = byte(max(0, min(255, int(smooth.rec[i])+int(detail.rec[i])-z)))
		}
	})
}
