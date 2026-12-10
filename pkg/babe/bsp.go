package babe

import (
	"encoding/binary"
	"fmt"
	"hash/crc32"
	"image"
	"math/bits"
	"sync"
)

// BSP1 stores a lossy split image. Luma is an error-split binary tree per
// 64x64 tile (bsp_split.go); with colour, Cb and Cr are coded in the same
// tree (joint chroma). The decoder aligns chroma edges with luma
// (guidedChroma).
//
// Layout (big-endian):
//
//	0  "BSP1"
//	4  width (4), 8 height (4)
//	12 flags (1): bit 0 chroma channels stored; bit 3 luma is an
//	   error-split tree (always set); bits 4 and 6 Cb and Cr in the luma
//	   tree (both set exactly when bit 0 is); bit 5 the current split
//	   decisions (clear: the older ones, Encoder.LegacySplit); bit 7
//	   palettes. Bits 1 and 2 (glyph-only and layered luma quadtrees) are
//	   retired and rejected.
//	13 level steps Y, Cb, Cr (3), 16 gradient steps Y, Cb, Cr (3)
//	19 bands (1)
//	20 CRC32 of bytes 4-19 and of every byte after this field (4)
//	24 the palettes of the channels that use them (bit 7), then the hybrid's
//	   block layer: a uvarint of its length times two (the low bit once
//	   flagged edge curves and must be 0), and its bytes. Then one 4-byte
//	   length per band and the bands' streams; with a single band there is
//	   one stream and no length.
//
// Bands are horizontal runs of tile rows with independent models, so they
// are coded in parallel. Context above a band's first row is unavailable.
const splitMagic = "BSP1"

const (
	bspTile       = 64
	bspLevels     = 7
	bspHeaderSize = 24
)

type bspChannel struct {
	blocks     []bspBlock   // error-split luma: the decoded filled blocks
	bandBlocks [][]bspBlock // reusable per-band decode storage
	cells      []uint64     // BSP1 luma: the block cells with their own chroma, by tile (nil: none)
	ccCells    bool         // the cells are coded by our cell colour coder: exact, no seams
	ccRGB      [3][]byte    // luma: their exact R, G, B (nil: coded in Y, Cb, Cr)
	ccBorder   bool         // luma: ccRGB also holds the part cells along the border
	hybData    []byte       // luma: the block layer as coded (-blockmap reads its blocks)
	hybPlanes  int          // luma: the planes the layer codes
	w, h       int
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
	copyVal  []byte // what the copies put there (the reference, moved)
	halfBuf  *halfPlanes
	half     *halfPlanes // the reference between the pixels (bsp_halfpel.go)
	copyID   []uint32    // the copy each pixel is of (its corner, 1+y*w+x; 0: none)
	copyMV   [][3]int8   // CopyLog: a copy's shift and offset, at its corner
	sourceMV [][3]int16  // copied pixels' source displacement and luma offset
	// Joint chroma at half resolution (sub 1): the channel holds a pixel
	// for each 2x2 of the luma, at its even corner (own, at); full is the
	// plane at the luma's resolution (the block layer's cells, then the
	// drawn picture: out), refUp the reference repeated to it (encoder).
	sub       uint
	lw, lh    int // the luma's size
	full, out []byte
	refUp     []byte
}

// own is the part of the luma's block (x, y, w, h) the channel holds:
// all of it, or at half resolution the pixels whose luma's even corner is
// inside (none for a block of a side of 1 at an odd place).
func (ch *bspChannel) own(x, y, w, h int) (int, int, int, int) {
	if ch.sub == 0 {
		return x, y, w, h
	}
	x0, y0 := (x+1)>>1, (y+1)>>1
	return x0, y0, (x+w+1)>>1 - x0, (y+h+1)>>1 - y0
}

// at is the index of the channel's pixel under the luma's pixel (x, y).
func (ch *bspChannel) at(x, y int) int {
	return (y>>ch.sub)*ch.w + x>>ch.sub
}

// subMV is a copy's shift in whole pixels of the luma (from quarter pixels
// with half): a half resolution channel moves by its half, in half pixels.
func (ch *bspChannel) subMV(mv [2]int) [2]int {
	if ch.half != nil {
		return [2]int{(mv[0] + 2) >> 2, (mv[1] + 2) >> 2}
	}
	return mv
}

// setSub sizes ch for joint chroma at half resolution of a w x h luma (or
// not, sub false: as newBSPChannel left it).
func (ch *bspChannel) setSub(sub bool, w, h int) {
	ch.sub, ch.lw, ch.lh = 0, w, h
	if sub {
		ch.sub = 1
	}
}

// chromaDims is the size of a joint chroma plane of a w x h image, at
// half resolution or not.
func chromaDims(w, h int, half bool) (int, int) {
	if half {
		return (w + 1) / 2, (h + 1) / 2
	}
	return w, h
}

// halfChromaAt reports whether the joint chroma of an image whose Cb level
// step is gstep is coded at half resolution: coarse chroma only
// (bspHalfChromaStep, q25 and below), finer chroma's detail (high
// qualities, screens' coloured lines) does not fit it.
func halfChromaAt(gstep int) bool { return gstep >= bspHalfChromaStep }

// bspHalfChromaStep is the least Cb level step coded at half resolution.
const bspHalfChromaStep = 2

// halfChromaFor is halfChromaAt for an image coded against the
// reference refCb (Cb; nil: none) of a w x h frame: a video frame keeps its
// reference's resolution (a refresh's raised quality would otherwise turn
// it to full and back, blurring the chroma each time), a key frame takes
// its step's.
func halfChromaFor(gstep int, refCb []byte, w, h int) bool {
	switch cw, ch := chromaDims(w, h, true); len(refCb) {
	case w * h:
		return false
	case cw * ch:
		return true
	}
	return halfChromaAt(gstep) // none (or of another frame's size)
}

// downCells puts the block cells' chroma of full (the luma's size, w x h)
// into the half resolution rec (cw wide): each 2x2's mean.
func downCells(rec, full []byte, cells []uint64, w, h, cw int) {
	tilesX := (w + bspTile - 1) / bspTile
	const n = bspTile / bspHybridSide
	for t, m := range cells {
		tx, ty := (t%tilesX)*bspTile, (t/tilesX)*bspTile
		for ; m != 0; m &= m - 1 {
			c := bits.TrailingZeros64(m)
			x, y := tx+(c%n)*bspHybridSide, ty+(c/n)*bspHybridSide
			x1, y1 := min(w, x+bspHybridSide), min(h, y+bspHybridSide)
			for yy := y; yy < y1; yy += 2 {
				for xx := x; xx < x1; xx += 2 {
					s, k := 0, 0
					for dy := 0; dy < 2 && yy+dy < y1; dy++ {
						for dx := 0; dx < 2 && xx+dx < x1; dx++ {
							s += int(full[(yy+dy)*w+xx+dx])
							k++
						}
					}
					rec[(yy>>1)*cw+xx>>1] = byte((s + k/2) / k)
				}
			}
		}
	}
}

// startFrame sets the channel's reference for the frame (nil: a picture
// alone), nothing copied yet.
func (ch *bspChannel) startFrame(ref []byte, n int, half, chroma bool) {
	ch.ref = nil
	ch.half = nil
	if ref != nil {
		ch.ref = ref[:n]
		if half {
			ch.half = &halfPlanes{chroma: chroma}
			if ch.halfBuf != nil {
				ch.half.p, ch.half.q = ch.halfBuf.p, ch.halfBuf.q // its buffers kept
			}
			ch.halfBuf = ch.half
		}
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

func newBSPChannel(w, h, step, gstep int, ch *bspChannel) *bspChannel {
	if ch == nil {
		ch = &bspChannel{}
	}
	ch.w, ch.h, ch.lv, ch.gl = w, h, newLevelMap(step), newLevelMap(gstep)
	ch.rec = grow(ch.rec, w*h)
	ch.size = grow(ch.size, w*h)
	ch.grain = grow(ch.grain, ((w+bspTile-1)/bspTile)*((h+bspTile-1)/bspTile))
	clear(ch.grain)
	ch.fg = filmGrain{tiles: grow(ch.fg.tiles, len(ch.grain))}
	clear(ch.fg.tiles)
	clear(ch.size)
	return ch
}

type bspModels struct {
	split    [bspLevels * 3]bitModel
	notFlat  [bspLevels]bitModel
	grad     [bspLevels]bitModel
	line     [bspLevels]bitModel
	side     [bspLevels * 2]bitModel
	zero     [3 * 5]bitModel
	sign     [3 * 5]bitModel
	mag      [3 * 5]uintModel
	con      [6]uintModel
	gzero    [4]bitModel
	gsign    [4]bitModel
	gmag     [4]uintModel
	dsign    [bspLevels]bitModel
	dmag     [bspLevels]uintModel
	bsplit   [bspSplitDepths * 3 * 4]bitModel
	bzero    [bspSplitDepths]bitModel
	bsign    [bspSplitDepths]bitModel
	bmag     [bspSplitDepths]uintModel
	bdir     [bspSplitDepths * 3]bitModel
	grain    uintModel
	bchere   [bspSplitDepths]bitModel
	hzero    [2][bspSplitDepths * 2]bitModel
	hsign    [2][bspSplitDepths * 2]bitModel
	hmag     [2][bspSplitDepths * 2]uintModel
	jzero    [2][bspSplitDepths * 2]bitModel
	jsign    [2][bspSplitDepths * 2]bitModel
	jmag     [2][bspSplitDepths * 2]uintModel
	pattern  [3 * 4 * 81]bitModel
	czero    [12]bitModel
	csign    [12]bitModel
	cmag     [12]uintModel
	btern    [bspSplitDepths]bitModel
	fgTile   [3]bitModel // film grain tile factor: high bit, low bit by high
	btcLeaf  [3]bitModel // two-tone leaf, by size class
	btcShift [1]bitModel // textured leaf: log2 cell side
	btcD     uintModel   // textured leaf: half difference in steps - 1
	btcMask  [9]bitModel // two-tone leaf: mask bit by left and top bits
	// Textured leaf mask bits (bspBTCCtx2) by the cell side and the left,
	// top, top-left and top-right cells (0, 1; 2: none), outside the mask
	// from the coded pixels there against the leaf's level. Last: the
	// priors index the models before them.
	btcMask2 [2][81]bitModel
	// Video: the block copies the reference. After every model the priors
	// (bsp_prior.go) index: a model put before them would shift them.
	bcopy [bspSplitDepths * 3]bitModel
	// Video: the tile's shifts of the reference (coded at its first copy):
	// how many, each one's x and y; a copy moved or not (by depth), by
	// which of them.
	bmvN    uintModel
	bmvZero [2]bitModel
	bmvSign [2]bitModel
	bmvMag  [2]uintModel
	bmvUse  [bspSplitDepths]bitModel
	bmvIdx  uintModel
	// A copy's luma moved by an offset (by depth), its sign and size.
	boff     [bspSplitDepths]bitModel
	boffSign [1]bitModel
	boffMag  uintModel
	// Hybrid block cells: the cell flags by left and top cells, luma
	// blocks' modes, levels, contrasts and mask bits by size class, chroma.
}

// bspModelsInit is a coder's models as they start (initBSPModels);
// newBSPModels copies it into models from bspModelsPool, so a frame of
// video does not allocate, clear and set some 40 KB a band anew.
var bspModelsInit = *initBSPModels()

var bspModelsPool sync.Pool

// newBSPModels is a coder's models as they start.
func newBSPModels() *bspModels {
	m, _ := bspModelsPool.Get().(*bspModels)
	if m == nil {
		m = new(bspModels)
	}
	*m = bspModelsInit
	return m
}

// releaseModels returns the coder's models to the pool once it is done
// (not while bspTrainHook is to read them).
func (c *bspCoder) releaseModels() {
	if c.m != nil && bspTrainHook == nil {
		bspModelsPool.Put(c.m)
		c.m = nil
	}
}

func initBSPModels() *bspModels {
	m := &bspModels{}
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

// bspCoder codes the nodes of one channel band.
type bspCoder struct {
	sc      *symCoder
	m       *bspModels
	ch      *bspChannel
	y0      int // first row of the band
	k       int
	lastIdx int
	block   [4096]byte
	// vert holds the band's lattice vertices, rows y0..y1 inclusive, as
	// sample value * 64 + 1 (0: not yet defined). Each band keeps its own,
	// so bands stay independent.
	vert []uint16
	y1   int
	// Error-split luma, encoder only: the source plane and the largest mean
	// squared error of a filled block.
	src, smooth    []byte
	splitT, splitD float64
	blocks         []bspBlock // decoded error-split leaves, in band order
	keepBlocks     bool       // encoding, the leaves kept as decoding (split video)
	splitPlan      *bspPlan
	optimizeSplit  bool
	ternSide8      bool    // the plan searches ternary splits of sides >= 8 only
	dirQ           int     // the direction table's quality bucket
	dirLimit       float64 // the direction table's least share of a searched cut
	dirMinArea     int     // and the least area of a node it decides for
	splitRate      float64
	joint          []*bspJoint // chroma coded in this tree
	tileX, tileY   int         // the current tile
	rects          *bspRectTable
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
	quarter        *quarterBuf           // decoder, video: a copy by quarter pixels (bsp_halfpel.go)
	tileStatic     bool                  // encoder, video: the tile copied whole, not planned
	copySums       []*[65 * 65]uint32    // encoder, video: luma's sums: the tile's, the reference's unmoved and by planMVs
	tileMVLists    [][][2]int            // encoder: planMVs made before coding, by tile
	tileMVs        [][2]int              // video: the tile's shifts as coded
	mvMap          []int                 // encoder: a plan's shift's place in tileMVs (-1: unused)
	mvCoded        bool                  // the tile's shifts are coded (at its first copy)
}

func newBSPCoder(sc *symCoder, ch *bspChannel, y0, y1 int) *bspCoder {
	return &bspCoder{sc: sc, m: newBSPModels(), ch: ch, y0: y0, y1: y1, lastIdx: ch.lv.kmax / 2}
}

// avail reports a decoded pixel of this band. Rows of other bands are never
// read: they are coded concurrently.
func (c *bspCoder) avail(x, y int) bool {
	ch := c.ch
	return x >= 0 && y >= c.y0 && x < ch.w && y < c.y1 && ch.size[y*ch.w+x] != 0
}

// codeTile codes (or decodes) the tile at (x, y).
func (c *bspCoder) codeTile(x, y int) error {
	statKind(statOther)
	c.tileX, c.tileY = x, y
	c.noisyCells = 0
	c.tileMVs, c.mvCoded = c.tileMVs[:0], false
	if c.noisyMasks != nil {
		c.noisyCells = c.noisyMasks[(y/bspTile)*((c.ch.w+bspTile-1)/bspTile)+x/bspTile]
	}
	if c.tilePlans != nil {
		c.tilePlan = c.tilePlans[(y/bspTile)*((c.ch.w+bspTile-1)/bspTile)+x/bspTile]
		c.tilePlanPos = 0
	} else if c.sc.e != nil && c.optimizeSplit {
		if c.splitPlan == nil {
			c.usePlan(getBSPPlan())
		}
		c.splitPlan.cur++
		c.tileX, c.tileY = x, y
		c.preparePlanStats(x, y)
		c.planSplit(x, y, bspTile, bspTile, 0, 0)
		if bspChromaInherit && len(c.joint) > 0 && !bspJointPlan {
			c.planChroma(x, y, bspTile, bspTile, 0)
		}
	}
	if c.sc.e != nil && c.hasPlan() && c.ch.ref != nil {
		c.plannedMVs((y/bspTile)*((c.ch.w+bspTile-1)/bspTile) + x/bspTile)
	}
	_, err := c.splitNode(x, y, bspTile, bspTile, 0, 0, splitSib{})
	if err == nil && c.grainOn {
		err = c.codeGrain(x, y)
	}
	if err == nil && c.fgOn {
		c.codeFilmGrainTile(x, y)
	}
	return err
}
func bspBands(w, h int) int {
	rows := (h + bspTile - 1) / bspTile
	return max(1, min(rows, min(16, w*h/(1<<19))))
}

func bspBandRows(h, bands, b int) (int, int) {
	rows := (h + bspTile - 1) / bspTile
	return rows * b / bands, rows * (b + 1) / bands
}

// unpackBSP decodes every band of data into chans: 0-2 hold Y, Cb and Cr.
func unpackBSP(data []byte, chans *[3]*bspChannel, parallel, half bool, refs ...[]byte) (w, h int, color bool, err error) {
	if len(data) < bspHeaderSize || string(data[:4]) != splitMagic {
		return 0, 0, false, fmt.Errorf("bsp: invalid header")
	}
	w, h = int(binary.BigEndian.Uint32(data[4:])), int(binary.BigEndian.Uint32(data[8:]))
	if err := checkImageSize(w, h); err != nil {
		return 0, 0, false, err
	}
	flags := data[12]
	// Luma an error-split tree (bit 3), with colour the joint tree (bits 4
	// and 6). The other trees (bits 1 and 2: glyph leaves, a smooth and a
	// detail layer; split chroma apart) were removed on 2026-12-10.
	if flags&(2|4) != 0 || flags&8 == 0 || flags&80 != 0 && flags&80 != 80 || flags&1 != 0 != (flags&80 == 80) {
		return 0, 0, false, fmt.Errorf("bsp: invalid or unsupported flags")
	}
	color = flags&1 != 0
	bands := int(data[19])
	// Encoders choose the bands by the expected stream (bspCodeLayer):
	// at least one, at most one per tile row and bspMaxBands.
	if bands < 1 || bands > min((h+bspTile-1)/bspTile, max(bspMaxBands, bspBands(w, h))) {
		return 0, 0, false, fmt.Errorf("bsp: invalid band count")
	}
	if bspChecksum(data) != binary.BigEndian.Uint32(data[20:]) {
		return 0, 0, false, fmt.Errorf("bsp: checksum mismatch")
	}
	slots := bspSlots(flags)
	nstreams := len(slots) * bands
	var steps [3]int
	for k := 0; k < 3; k++ {
		steps[k] = int(data[16+k])
	}
	use := paletteChans(flags, steps)
	var pals [3]*levelMap
	base := bspHeaderSize
	for k := 0; k < 3; k++ {
		if !use[k] {
			continue
		}
		n := paletteBytes(steps[k])
		if len(data) < base+n {
			return 0, 0, false, fmt.Errorf("bsp: truncated")
		}
		m := newPaletteMap(steps[k], unpackPalette(data[base:base+n], paletteLevels(steps[k])))
		pals[k] = &m
		base += n
	}
	// BSP1: the block layer of the hybrid (its length, 0: none).
	var hybData []byte
	v, k := binary.Uvarint(data[base:])
	n := v >> 1
	if k <= 0 || n > uint64(len(data)-base-k) {
		return 0, 0, false, fmt.Errorf("bsp: truncated")
	}
	base += k
	hybData = data[base : base+int(n)]
	base += int(n)
	if v&1 != 0 {
		// The low bit once flagged a section of edge curves (removed).
		return 0, 0, false, fmt.Errorf("bsp: edge curves are no longer supported")
	}
	var streams [][]byte
	if bands == 1 {
		streams = [][]byte{data[base:]}
	} else {
		pos := base + 4*nstreams
		if len(data) < pos {
			return 0, 0, false, fmt.Errorf("bsp: truncated")
		}
		streams = make([][]byte, nstreams)
		for i := range streams {
			n := uint64(binary.BigEndian.Uint32(data[base+4*i:]))
			if n > uint64(len(data)-pos) {
				return 0, 0, false, fmt.Errorf("bsp: truncated stream")
			}
			streams[i] = data[pos : pos+int(n)]
			pos += int(n)
		}
		if pos != len(data) {
			return 0, 0, false, fmt.Errorf("bsp: trailing data")
		}
	}
	for _, c := range slots {
		step, gstep := int(data[13+c]), int(data[16+c])
		if step < 1 || step > 128 || gstep < 1 || gstep > 128 {
			return 0, 0, false, fmt.Errorf("bsp: invalid step")
		}
		step = gstep // filled blocks use the finer step
		chans[c] = newBSPChannel(w, h, step, gstep, chans[c])
		chans[c].setSub(false, w, h)
		if c < 3 && pals[c] != nil {
			chans[c].lv = *pals[c]
		}
	}
	if flags&64 != 0 {
		for k := 1; k <= 2; k++ {
			gstep := int(data[16+k])
			if gstep < 1 || gstep > 128 {
				return 0, 0, false, fmt.Errorf("bsp: invalid step")
			}
			var refCb []byte
			if len(refs) > 1 {
				refCb = refs[1]
			}
			half := halfChromaFor(int(data[17]), refCb, w, h)
			cw, chh := chromaDims(w, h, half)
			chans[k] = newBSPChannel(cw, chh, gstep, gstep, chans[k])
			chans[k].setSub(half, w, h)
			if pals[k] != nil {
				chans[k].lv = *pals[k]
			}
		}
	}
	var masks []uint64
	if len(hybData) > 0 {
		if flags&8 == 0 {
			return 0, 0, false, fmt.Errorf("bsp: block layer without a split luma")
		}
		recs := [][]byte{nil}
		if flags&64 != 0 {
			recs = append(recs, nil, nil)
		}
		for k := range recs {
			recs[k] = chans[k].rec
			if chans[k].sub != 0 {
				chans[k].full = grow(chans[k].full, w*h)
				recs[k] = chans[k].full
			}
		}
		chans[0].ccRGB = [3][]byte{}
		if masks, err = decodeHybridLayerRGB(hybData, recs, w, h, parallel, &chans[0].ccRGB, nil); err != nil {
			return 0, 0, false, err
		}
		for k := 1; k < len(recs); k++ {
			if ch := chans[k]; ch.sub != 0 {
				downCells(ch.rec, ch.full, masks, w, h, ch.w)
			}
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
		n := chans[c].w * chans[c].h
		if c < len(refs) && refs[c] != nil {
			if len(refs[c]) < n {
				return 0, 0, false, fmt.Errorf("bsp: the reference is %d pixels, the plane %d", len(refs[c]), n)
			}
			ref = refs[c]
		}
		chans[c].startFrame(ref, n, half, c == 1 || c == 2)
	}
	errs := make([]error, nstreams)
	coders := make([]*bspCoder, nstreams)
	for c := 0; c < len(chans); c++ {
		if chans[c] == nil {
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
		r0, r1 := bspBandRows(h, bands, b)
		d := single
		if d == nil {
			d = newCtxDecoder(streams[i])
		}
		cd := newBSPCoder(&symCoder{d: d}, chans[c], r0*bspTile, min(h, r1*bspTile))
		coders[i] = cd
		// The band's block lists sized at once by its stream (a leaf takes
		// at least about two bits; at most a block a pixel): appending did
		// not grow and copy them (most of the decoder's allocations).
		own := streams[0] // a single band: one stream for every layer
		if single == nil {
			own = streams[i]
		}
		est := min(w*(min(h, r1*bspTile)-r0*bspTile), 4*len(own))
		cd.blocks = reserveBlocks(chans[c].bandBlocks[b], est)
		applyPrior(cd.m, chans[c].lv.step)
		cd.optimizeSplit = flags&32 != 0
		cd.grainOn = bspGrain > 0
		{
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
				cd.joint = append(cd.joint, &bspJoint{ch: chans[k], lastIdx: chans[k].lv.kmax / 2, blocks: reserveBlocks(chans[k].bandBlocks[b], est)})
			}
		}
		for ty := r0; ty < r1; ty++ {
			for tx := 0; tx*bspTile < w; tx++ {
				if err := cd.codeTile(tx*bspTile, ty*bspTile); err != nil {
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
	for si, c := range slots {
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
func reserveBlocks(b []bspBlock, n int) []bspBlock {
	if cap(b) < n {
		return make([]bspBlock, 0, n)
	}
	return b[:0]
}

// bandsTotal is the bands' blocks together: the luma's (k -1) or joint
// chroma k's.
func bandsTotal(coders []*bspCoder, k int) int {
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

// decodeBSP reconstructs a BSP1 image as RGBA.
// bspPlanesPixels is the largest image whose planes are drawn in parallel.
const bspPlanesPixels = 1 << 20

func (d *Decoder) decodeBSP(data []byte) (*image.RGBA, error) {
	w, h, color, err := d.bspDraw(data)
	if err != nil {
		return nil, err
	}
	return d.bspRGB(data, w, h, color)
}

// DecodePlanes decodes a lossy split image (BSP1) into copies of
// its Y, Cb and Cr planes as drawn, before the RGB stages (guided chroma,
// film grain): what a video coder keeps as its reference
// (cmd/babecam). Without colour Cb and Cr are 128.
func (d *Decoder) DecodePlanes(data []byte) (w, h int, y, cb, cr []byte, err error) {
	w, h, y, cb, cr, err = d.decodePlanes(data, func(n int) []byte { return make([]byte, n) })
	if err == nil && len(cb) != w*h {
		cb, cr = append([]byte(nil), d.chromaPlane(1)[:w*h]...), append([]byte(nil), d.chromaPlane(2)[:w*h]...)
	}
	return w, h, y, cb, cr, err
}

// decodePlanes is DecodePlanes, the planes in buf's slices (of n bytes).
func (d *Decoder) decodePlanes(data []byte, buf func(n int) []byte) (w, h int, y, cb, cr []byte, err error) {
	if len(data) < 4 || string(data[:4]) != splitMagic {
		return 0, 0, nil, nil, nil, fmt.Errorf("not a BSP1 image")
	}
	w, h, color, err := d.bspDraw(data)
	if err != nil {
		d.drawn = drawnPlanes{}
		return 0, 0, nil, nil, nil, err
	}
	d.drawn = drawnPlanes{data: data, w: w, h: h, color: color, ok: true}
	y = buf(w * h)
	copy(y, d.bspChans[0].rec[:w*h])
	// The chroma as the channels hold it (a video's references): at half
	// resolution, joint (DecodePlanes draws it up).
	n := w * h
	if color {
		n = d.bspChans[1].w * d.bspChans[1].h
	}
	cb, cr = buf(n), buf(n)
	if color {
		copy(cb, d.bspChans[1].rec[:n])
		copy(cr, d.bspChans[2].rec[:n])
	} else {
		for i := range cb {
			cb[i], cr[i] = 128, 128
		}
	}
	return w, h, y, cb, cr, nil
}

// drawCoded is decodePlanes of the image data e has just coded, drawn from
// the encoder's channels as it left them (Encoder.splitVideo keeps their
// leaves) instead of unpacked from data: split video's reference.
func (d *Decoder) drawCoded(e *Encoder, data []byte, buf func(n int) []byte) (w, h int, y, cb, cr []byte, err error) {
	if len(data) < bspHeaderSize || string(data[:4]) != splitMagic || e.bspChans[0] == nil {
		return d.decodePlanes(data, buf)
	}
	w, h = int(binary.BigEndian.Uint32(data[4:])), int(binary.BigEndian.Uint32(data[8:]))
	color := data[12]&1 != 0
	own := d.bspChans
	d.bspChans = e.bspChans
	defer func() { d.bspChans = own }()
	d.bspDrawUnpacked(data, w, h, color)
	d.drawn = drawnPlanes{} // Picture draws from the decoder's own
	y = buf(w * h)
	copy(y, d.bspChans[0].rec[:w*h])
	n := w * h
	if color {
		n = d.bspChans[1].w * d.bspChans[1].h
	}
	cb, cr = buf(n), buf(n)
	if color {
		copy(cb, d.bspChans[1].rec[:n])
		copy(cr, d.bspChans[2].rec[:n])
	} else {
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
	ok    bool
}

// Picture is the image DecodePlanes drew last, through the RGB stages
// (guided chroma, film grain) as Decode shows it: a frame of video
// shown as the picture would be, its planes (the next frame's reference)
// as they were. Once a frame: the stages work on the drawn planes.
func (d *Decoder) Picture() (*image.RGBA, error) {
	p := d.drawn
	d.drawn = drawnPlanes{}
	if !p.ok {
		return nil, fmt.Errorf("no planes drawn")
	}
	return d.bspRGB(p.data, p.w, p.h, p.color)
}

// bspDraw unpacks a BSP1 image and draws its planes
// (d.bspChans[k].rec): decoding up to the RGB stages.
func (d *Decoder) bspDraw(data []byte) (w, h int, color bool, err error) {
	w, h, color, err = unpackBSP(data, &d.bspChans, d.Parallel, d.refHalf, d.Ref[:]...)
	if err != nil {
		return 0, 0, false, err
	}
	d.bspDrawUnpacked(data, w, h, color)
	return w, h, color, nil
}

// bspDrawUnpacked draws the planes of d.bspChans as unpacked (or as the
// encoder left them, Encoder.splitVideo) from data's header.
func (d *Decoder) bspDrawUnpacked(data []byte, w, h int, color bool) {
	// The planes of a small image are drawn in parallel, each with its own
	// scratch (a large one's blocks are, one plane at a time: luma last,
	// its vertex map is the one -vertices shows).
	plane := func(c, s int) {
		if c == 0 || color {
			d.renderSplitCorners(d.bspChans[c], data[12]&32 != 0, s)
			if c > 0 && d.ChromaBlur >= 0 {
				// Coarse chroma levels leave coloured rectangles: blurred
				// by three quarters of the level step (up to 6).
				r := min(6, d.bspChans[c].lv.step*3/4)
				if d.ChromaBlur > 0 {
					r = d.ChromaBlur
				}
				ch := d.bspChans[c]
				if ch.sub != 0 {
					r = (r + 1) / 2 // its pixels twice as large
				}
				if r > 0 {
					var keep []byte
					if ch.ccCells && d.bspChans[0].cells != nil && ch.sub == 0 {
						// Our coder's cells are exact: their chroma stays.
						keep = append([]byte(nil), ch.rec[:ch.w*ch.h]...)
					}
					boxBlurPlane(ch.rec, ch.w, ch.h, r, d.Parallel)
					if keep != nil {
						keepCells(ch.rec, keep, d.bspChans[0].cells, ch.w, ch.h)
					}
				}
			}
		}
	}
	if d.Parallel && w*h <= bspPlanesPixels {
		runParallel(3, true, func(c int) { plane(c, c) })
	} else {
		for c := 2; c >= 0; c-- {
			plane(c, 0)
		}
	}
	if bspGrain > 0 {
		addGrain(d.bspChans[0])
	}
	// Copied blocks are the reference exactly: the drawing and the chroma
	// blur above must not move them, or a still picture would blur frame
	// after frame.
	for c := 0; c < 3; c++ {
		if ch := d.bspChans[c]; ch != nil && ch.ref != nil && len(ch.copied) >= ch.w*ch.h && (c == 0 || color) {
			for i, m := range ch.copied[:ch.w*ch.h] {
				if m != 0 {
					ch.rec[i] = ch.copyVal[i]
				}
			}
			if bspCopyDeblock {
				deblockCopies(ch)
			}
		}
	}
	// Joint chroma at half resolution: drawn up to the picture's, the
	// block cells' own chroma pasted back.
	for c := 1; c <= 2 && color; c++ {
		if ch := d.bspChans[c]; ch != nil && ch.sub != 0 {
			ch.out = grow(ch.out, w*h)
			upChroma(ch.out, ch.rec, w, h, ch.w, ch.h, d.Parallel)
			if cells := d.bspChans[0].cells; cells != nil && len(ch.full) >= w*h {
				keepCells(ch.out, ch.full, cells, w, h)
			}
		}
	}
}

// chromaPlane is chroma plane k as drawn, at the picture's resolution.
func (d *Decoder) chromaPlane(k int) []byte {
	if ch := d.bspChans[k]; ch.sub != 0 {
		return ch.out
	}
	return d.bspChans[k].rec
}

// bspRGB is the RGB stages of decoding a drawn BSP1 image.
func (d *Decoder) bspRGB(data []byte, w, h int, color bool) (*image.RGBA, error) {
	if d.dst == nil || d.dst.Bounds().Dx() != w || d.dst.Bounds().Dy() != h {
		d.dst = image.NewRGBA(image.Rect(0, 0, w, h))
	}
	pix, stride := d.dst.Pix, d.dst.Stride
	guided := color && !d.GlyphsOnly && guideSplit(d.bspChans[0])
	if !guided {
		// One pass from the planes: grain into them, then RGB.
		if d.GlyphsOnly {
			color = false
		}
		d.addFilmGrainPlanes(d.bspChans[0], d.bspChans[1], d.bspChans[2], &d.bspChans[0].fg, color)
		if d.yccWanted && !d.bspOverlays() {
			// DecodeNative: the planes as they are.
			cb, cr := d.greyChroma(w*h), d.greyChroma(w*h)
			if color {
				cb, cr = d.chromaPlane(1)[:w*h], d.chromaPlane(2)[:w*h]
			}
			d.setYCCCells(d.bspChans[0].rec[:w*h], cb, cr, w, w, h)
			return d.dst, nil
		}
		parallelRows(d.Parallel, w, h, func(y0, y1 int) {
			for y := y0; y < y1; y++ {
				row := pix[y*stride : y*stride+w*4]
				ys := d.bspChans[0].rec[y*w : (y+1)*w]
				if !color {
					for x, v := range ys {
						p := row[x*4 : x*4+4 : x*4+4]
						p[0], p[1], p[2], p[3] = v, v, v, 255
					}
					continue
				}
				ycc2rgba(ys, d.chromaPlane(1)[y*w:(y+1)*w], d.chromaPlane(2)[y*w:(y+1)*w], row)
			}
		})
		if d.ShowVertices && len(d.bspChans[0].blocks) != 0 {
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
			planes2rgba(d.bspChans[0].rec[y*w:(y+1)*w], d.chromaPlane(1)[y*w:(y+1)*w], d.chromaPlane(2)[y*w:(y+1)*w], pix[y*stride:y*stride+w*4])
		}
	})
	if d.GlyphsOnly {
		color = false // luma only, as grey
	}
	out := d.guidedChromaOut(pix, stride, w, h)
	if out != nil && d.bspChans[0].cells != nil {
		// The block cells' chroma is coded per pixel: as decoded.
		keepCellChroma(out, d.chromaPlane(1), d.chromaPlane(2), d.bspChans[0].cells, w, h)
	}
	grain := d.bspChans[0].fg.on && bspFilmGrain > 0 && !d.NoGrain
	if out != nil && (!grain || color) {
		if grain {
			// The grain into the luma plane and the filtered chroma.
			d.addFilmGrainRows(d.bspChans[0], &d.bspChans[0].fg, true, 1, func(y int) (yr, cbr, crr []byte) {
				return d.bspChans[0].rec[y*w : (y+1)*w], out[2*y*w : 2*y*w+w], out[2*y*w+w : 2*y*w+2*w]
			})
		}
		if d.yccWanted && !d.bspOverlays() {
			// DecodeNative: the luma plane and the filtered chroma (its rows
			// Cb then Cr, 2w a row).
			d.setYCCCells(d.bspChans[0].rec[:w*h], out[:2*w*h], out[w:2*w*h], 2*w, w, h)
			return d.dst, nil
		}
		// RGB straight from the luma plane and the filtered chroma.
		parallelRows(d.Parallel, w, h, func(y0, y1 int) {
			for y := y0; y < y1; y++ {
				ycc2rgba(d.bspChans[0].rec[y*w:(y+1)*w], out[2*y*w:2*y*w+w], out[2*y*w+w:2*y*w+2*w], pix[y*stride:y*stride+w*4])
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
		d.addFilmGrain(pix, stride, d.bspChans[0], &d.bspChans[0].fg, color)
		parallelRows(d.Parallel, w, h, func(y0, y1 int) {
			ycbcrToRGB(pix, stride, w, y0, y1, color, color)
		})
	}
	d.pasteCCRGB(pix, stride, w, h)
	if d.BlockMap {
		d.BlockMapImg = d.blockMap(pix, stride, w, h)
	}
	return d.dst, nil
}

// pasteCCRGB writes our cell colour coder's exact RGB cells over the image.
// bspOverlays reports whether a drawn BSP1 picture gets more drawn over
// its RGB (-vertices, -blockmap): then DecodeNative hands over the
// RGBA. (The cells' exact colours go into the planes: setYCCCells.)
func (d *Decoder) bspOverlays() bool {
	return d.ShowVertices || d.BlockMap
}

// setYCCCells hands over the planes y, cb, cr (cb and cr cStride a row) of
// a w x h picture as DecodeNative's, with our cell colour coder's exact
// RGB cells (pasteCCRGB's) in them as Y, Cb, Cr (rgba2ycc's rounding:
// within a level of their RGB). The planes are the decoder's (a video's
// reference): the cells go into a copy of them.
func (d *Decoder) setYCCCells(y, cb, cr []byte, cStride, w, h int) {
	l := d.bspChans[0]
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
	l := d.bspChans[0]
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
			v := d.bspVertex[0][vy*(w+1)+vx]
			if v == 0 {
				continue
			}
			o := min(vy, h-1)*stride + min(vx, w-1)*4
			g := byte((int(v) - 1 + 32) / 64)
			pix[o], pix[o+1], pix[o+2] = g, g, g
		}
	}
}

// bspChecksum covers the header fields and everything after the checksum.
func bspChecksum(data []byte) uint32 {
	return crc32.Update(crc32.ChecksumIEEE(data[4:20]), crc32.IEEETable, data[24:])
}

// bspSlots lists the channel slots of an image's layers in stream order:
// the luma tree alone (with colour, Cb and Cr ride in it).
func bspSlots(flags byte) []int { return []int{0} }

// bspSplitChan reports whether channel c (0-2) is coded by the split tree:
// the luma, and Cb and Cr with colour (bit 4). Without colour the header
// keeps the chroma's plain steps.
func bspSplitChan(flags byte, c int) bool { return c == 0 || flags&16 != 0 }
