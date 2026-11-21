package classic

import (
	"bytes"
	"encoding/binary"
	"errors"
	"fmt"
	"image"
	"io"
	"math"
	"math/bits"

	"github.com/klauspost/compress/flate"
)

// Video with the classic mode (experimental, BabeCam's Classic (видео)
// above Say's cells). A keyframe is a picture of the classic mode alone. A
// change frame codes only the tiles (classicTile x classicTile pixels) that
// differ from the frame the decoder shows: a map of the changed tiles (one
// bit a tile, range coded, its context the tiles left and above), then
// those tiles side by side in reading order as one picture of the classic
// mode (an atlas as wide as the frame, its spare slots flat grey); the
// other tiles stay as they were. A frame with no changed tile is not sent.
//
// A tile changes when the mean colour difference from the frame shown
// (|dY| + |dCb| + |dCr| a pixel) of one of its 4x4 squares passes the hold (Encoder: the classic
// quality's luma step times ClassicVideoHold, in tenths), or half of it
// once the tile has stood classicVideoAge frames (a slow change is sent in
// the end).
//
// A changed tile may instead be a copy: the frame shown's pixels shifted by
// up to ClassicCopyReach (a moving head) from one of the last
// ClassicVideoRefs frames shown, its luma perhaps moved by an offset (the
// exposure), a few bits in the map.
//
// A frame: its type (classicVideoKey or classicVideoChange); a keyframe
// the picture; a change frame the map's length (uvarint), the map (tileMap),
// the atlas (absent when no tile is coded: all copies): a byte (atlasPlain
// or atlasDeflated) and the classic picture, as it is or deflated with the
// last atlas as its dictionary.
const (
	classicVideoKey    byte = 'k'
	classicVideoChange byte = 'c'
	classicTile             = 16
	classicVideoAge         = 8
)

// ClassicVideoFastSearch: the copies' coarse search (every other shift)
// compares every other row (call, hold 25: classic q12 1.83 -> 1.58 ms a
// frame, 490 -> 489 B; q50 2.75 -> 2.47 ms, 2185 -> 2198 B).
var ClassicVideoFastSearch = true

// ClassicVideoEdges: a tile beside one that changed is judged by its
// worst 4x4 square too, against the hold times ClassicVideoEdges tenths
// (0: not). On the call (hold 25): 0 / 10 / 20 / 40, classic q12 462 /
// 417 / 455 / 466 B a frame at 30.06 / 31.20 / 30.59 / 30.10 dB, q26 396 /
// 322 / 376 / 398 B at 30.21 / 31.35 / 30.62 / 30.16 dB; at 10 the tails
// of held tiles behind a moving head gone by eye (the tiles beside the
// motion go as copies early instead of standing until they cost a coded
// tile).
var ClassicVideoEdges = 10

// ClassicVideoAtlasDrop: the change frames' tiles are coded this many
// classic qualities below the keyframe's (motion hides the detail; a tile
// standing is sent again in the end by its age).
var ClassicVideoAtlasDrop = 0

// ClassicVideoHold is the change frames' hold in tenths of the luma step.
// On the call at classic q26 (BabeCam's Classic q50, a picture alone 4409
// B a frame): 10 took 3424 B a frame, 25 778 B, 40 487 B (with copies).
var ClassicVideoHold = 25

// ClassicVideoStats adds up the change frames' parts: tiles sent, the
// maps' bytes, the atlases' bytes.
var ClassicVideoStats struct{ Frames, Tiles, Copies, Map, Atlas int }

// ClassicVideoCopies: a changed tile may be the frame shown's pixels
// shifted by up to ClassicCopyReach (a moving head) instead of coded. On
// the call at classic q26 (reach 3): hold 25 1356 -> 778 B a frame, hold
// 40 910 -> 487 B (29 and 19 tiles a frame copied).
var ClassicVideoCopies = true

// Tried and dropped: a copy that misses with its difference (+128) coded
// in the atlas, when the miss was less than the tile's own detail: more
// bytes (call, hold 25: classic q12 759 -> 897 B a frame, q26 589 -> 823
// B), the differences no cheaper to the classic mode than the tiles.

// Tried and dropped too: a copy's shift as a bit for its neighbour's (the
// copy left's or above's), with the encoder taking the neighbour's shift
// when it passes: the map 3-5 B smaller, the atlas as much larger (call,
// classic q12 and q26, hold 25 and 40: 758 -> 757, 588 -> 587, 295 -> 305
// B a frame); alone (the best shift each) the neighbours' shifts differ.

// Tried and dropped: the atlas as the frame's rows (the rows with a coded
// tile, each tile across where it is, the gaps flat grey): 25-40% more
// bytes (call, hold 25: classic q12 758 -> 1033 B a frame, q26 588 -> 765,
// q50 3535 -> 4439), the grey costing more than the neighbours save.

// Tiles of 8 and 32 tried (call, hold 25 and 40, classic q12 and q26): 32
// fewer bytes (q12 hold 25 758 -> 616 B a frame) but as much worse, as a
// higher hold (16 gave the same quality in about 500 B); 8 more bytes for
// more quality, at equal quality about as 16 (the map four times longer).

// Tried and dropped: the camera's frames smoothed in time before the
// comparison and the atlas (a pixel within 6-16 of the smoothed one moving
// a quarter of the way): 0-3% fewer bytes for twice the coding time.

// ClassicCopyReach is the farthest a copied tile's pixels come from (the
// same on both sides: a shift is coded in classicShiftBits bits).
// On the call at classic q26 (hold 25 / 40, the search every other shift
// then around the best): 3 665 / 383 B a frame, 7 588 / 295 B (as all 225
// shifts: 579 / 294 B, twice the time), 10 584 / 287 B.
var ClassicCopyReach = 7

// A copy's shift is in quarter pixels (shiftUnit of them a step: 4 / the
// ClassicVideoSub steps a pixel); the map codes shift/shiftUnit, from
// -shiftReach() to shiftReach().
func shiftUnit() int { return 4 / ClassicVideoSub }

func shiftReach() int { return 4 * ClassicCopyReach / shiftUnit() }

func classicShiftBits() int { return bits.Len(uint(2 * shiftReach())) }

// ClassicVideoSub is a copy's steps a pixel: 1 whole pixels, 2 half, 4
// quarter (the pixels around weighted by nearness). On the call (hold 25 /
// 40): 1 -> 2, classic q12 716 / 269 -> 490 / 222 B a frame, q26 531 / 270
// -> 424 / 212, q50 3348 / 975 -> 2185 / 745, the quality 0.1-0.6 dB higher
// (the mean takes some noise); 2 -> 4 q12 and q26 within 1%, q50 2185 / 745
// -> 2040 / 735, the coding 15-25% longer.
var ClassicVideoSub = 2

// subAt is plane (w wide) at x + hx/4, y + hy/4 (hx, hy in quarter pixels),
// times 16 when round is false.
func subAt(plane []byte, w, x, y, hx, hy int, round bool) int {
	ix, iy := x+hx>>2, y+hy>>2
	fx, fy := hx&3, hy&3
	i := iy*w + ix
	if fx == 0 && fy == 0 {
		if round {
			return int(plane[i])
		}
		return 16 * int(plane[i])
	}
	bx, by := min(fx, 1), min(fy, 1)
	v := (4-fx)*(4-fy)*int(plane[i]) + fx*(4-fy)*int(plane[i+bx]) +
		(4-fx)*fy*int(plane[i+by*w]) + fx*fy*int(plane[i+by*w+bx])
	if round {
		return (v + 8) >> 4
	}
	return v
}

// subRow is subAt (rounded) for len(dst) pixels of row y from x0 on.
func subRow(dst, plane []byte, w, x0, y, hx, hy int) {
	ix, iy, fx, fy := hx>>2, hy>>2, hx&3, hy&3
	r := (y+iy)*w + x0 + ix
	n := len(dst)
	if fx == 0 && fy == 0 {
		copy(dst, plane[r:r+n])
		return
	}
	bx, by := min(fx, 1), min(fy, 1)
	w00, w01, w10, w11 := (4-fx)*(4-fy), fx*(4-fy), (4-fx)*fy, fx*fy
	a, b := plane[r:][:n], plane[r+bx:][:n]
	c, e := plane[r+by*w:][:n], plane[r+by*w+bx:][:n]
	for k := range dst {
		dst[k] = byte((w00*int(a[k]) + w01*int(b[k]) + w10*int(c[k]) + w11*int(e[k]) + 8) >> 4)
	}
}

// copyInside: a copy shifted by hx, hy (quarter pixels) of the rectangle
// x0-x1, y0-y1 takes pixels of a w x h frame only.
func copyInside(x0, y0, x1, y1, hx, hy, w, h int) bool {
	return x0+hx>>2 >= 0 && y0+hy>>2 >= 0 && x1-1+hx>>2+min(hx&3, 1) < w && y1-1+hy>>2+min(hy&3, 1) < h
}

// ClassicVideoDict: the atlas is deflated with the atlas before as its
// dictionary when that is smaller (the classic picture's header and
// tables, much the same each frame). On the call at classic q26: hold 25
// 779 -> 653 B a frame, hold 40 488 -> 374 B.
var ClassicVideoDict = true

// ClassicVideoEncoder codes frames as the classic mode's video.
type ClassicVideoEncoder struct {
	// Hold and Drop, when set, stand for ClassicVideoHold and
	// ClassicVideoAtlasDrop (EncodeLadder sets them).
	Hold, Drop int
	Enc        *Encoder
	dec        ClassicVideoDecoder // what the receiver shows
	forceKey   bool
	age        []uint16 // frames each tile has stood
	tiles      tileMap
	moved      []bool // this frame's tiles that changed
	near       []bool
	atlas      *image.YCbCr
	flate      videoFlate
}

// NewClassicVideoEncoder codes with enc (the classic mode: its ladder off).
func NewClassicVideoEncoder(enc *Encoder) *ClassicVideoEncoder {
	return &ClassicVideoEncoder{Enc: enc, dec: ClassicVideoDecoder{Dec: NewDecoder()}}
}

// ForceKeyframe makes the next frame a keyframe.
func (v *ClassicVideoEncoder) ForceKeyframe() { v.forceKey = true }

// Shown is the frame the receiver shows after the last frame coded.
func (v *ClassicVideoEncoder) Shown() *image.RGBA { return v.dec.shown }

// Encode codes frame at the classic mode's quality q (15-99); nil: nothing
// changed, nothing to send.
func (v *ClassicVideoEncoder) Encode(frame *image.YCbCr, q int) ([]byte, error) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	d := &v.dec
	if v.forceKey || d.shown == nil || d.w != w || d.h != h {
		v.forceKey = false
		b, err := v.Enc.encode(frame, q, false, v.Enc.ClassicChromaQ)
		if err != nil {
			return nil, err
		}
		out := append([]byte{classicVideoKey}, b...)
		if err := d.Decode(out); err != nil {
			return nil, err
		}
		v.age = make([]uint16, d.tilesW*d.tilesH)
		return out, nil
	}
	tw, th := d.tilesW, d.tilesH
	v.tiles.resize(tw * th)
	hold := ClassicVideoHold
	if v.Hold > 0 {
		hold = v.Hold
	}
	limit := classicScale(q).YStep * hold * 16 / 10 * (classicTile * classicTile / 16)
	// Which tiles changed: by their mean; and beside a tile that changed (a
	// moving head's edge), also by their worst 4x4 square (an edge that
	// moved a pixel or two, which the mean hides: tails of held tiles).
	if len(v.moved) != tw*th {
		v.moved = make([]bool, tw*th)
	}
	for i := range v.moved {
		l := limit
		if v.age[i] >= classicVideoAge {
			l /= 2
		}
		v.moved[i] = d.tileMean(frame, i%tw, i/tw, 0, 0) > l
	}
	if ClassicVideoEdges > 0 {
		sq := classicScale(q).YStep * hold * 16 / 10 * ClassicVideoEdges / 10 // a 4x4 square's
		near := append(v.near[:0], v.moved...)
		v.near = near
		for i, m := range near {
			if m {
				continue
			}
			x, y := i%tw, i/tw
			if (x > 0 && near[i-1]) || (x+1 < tw && near[i+1]) || (y > 0 && near[i-tw]) || (y+1 < th && near[i+tw]) {
				v.moved[i] = d.worstSquare(frame, x, y) > sq
			}
		}
	}
	coded, copies := 0, 0
	for ty := 0; ty < th; ty++ {
		for tx := 0; tx < tw; tx++ {
			i := ty*tw + tx
			l := limit
			if v.age[i] >= classicVideoAge {
				l /= 2
			}
			v.tiles.mode[i] = tileKeep
			switch {
			case !v.moved[i]:
				if v.age[i] < 1<<15 {
					v.age[i]++
				}
				continue
			case ClassicVideoCopies:
				// The newest frame kept first (it is the frame shown: not
				// itself unshifted), then the older ones.
				var dx, dy, off, ref int
				ok := false
				for r := range d.refs {
					p := &d.refs[r]
					dx, dy, ok = d.bestCopy(p, frame, tx, ty, l, r == 0)
					off, ref = 0, r
					if !ok && ClassicVideoOffsets {
						// The exposure changed: the best copy, or the tile
						// in place, with its luma moved.
						for _, s := range [][2]int{{dx, dy}, {0, 0}} {
							if o := d.lumaOffset(p, frame, tx, ty, s[0], s[1]); (o != 0 || r > 0) && d.tileMeanOff(p, frame, tx, ty, s[0], s[1], o) <= l {
								dx, dy, off, ok = s[0], s[1], o, true
								break
							}
						}
					}
					if ok {
						break
					}
				}
				if ok {
					v.tiles.mode[i], v.tiles.shift[i], v.tiles.off[i], v.tiles.ref[i] = tileCopy, [2]int8{int8(dx), int8(dy)}, int8(off), byte(ref)
					copies++
					v.age[i] = 0
					continue
				}
			}
			v.tiles.mode[i] = tileCode
			coded++
			v.age[i] = 0
		}
	}
	if coded+copies == 0 {
		return nil, nil
	}
	out := []byte{classicVideoChange}
	m := v.tiles.encode(tw)
	out = binary.AppendUvarint(out, uint64(len(m)))
	out = append(out, m...)
	var b []byte
	if coded > 0 {
		v.atlas = makeAtlas(v.atlas, frame, v.tiles.mode, tw, w, h)
		var err error
		if b, err = v.Enc.encode(v.atlas, max(0, q-max(v.Drop, ClassicVideoAtlasDrop)), false, v.Enc.ClassicChromaQ); err != nil {
			return nil, err
		}
		if z := v.flate.deflateDict(b, d.lastAtlas); ClassicVideoDict && len(d.lastAtlas) > 0 && len(z) < len(b) {
			out = append(out, atlasDeflated)
			out = append(out, z...)
			b = z
		} else {
			out = append(out, atlasPlain)
			out = append(out, b...)
		}
	}
	st := &ClassicVideoStats
	st.Frames, st.Tiles, st.Copies, st.Map, st.Atlas = st.Frames+1, st.Tiles+coded, st.Copies+copies, st.Map+len(m), st.Atlas+len(b)
	if err := d.Decode(out); err != nil {
		return nil, err
	}
	return out, nil
}

// videoPlanes is a frame shown in Y Cb Cr.
type videoPlanes struct{ y, cb, cr []byte }

// ClassicVideoRefs is how many frames shown copies may come from (the
// newest first; the same on both sides; at most 4). On the call (hold 25 /
// 40): 1 -> 4 frames, classic q12 738 / 273 -> 716 / 269 B a frame, q26
// 559 / 283 -> 531 / 270, q50 3443 / 1030 -> 3348 / 975, the coding up to
// 1.9 times as long (each frame searched).
var ClassicVideoRefs = 4

// classicVideoLadder is the video's quality in steps of 5 (0-100): the
// classic quality, the hold (tenths of its luma step) and the change
// tiles' quality drop. From the call (classic q 0-99 x hold 1-5 steps x
// drop 0/15/30): the best quality for its bytes, the steps about even in
// bytes, 17 B a frame (19 dB) to 45 KB (56 dB).
var classicVideoLadder = [21][3]int{{0, 50, 0}, {0, 35, 0}, {0, 25, 0}, {0, 20, 0}, {15, 50, 0}, {20, 50, 15}, {15, 35, 0},
	{5, 35, 0}, {35, 50, 15}, {26, 20, 0}, {40, 35, 15}, {26, 15, 0}, {45, 25, 15}, {70, 50, 15}, {65, 20, 15}, {50, 15, 0},
	{70, 10, 15}, {70, 20, 0}, {95, 25, 15}, {90, 10, 0}, {95, 10, 0}}

// ClassicVideoLadder is the classic quality, hold and drop of the video's
// quality q (0-100, the nearest step of 5).
func ClassicVideoLadder(q int) (classicQ, hold, drop int) {
	l := classicVideoLadder[(max(0, min(100, q))+2)/5]
	return l[0], l[1], l[2]
}

// EncodeLadder is Encode at the video's quality q (ClassicVideoLadder).
func (v *ClassicVideoEncoder) EncodeLadder(frame *image.YCbCr, q int) ([]byte, error) {
	cq, hold, drop := ClassicVideoLadder(q)
	v.Hold, v.Drop = hold, drop
	return v.Encode(frame, cq)
}

// ClassicVideoDecoder decodes the classic mode's video.
type ClassicVideoDecoder struct {
	Dec            *Decoder
	shown          *image.RGBA
	y, cb, cr      []byte // the frame shown in Y Cb Cr (the encoder's: what changed)
	w, h           int
	tilesW, tilesH int
	tiles          tileMap
	refs           []videoPlanes // the frames shown copies come from, the newest first
	lastAtlas      []byte        // the last atlas (the classic picture), the next one's dictionary
	flate          videoFlate
}

// NewClassicVideoDecoder decodes with dec.
func NewClassicVideoDecoder(dec *Decoder) *ClassicVideoDecoder {
	return &ClassicVideoDecoder{Dec: dec}
}

// Picture is the frame shown (kept: the next change frame draws over it).
func (d *ClassicVideoDecoder) Picture() *image.RGBA { return d.shown }

// errClassicVideoNoKey: a change frame before any keyframe.
var errClassicVideoNoKey = errors.New("classic video: a change frame without a keyframe before")

// Decode decodes a frame over the one shown.
func (d *ClassicVideoDecoder) Decode(data []byte) error {
	if len(data) < 1 {
		return io.ErrUnexpectedEOF
	}
	// The frames are references and the atlases unrelated tiles side by
	// side: the chroma as decoded (classic_chroma_blur.go).
	keep := d.Dec.ClassicChromaBlur
	d.Dec.ClassicChromaBlur = -1
	defer func() { d.Dec.ClassicChromaBlur = keep }()
	switch data[0] {
	case classicVideoKey:
		im, err := d.Dec.Decode(data[1:], false)
		if err != nil {
			return err
		}
		d.w, d.h = im.Rect.Dx(), im.Rect.Dy()
		d.tilesW, d.tilesH = (d.w+classicTile-1)/classicTile, (d.h+classicTile-1)/classicTile
		// The decoder's picture may be its own buffer, used again.
		d.shown = &image.RGBA{Pix: append([]byte(nil), im.Pix...), Stride: im.Stride, Rect: im.Rect}
		d.y, d.cb, d.cr = make([]byte, d.w*d.h), make([]byte, d.w*d.h), make([]byte, d.w*d.h)
		d.toYCbCr(0, 0, d.w, d.h)
		d.lastAtlas = append(d.lastAtlas[:0], data[1:]...)
		d.refs = d.refs[:0]
		d.pushRef()
		return nil
	case classicVideoChange:
		if d.shown == nil {
			return errClassicVideoNoKey
		}
		n, k := binary.Uvarint(data[1:])
		if k <= 0 || uint64(len(data)-1-k) < n {
			return fmt.Errorf("classic video: a bad tile map")
		}
		m := data[1+k : 1+k+int(n)]
		tw, th := d.tilesW, d.tilesH
		d.tiles.resize(tw * th)
		if err := d.tiles.decode(m, tw); err != nil {
			return err
		}
		var im *image.RGBA
		if rest := data[1+k+int(n):]; len(rest) > 0 {
			pic := rest[1:]
			switch rest[0] {
			case atlasPlain:
			case atlasDeflated:
				var err error
				if pic, err = d.flate.inflateDict(pic, d.lastAtlas); err != nil {
					return err
				}
			default:
				return fmt.Errorf("classic video: unknown atlas coding %d", rest[0])
			}
			var err error
			if im, err = d.Dec.Decode(pic, false); err != nil {
				return err
			}
			d.lastAtlas = append(d.lastAtlas[:0], pic...)
		}
		// Copies take the frames as they were before this one's tiles.
		slot := 0
		for i, mode := range d.tiles.mode {
			if mode == tileKeep {
				continue
			}
			x0, y0 := (i%tw)*classicTile, (i/tw)*classicTile
			x1, y1 := min(d.w, x0+classicTile), min(d.h, y0+classicTile)
			if mode == tileCopy {
				dx, dy := int(d.tiles.shift[i][0]), int(d.tiles.shift[i][1])
				if !copyInside(x0, y0, x1, y1, dx, dy, d.w, d.h) {
					return fmt.Errorf("classic video: a copy from outside the frame")
				}
				off, ref := int(d.tiles.off[i]), int(d.tiles.ref[i])
				if dx == 0 && dy == 0 && off == 0 && ref == 0 {
					return fmt.Errorf("classic video: a copy of itself")
				}
				if ref >= len(d.refs) {
					return fmt.Errorf("classic video: a copy from a frame not kept")
				}
				d.copyFrom(&d.refs[ref], x0, y0, x1, y1, dx, dy, off)
				continue
			} else {
				if im == nil {
					return fmt.Errorf("classic video: coded tiles without an atlas")
				}
				sx, sy := (slot%tw)*classicTile, (slot/tw)*classicTile
				if sx+classicTile > im.Rect.Dx() || sy+classicTile > im.Rect.Dy() {
					return fmt.Errorf("classic video: the atlas is too small")
				}
				for y := y0; y < y1; y++ {
					copy(d.shown.Pix[y*d.shown.Stride+4*x0:y*d.shown.Stride+4*x1],
						im.Pix[(sy+y-y0)*im.Stride+4*sx:])
				}
				slot++
			}
			d.toYCbCr(x0, y0, x1, y1)
		}
		_ = th
		d.pushRef()
		return nil
	}
	return fmt.Errorf("classic video: unknown frame type %q", data[0])
}

// pushRef keeps the frame shown as the newest frame copies come from.
func (d *ClassicVideoDecoder) pushRef() {
	n := max(1, ClassicVideoRefs)
	var p videoPlanes
	if len(d.refs) == n {
		p = d.refs[n-1] // its buffers again
		d.refs = d.refs[:n-1]
	}
	p.y, p.cb, p.cr = append(p.y[:0], d.y...), append(p.cb[:0], d.cb...), append(p.cr[:0], d.cr...)
	d.refs = append([]videoPlanes{p}, d.refs...)
}

// shownPlanes is the frame shown now.
func (d *ClassicVideoDecoder) shownPlanes() *videoPlanes {
	return &videoPlanes{d.y, d.cb, d.cr}
}

// copyFrom draws a copy from a kept frame's planes shifted by dx, dy
// quarter pixels, its luma plus off.
func (d *ClassicVideoDecoder) copyFrom(p *videoPlanes, x0, y0, x1, y1, dx, dy, off int) {
	n := x1 - x0
	for y := y0; y < y1; y++ {
		out := d.shown.Pix[y*d.shown.Stride:]
		i0 := y*d.w + x0
		ry, rcb, rcr := d.y[i0:i0+n], d.cb[i0:i0+n], d.cr[i0:i0+n]
		subRow(ry, p.y, d.w, x0, y, dx, dy)
		subRow(rcb, p.cb, d.w, x0, y, dx, dy)
		subRow(rcr, p.cr, d.w, x0, y, dx, dy)
		if off != 0 {
			for k, v := range ry {
				ry[k] = videoClamp(int(v) + off)
			}
		}
		ycc2rgba(ry, rcb, rcr, out[4*x0:])
	}
}

// toYCbCr brings the rectangle of the frame shown into d.y, d.cb, d.cr.
func (d *ClassicVideoDecoder) toYCbCr(x0, y0, x1, y1 int) {
	for y := y0; y < y1; y++ {
		i := y*d.w + x0
		rgba2ycc(d.shown.Pix[y*d.shown.Stride+4*x0:], d.y[i:i+x1-x0], d.cb[i:i+x1-x0], d.cr[i:i+x1-x0])
	}
}

// Tried and dropped: a tile judged changed by its worst 4x4 square instead
// of its mean (to catch an edge that moved a pixel or two, which leaves
// tails of held tiles behind a moving head): more tiles sent, more bytes.

// The atlas's coding in a change frame (a byte before it).
const (
	atlasPlain    byte = 0 // the classic picture
	atlasDeflated byte = 1 // deflated with the atlas before as dictionary
)

// videoFlate is a deflater and an inflater kept from frame to frame (their
// dictionary set anew each time: no allocation a frame).
type videoFlate struct {
	w    *flate.Writer
	r    io.ReadCloser
	z    bytes.Buffer
	in   bytes.Reader
	out  bytes.Buffer
	dict []byte
}

// deflateDict is b deflated with dict as its dictionary (valid until the
// next call).
func (f *videoFlate) deflateDict(b, dict []byte) []byte {
	f.z.Reset()
	if f.w == nil {
		f.w, _ = flate.NewWriterDict(&f.z, flate.BestCompression, dict)
	} else {
		f.w.ResetDict(&f.z, dict)
	}
	f.w.Write(b)
	f.w.Close()
	return f.z.Bytes()
}

// inflateDict is z inflated with dict as its dictionary (valid until the
// next call).
func (f *videoFlate) inflateDict(z, dict []byte) ([]byte, error) {
	f.in.Reset(z)
	// The dictionary copied: the reader keeps it while it reads.
	f.dict = append(f.dict[:0], dict...)
	if f.r == nil {
		f.r = flate.NewReaderDict(&f.in, f.dict)
	} else if err := f.r.(flate.Resetter).Reset(&f.in, f.dict); err != nil {
		return nil, err
	}
	f.out.Reset()
	if _, err := f.out.ReadFrom(io.LimitReader(f.r, maxPayloadSize)); err != nil {
		return nil, err
	}
	return f.out.Bytes(), nil
}

// Tried and dropped: whether a tile changed judged by every other row of
// it (no faster, 0.15-0.35 dB worse).

// worstSquare is the largest summed |dY| + |dCb| + |dCr| of a whole 4x4
// square of a tile of frame against the frame shown.
func (d *ClassicVideoDecoder) worstSquare(frame *image.YCbCr, tx, ty int) int {
	x0, y0 := tx*classicTile, ty*classicTile
	x1, y1 := min(d.w, x0+classicTile), min(d.h, y0+classicTile)
	worst := 0
	for sy := y0; sy+4 <= y1; sy += 4 {
		for sx := x0; sx+4 <= x1; sx += 4 {
			s := 0
			for y := sy; y < sy+4; y++ {
				for x := sx; x < sx+4; x++ {
					i, ci := y*d.w+x, frame.COffset(x, y)
					s += absInt(int(frame.Y[frame.YOffset(x, y)])-int(d.y[i])) + absInt(int(frame.Cb[ci])-int(d.cb[i])) +
						absInt(int(frame.Cr[ci])-int(d.cr[i]))
				}
			}
			worst = max(worst, s)
		}
	}
	return worst
}

// tileMean is the summed |dY| + |dCb| + |dCr| of a tile of frame against
// the frame shown (a part tile scaled up to a whole one).
func (d *ClassicVideoDecoder) tileMean(frame *image.YCbCr, tx, ty, dx, dy int) int {
	return d.tileMeanOff(d.shownPlanes(), frame, tx, ty, dx, dy, 0)
}

// tileMeanOff is tileMean against p shifted by dx, dy quarter pixels, its luma
// plus off (clamped).
func (d *ClassicVideoDecoder) tileMeanOff(p *videoPlanes, frame *image.YCbCr, tx, ty, dx, dy, off int) int {
	if dx&3 == 0 && dy&3 == 0 && frame.SubsampleRatio == image.YCbCrSubsampleRatio444 && frame.YStride == d.w && frame.CStride == d.w && frame.Rect.Min == (image.Point{}) {
		return d.tileMeanWhole(p, frame, tx, ty, dx>>2, dy>>2, off)
	}
	x0, y0 := tx*classicTile, ty*classicTile
	x1, y1 := min(d.w, x0+classicTile), min(d.h, y0+classicTile)
	n := x1 - x0
	var by, bcb, bcr [64]byte // a row of p shifted (tiles are at most 64 across)
	ry, rcb, rcr := by[:n], bcb[:n], bcr[:n]
	s := 0
	for y := y0; y < y1; y++ {
		subRow(ry, p.y, d.w, x0, y, dx, dy)
		subRow(rcb, p.cb, d.w, x0, y, dx, dy)
		subRow(rcr, p.cr, d.w, x0, y, dx, dy)
		for k := range ry {
			x := x0 + k
			s += absInt(int(frame.Y[frame.YOffset(x, y)]) - int(videoClamp(int(ry[k])+off)))
			ci := frame.COffset(x, y)
			s += absInt(int(frame.Cb[ci]) - int(rcb[k]))
			s += absInt(int(frame.Cr[ci]) - int(rcr[k]))
		}
	}
	return s * classicTile * classicTile / ((x1 - x0) * (y1 - y0))
}

// tileMeanWhole is tileMeanOff for a whole-pixel shift (dx, dy pixels) of a
// 4:4:4 frame as wide as the planes, on the slices directly.
func (d *ClassicVideoDecoder) tileMeanWhole(p *videoPlanes, frame *image.YCbCr, tx, ty, dx, dy, off int) int {
	x0, y0 := tx*classicTile, ty*classicTile
	x1, y1 := min(d.w, x0+classicTile), min(d.h, y0+classicTile)
	n, s := x1-x0, 0
	if off == 0 && n%16 == 0 && n <= 64 {
		// Whole rows of 16: the SIMD sums (sadRows).
		o, r := y0*d.w+x0, (y0+dy)*d.w+x0+dx
		s = sadRows(frame.Y[o:], p.y[r:], d.w, n, y1-y0) + sadRows(frame.Cb[o:], p.cb[r:], d.w, n, y1-y0) +
			sadRows(frame.Cr[o:], p.cr[r:], d.w, n, y1-y0)
		return s * classicTile * classicTile / ((x1 - x0) * (y1 - y0))
	}
	for y := y0; y < y1; y++ {
		o, r := y*d.w+x0, (y+dy)*d.w+x0+dx
		fy, fcb, fcr := frame.Y[o:o+n], frame.Cb[o:o+n], frame.Cr[o:o+n]
		py, pcb, pcr := p.y[r:r+n], p.cb[r:r+n], p.cr[r:r+n]
		if off == 0 {
			for x := range fy {
				s += absInt(int(fy[x])-int(py[x])) + absInt(int(fcb[x])-int(pcb[x])) + absInt(int(fcr[x])-int(pcr[x]))
			}
			continue
		}
		for x := range fy {
			s += absInt(int(fy[x])-int(videoClamp(int(py[x])+off))) + absInt(int(fcb[x])-int(pcb[x])) + absInt(int(fcr[x])-int(pcr[x]))
		}
	}
	return s * classicTile * classicTile / ((x1 - x0) * (y1 - y0))
}

// lumaOffset is the mean luma of a tile of frame less the frame shown's
// shifted, rounded to an even number within the offsets a copy codes.
func (d *ClassicVideoDecoder) lumaOffset(p *videoPlanes, frame *image.YCbCr, tx, ty, dx, dy int) int {
	x0, y0 := tx*classicTile, ty*classicTile
	x1, y1 := min(d.w, x0+classicTile), min(d.h, y0+classicTile)
	s := 0
	for y := y0; y < y1; y++ {
		if dx&3 == 0 && dy&3 == 0 {
			// A whole-pixel shift: the rows directly.
			fy := frame.Y[frame.YOffset(x0, y):][:x1-x0]
			py := p.y[(y+dy>>2)*d.w+x0+dx>>2:][:x1-x0]
			for x := range fy {
				s += int(fy[x]) - int(py[x])
			}
			continue
		}
		for x := x0; x < x1; x++ {
			s += int(frame.Y[frame.YOffset(x, y)]) - subAt(p.y, d.w, x, y, dx, dy, true)
		}
	}
	n := (x1 - x0) * (y1 - y0)
	o := int(math.Round(float64(s)/float64(n)/2)) * 2
	return max(-copyOffsetMax, min(copyOffsetMax-2, o))
}

// videoClamp is v within 0-255.
func videoClamp(v int) byte { return byte(max(0, min(255, v))) }

// makeAtlas lays the changed tiles of frame side by side in reading order,
// tw slots a row (the frame's tiles across), a part tile's missing pixels
// its edge's, the spare slots flat grey.
func makeAtlas(a *image.YCbCr, frame *image.YCbCr, modes []byte, tw, w, h int) *image.YCbCr {
	n := 0
	for _, m := range modes {
		if m == tileCode {
			n++
		}
	}
	aw, ah := min(n, tw)*classicTile, (n+tw-1)/tw*classicTile
	// The planes kept from atlas to atlas (their size changes each frame).
	if a == nil || cap(a.Y) < aw*ah {
		a = image.NewYCbCr(image.Rect(0, 0, aw, ah), image.YCbCrSubsampleRatio444)
	}
	a.Y, a.Cb, a.Cr = a.Y[:aw*ah], a.Cb[:aw*ah], a.Cr[:aw*ah]
	a.YStride, a.CStride, a.Rect = aw, aw, image.Rect(0, 0, aw, ah)
	for i := range a.Y {
		a.Y[i], a.Cb[i], a.Cr[i] = 128, 128, 128
	}
	slot := 0
	for i, m := range modes {
		if m != tileCode {
			continue
		}
		sx, sy := (slot%tw)*classicTile, (slot/tw)*classicTile
		x0, y0 := (i%tw)*classicTile, (i/tw)*classicTile
		for y := 0; y < classicTile; y++ {
			fy := min(h-1, y0+y)
			for x := 0; x < classicTile; x++ {
				fx := min(w-1, x0+x)
				o := (sy+y)*aw + sx + x
				ci := frame.COffset(fx, fy)
				a.Y[o], a.Cb[o], a.Cr[o] = frame.Y[frame.YOffset(fx, fy)], frame.Cb[ci], frame.Cr[ci]
			}
		}
		slot++
	}
	return a
}

// bestCopy is the shift (within ClassicCopyReach, not 0, the source
// inside the frame) whose pixels of the frame shown match the tile of
// frame best by luma (every other shift, then the eight around the best
// one, then the half and quarter pixels around that: in quarter pixels), if its
// colour difference (as the hold's) is within limit.
func (d *ClassicVideoDecoder) bestCopy(p *videoPlanes, frame *image.YCbCr, tx, ty, limit int, self bool) (int, int, bool) {
	x0, y0 := tx*classicTile, ty*classicTile
	x1, y1 := min(d.w, x0+classicTile), min(d.h, y0+classicTile)
	n := x1 - x0
	whole := n%16 == 0 && n <= 64 && frame.SubsampleRatio == image.YCbCrSubsampleRatio444 && frame.YStride == d.w && frame.Rect.Min == (image.Point{})
	best, bx, by := -1, 0, 0
	// rows: every rows-th row (the coarse step every other one).
	rows := 1
	try := func(dx, dy int) {
		if self && dx == 0 && dy == 0 || dx < -ClassicCopyReach || dx > ClassicCopyReach || dy < -ClassicCopyReach || dy > ClassicCopyReach ||
			x0+dx < 0 || x1+dx > d.w || y0+dy < 0 || y1+dy > d.h {
			return
		}
		s := 0
		if whole {
			// The SIMD sums (sadRows): the same sum, no early stop.
			s = sadRows(frame.Y[y0*d.w+x0:], p.y[(y0+dy)*d.w+x0+dx:], rows*d.w, n, (y1-y0+rows-1)/rows)
		} else {
			for y := y0; y < y1 && (best < 0 || s < best); y += rows {
				src := frame.Y[frame.YOffset(x0, y):][:n]
				ref := p.y[(y+dy)*d.w+x0+dx:][:n]
				for x, v := range src {
					s += absInt(int(v) - int(ref[x]))
				}
			}
		}
		if best < 0 || s < best {
			best, bx, by = s, dx, dy
		}
	}
	// Every other shift first (by every other row), then the eight around
	// the best (by all).
	step := 2
	if ClassicCopyReach <= 2 {
		step = 1
	}
	if step > 1 && ClassicVideoFastSearch {
		rows = 2
	}
	for dy := -ClassicCopyReach; dy <= ClassicCopyReach; dy += step {
		for dx := -ClassicCopyReach; dx <= ClassicCopyReach; dx += step {
			try(dx, dy)
		}
	}
	if best < 0 {
		return 0, 0, false
	}
	if step > 1 {
		cx, cy := bx, by
		if rows > 1 {
			// The coarse best again by all rows, to compare with.
			rows, best = 1, -1
			try(cx, cy)
			if best < 0 {
				return 0, 0, false
			}
		}
		for dy := -1; dy <= 1; dy++ {
			for dx := -1; dx <= 1; dx++ {
				try(cx+dx, cy+dy)
			}
		}
	}
	// Then the eight half pixels around the best whole one, the eight
	// quarter pixels around the best half (as ClassicVideoSub allows).
	hx, hy := 4*bx, 4*by
	best16 := 16 * best
	for step := 2; step >= 4/ClassicVideoSub && step >= 1; step /= 2 {
		cx, cy := hx, hy
		for sy := -step; sy <= step; sy += step {
			for sx := -step; sx <= step; sx += step {
				ax, ay := cx+sx, cy+sy
				if sx == 0 && sy == 0 || self && ax == 0 && ay == 0 || absInt(ax) > 4*ClassicCopyReach || absInt(ay) > 4*ClassicCopyReach ||
					!copyInside(x0, y0, x1, y1, ax, ay, d.w, d.h) {
					continue
				}
				s := d.subSAD(p, frame, x0, y0, x1, y1, ax, ay, best16)
				if s < best16 {
					best16, hx, hy = s, ax, ay
				}
			}
		}
	}
	return hx, hy, d.tileMeanOff(p, frame, tx, ty, hx, hy, 0) <= limit
}

// subSAD is 16 times the luma error of the rectangle of frame against p
// shifted by ax, ay quarter pixels (weighted as subAt, unrounded), stopped
// once past stop: row by row on the slices.
func (d *ClassicVideoDecoder) subSAD(p *videoPlanes, frame *image.YCbCr, x0, y0, x1, y1, ax, ay, stop int) int {
	ix, iy, fx, fy := ax>>2, ay>>2, ax&3, ay&3
	bx, by := min(fx, 1), min(fy, 1)
	if fx|fy != 0 && fx|fy == fx&2|fy&2 && x1-x0 == 16 && frame.SubsampleRatio == image.YCbCrSubsampleRatio444 &&
		frame.YStride == d.w && frame.Rect.Min == (image.Point{}) {
		// Half pixels by NEON: 16|2s - a - b| = 8 |...|, 4 |4s - ...|.
		r := (y0+iy)*d.w + x0 + ix
		if v, ok := halfSAD16(frame.Y[y0*d.w+x0:], p.y[r:], d.w, y1-y0, bx, by); ok {
			if bx == 1 && by == 1 {
				return 4 * v
			}
			return 8 * v
		}
	}
	w00, w01, w10, w11 := (4-fx)*(4-fy), fx*(4-fy), (4-fx)*fy, fx*fy
	n, s := x1-x0, 0
	for y := y0; y < y1 && s < stop; y++ {
		src := frame.Y[frame.YOffset(x0, y):][:n]
		r := (y+iy)*d.w + x0 + ix
		a, b := p.y[r:][:n], p.y[r+bx:][:n]
		c, e := p.y[r+by*d.w:][:n], p.y[r+by*d.w+bx:][:n]
		for x, v := range src {
			s += absInt(16*int(v) - (w00*int(a[x]) + w01*int(b[x]) + w10*int(c[x]) + w11*int(e[x])))
		}
	}
	return s
}

// A tile of a change frame: kept, coded in the atlas, or copied from the
// frame shown shifted.
const (
	tileKeep byte = iota
	tileCode
	tileCopy
)

// tileMap is a change frame's tiles: each one's mode, a copy's shift and
// luma offset. Range coded: whether it changed (its context the tiles left
// and above), then whether a copy (its context the tile left), then a
// copy's shift across and down (each in shiftUnit quarter pixels, a value of 0
// to 2 shiftReach in
// classicShiftBits bits; first, with ClassicVideoRefs above 1, the kept
// frame it comes from in 2 bits), whether it has an offset, the offset (5
// bits, by twos from -copyOffsetMax; a copy in place has one).
type tileMap struct {
	mode  []byte
	shift [][2]int8
	off   []int8 // a copy's luma offset (even, -copyOffsetMax to copyOffsetMax-2)
	ref   []byte // the kept frame a copy comes from (0 the newest)
}

func (t *tileMap) resize(n int) {
	if len(t.mode) != n {
		t.mode, t.shift, t.off, t.ref = make([]byte, n), make([][2]int8, n), make([]int8, n), make([]byte, n)
	}
}

// copyOffsetMax bounds a copy's luma offset (coded in 5 bits, by twos).
const copyOffsetMax = 32

// ClassicVideoOffsets: a copy may add a luma offset (the camera's exposure
// changing), and copy in place with one. On the call (hold 25 / 40):
// classic q12 759 / 288 -> 737 / 274 B a frame, q26 589 / 296 -> 556 / 281,
// q50 3536 / 1103 -> 3443 / 1026.
var ClassicVideoOffsets = true

// tileModels are the map's probabilities.
type tileModels struct {
	changed [4]uint16
	copy    [2]uint16
	shift   [2][]uint16
	hasOff  uint16
	off     [32]uint16
	ref     [4]uint16
}

func newTileModels() *tileModels {
	m := new(tileModels)
	for i := range m.changed {
		m.changed[i] = 1024
	}
	for i := range m.copy {
		m.copy[i] = 1024
	}
	m.hasOff = 1024
	m.ref = [4]uint16{1024, 1024, 1024, 1024}
	for i := range m.off {
		m.off[i] = 1024
	}
	for k := range m.shift {
		m.shift[k] = make([]uint16, 1<<classicShiftBits())
		for i := range m.shift[k] {
			m.shift[k][i] = 1024
		}
	}
	return m
}

func (t *tileMap) ctx(i, tw int) (changed, copied int) {
	if i%tw > 0 && t.mode[i-1] != tileKeep {
		changed = 1
	}
	if i >= tw && t.mode[i-tw] != tileKeep {
		changed += 2
	}
	if i%tw > 0 && t.mode[i-1] == tileCopy {
		copied = 1
	}
	return changed, copied
}

func (t *tileMap) encode(tw int) []byte {
	e := rangeEncoder{span: ^uint32(0)}
	m := newTileModels()
	for i, mode := range t.mode {
		c, k := t.ctx(i, tw)
		e.bit(&m.changed[c], b2u(mode != tileKeep))
		if mode == tileKeep {
			continue
		}
		e.bit(&m.copy[k], b2u(mode == tileCopy))
		if mode != tileCopy {
			continue
		}
		if ClassicVideoRefs > 1 {
			v, node := int(t.ref[i]), 1
			for bit := 1; bit >= 0; bit-- {
				b := uint32(v>>bit) & 1
				e.bit(&m.ref[node], b)
				node = node*2 + int(b)
			}
		}
		for a := 0; a < 2; a++ {
			v, node := int(t.shift[i][a])/shiftUnit()+shiftReach(), 1
			for bit := classicShiftBits() - 1; bit >= 0; bit-- {
				b := uint32(v>>bit) & 1
				e.bit(&m.shift[a][node], b)
				node = node*2 + int(b)
			}
		}
		e.bit(&m.hasOff, b2u(t.off[i] != 0))
		if t.off[i] != 0 {
			v, node := (int(t.off[i])+copyOffsetMax)/2, 1
			for bit := 4; bit >= 0; bit-- {
				b := uint32(v>>bit) & 1
				e.bit(&m.off[node], b)
				node = node*2 + int(b)
			}
		}
	}
	for i := 0; i < 5; i++ {
		e.shift()
	}
	return e.out
}

// tileDecoder reads a rangeEncoder's bits.
type tileDecoder struct {
	span, code uint32
	src        []byte
	pos        int
	err        error
}

func (r *tileDecoder) bit(p *uint16) uint32 {
	bound := (r.span >> 11) * uint32(*p)
	var b uint32
	if r.code < bound {
		r.span = bound
		*p += (2048 - *p) >> 5
	} else {
		b = 1
		r.code -= bound
		r.span -= bound
		*p -= *p >> 5
	}
	if r.span < 1<<24 {
		if r.pos == len(r.src) {
			r.err = io.ErrUnexpectedEOF
			return 0
		}
		r.span <<= 8
		r.code = r.code<<8 | uint32(r.src[r.pos])
		r.pos++
	}
	return b
}

func (t *tileMap) decode(src []byte, tw int) error {
	if len(src) < 5 || src[0] != 0 {
		return fmt.Errorf("classic video: a bad tile map")
	}
	r := tileDecoder{span: ^uint32(0), src: src, pos: 5}
	for _, b := range src[:5] {
		r.code = r.code<<8 | uint32(b)
	}
	m := newTileModels()
	for i := range t.mode {
		c, k := t.ctx(i, tw)
		t.mode[i] = tileKeep
		if r.bit(&m.changed[c]) == 0 {
			continue
		}
		t.mode[i] = tileCode
		if r.bit(&m.copy[k]) == 0 {
			continue
		}
		t.mode[i] = tileCopy
		t.ref[i] = 0
		if ClassicVideoRefs > 1 {
			node := 1
			for bit := 0; bit < 2; bit++ {
				node = node*2 + int(r.bit(&m.ref[node]))
			}
			t.ref[i] = byte(node - 4)
		}
		for a := 0; a < 2; a++ {
			node, nb := 1, classicShiftBits()
			for bit := 0; bit < nb; bit++ {
				node = node*2 + int(r.bit(&m.shift[a][node]))
			}
			v := node - 1<<nb - shiftReach()
			if v < -shiftReach() || v > shiftReach() {
				return fmt.Errorf("classic video: a bad copy shift")
			}
			t.shift[i][a] = int8(v * shiftUnit())
		}
		t.off[i] = 0
		if r.bit(&m.hasOff) == 1 {
			node := 1
			for bit := 0; bit < 5; bit++ {
				node = node*2 + int(r.bit(&m.off[node]))
			}
			t.off[i] = int8((node-32)*2 - copyOffsetMax)
		}
		if r.err != nil {
			return r.err
		}
	}
	return r.err
}
