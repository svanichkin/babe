package babe

import (
	"encoding/binary"
	"fmt"
	"image"
	"math"
)

const blockVideoSubtiles byte = 's'
const subTileSize = blockTile / 2

type videoSubtile struct {
	mode  byte
	shift [2]int8
	off   int8
	ref   byte
}
type videoSubtiles [4]videoSubtile

// subError compares an 8x8 region and normalizes its SAD to a 16x16 tile.
func (d *BlockVideoDecoder) subError(p *videoPlanes, f *image.YCbCr, x0, y0, dx, dy, off int) int {
	sum := 0
	for y := y0; y < y0+subTileSize; y++ {
		if r, ok := rowAt(f, y); ok {
			for x := x0; x < x0+subTileSize; x++ {
				fy, fb, fr := r.at(x)
				sum += absInt(int(fy) - int(videoClamp(subAt(p.y, d.w, x, y, dx, dy, true)+off)))
				sum += absInt(int(fb) - subAt(p.cb, d.w, x, y, dx, dy, true))
				sum += absInt(int(fr) - subAt(p.cr, d.w, x, y, dx, dy, true))
			}
			continue
		}
		for x := x0; x < x0+subTileSize; x++ {
			ci := f.COffset(x, y)
			sum += absInt(int(f.Y[f.YOffset(x, y)]) - int(videoClamp(subAt(p.y, d.w, x, y, dx, dy, true)+off)))
			sum += absInt(int(f.Cb[ci]) - subAt(p.cb, d.w, x, y, dx, dy, true))
			sum += absInt(int(f.Cr[ci]) - subAt(p.cr, d.w, x, y, dx, dy, true))
		}
	}
	return sum * 4
}

func (d *BlockVideoDecoder) subWorst(p *videoPlanes, f *image.YCbCr, x0, y0 int) int {
	worst := 0
	for sy := y0; sy < y0+8; sy += 4 {
		for sx := x0; sx < x0+8; sx += 4 {
			sum := 0
			for y := sy; y < sy+4; y++ {
				if r, ok := rowAt(f, y); ok {
					for x := sx; x < sx+4; x++ {
						i := y*d.w + x
						fy, fb, fr := r.at(x)
						sum += absInt(int(fy)-int(p.y[i])) + absInt(int(fb)-int(p.cb[i])) + absInt(int(fr)-int(p.cr[i]))
					}
					continue
				}
				for x := sx; x < sx+4; x++ {
					i, ci := y*d.w+x, f.COffset(x, y)
					sum += absInt(int(f.Y[f.YOffset(x, y)])-int(p.y[i])) + absInt(int(f.Cb[ci])-int(p.cb[i])) + absInt(int(f.Cr[ci])-int(p.cr[i]))
				}
			}
			worst = max(worst, sum)
		}
	}
	return worst
}

func (d *BlockVideoDecoder) subOffset(p *videoPlanes, f *image.YCbCr, x0, y0, dx, dy int) int {
	sum := 0
	for y := y0; y < y0+subTileSize; y++ {
		for x := x0; x < x0+subTileSize; x++ {
			sum += int(f.Y[f.YOffset(x, y)]) - subAt(p.y, d.w, x, y, dx, dy, true)
		}
	}
	return max(-copyOffsetMax, min(copyOffsetMax-2, int(math.Round(float64(sum)/float64(subTileSize*subTileSize)/2))*2))
}

// subMotion finds a whole-pixel motion candidate, using luma as the existing
// tile search does. The caller validates it against all three channels.
func (d *BlockVideoDecoder) subMotion(p *videoPlanes, f *image.YCbCr, x0, y0 int, self bool) (int, int, bool) {
	best, bx, by := -1, 0, 0
	try := func(dx, dy int) {
		if absInt(dx) > BlockCopyReach || absInt(dy) > BlockCopyReach || self && dx == 0 && dy == 0 || !copyInside(x0, y0, x0+8, y0+8, dx*4, dy*4, d.w, d.h) {
			return
		}
		sum := 0
		for y := 0; y < 8; y += 2 {
			for x := 0; x < 8; x += 2 {
				sum += absInt(int(f.Y[f.YOffset(x0+x, y0+y)]) - int(p.y[(y0+y+dy)*d.w+x0+x+dx]))
			}
		}
		if best < 0 || sum < best {
			best, bx, by = sum, dx, dy
		}
	}
	for dy := -BlockCopyReach; dy <= BlockCopyReach; dy++ {
		for dx := -BlockCopyReach; dx <= BlockCopyReach; dx++ {
			try(dx, dy)
		}
	}
	if best < 0 {
		return 0, 0, false
	}
	return bx * 4, by * 4, true
}

// refineSubtiles tries 8x8 choices only where the 16x16 tile would be coded.
func (v *BlockVideoEncoder) refineSubtiles(frame *image.YCbCr, limit int, age []uint16) map[int]videoSubtiles {
	d := &v.dec
	tw := d.tilesW
	out := make(map[int]videoSubtiles)
	for i, mode := range v.tiles.mode {
		if mode != tileCode {
			continue
		}
		x0, y0 := (i%tw)*blockTile, (i/tw)*blockTile
		if x0+blockTile > d.w || y0+blockTile > d.h {
			continue
		}
		l := limit
		if age[i] >= blockVideoAge {
			l /= 2
		}
		var sub videoSubtiles
		useful := false
		changed := false
		for j := range 4 {
			x, y := x0+(j%2)*8, y0+(j/2)*8
			if d.subError(&v.source, frame, x, y, 0, 0, 0) <= l &&
				(BlockVideoEdges <= 0 || d.subWorst(&v.source, frame, x, y) <= l*BlockVideoEdges/160) {
				sub[j].mode = tileKeep
				useful = true
				continue
			}
			sub[j].mode = tileCode
			changed = true
			held := d.subError(&d.refs[0], frame, x, y, 0, 0, 0)
			for r := range d.refs {
				for attempt := 0; attempt < 2; attempt++ {
					p := &d.refs[r]
					if attempt == 1 {
						if r >= len(v.sourceRefs) {
							continue
						}
						p = &v.sourceRefs[r]
					}
					dx, dy, ok := d.subMotion(p, frame, x, y, r == 0)
					if ok && d.subError(p, frame, x, y, dx, dy, 0) <= l &&
						(attempt == 0 || d.subError(&d.refs[r], frame, x, y, dx, dy, 0)*10 <= held*9) {
						sub[j] = videoSubtile{mode: tileCopy, shift: [2]int8{int8(dx), int8(dy)}, ref: byte(r)}
						useful = true
						break
					}
					if !BlockVideoOffsets {
						continue
					}
					for n, shift := range [2][2]int{{dx, dy}, {0, 0}} {
						if n == 0 && !ok {
							continue
						}
						so := d.subOffset(p, frame, x, y, shift[0], shift[1])
						if d.subError(p, frame, x, y, shift[0], shift[1], so) > l {
							continue
						}
						off := d.subOffset(&d.refs[r], frame, x, y, shift[0], shift[1])
						if r == 0 && shift[0] == 0 && shift[1] == 0 && off == 0 {
							continue
						}
						if attempt == 1 && d.subError(&d.refs[r], frame, x, y, shift[0], shift[1], off)*10 > held*9 {
							continue
						}
						sub[j] = videoSubtile{mode: tileCopy, shift: [2]int8{int8(shift[0]), int8(shift[1])}, off: int8(off), ref: byte(r)}
						useful = true
						break
					}
					if sub[j].mode == tileCopy {
						break
					}
				}
				if sub[j].mode == tileCopy {
					break
				}
			}
		}
		if useful && changed {
			out[i] = sub
		}
	}
	return out
}

func encodeSubtiles(sub map[int]videoSubtiles, modes []byte) []byte {
	out := binary.AppendUvarint(nil, uint64(len(sub)))
	var child tileMap
	child.resize(len(sub) * 4)
	last, group := -1, 0
	for i := range modes {
		s, ok := sub[i]
		if !ok {
			continue
		}
		out = binary.AppendUvarint(out, uint64(i-last-1))
		last = i
		for j, t := range s {
			n := group*4 + j
			child.mode[n], child.shift[n], child.off[n], child.ref[n] = t.mode, t.shift, t.off, t.ref
		}
		group++
	}
	return append(out, child.encode(4)...)
}

func decodeSubtiles(data []byte, modes []byte, w, h, tw int) (map[int]videoSubtiles, error) {
	n, k := binary.Uvarint(data)
	if k <= 0 || n > uint64(len(modes)) {
		return nil, fmt.Errorf("block video: invalid subtiles")
	}
	data = data[k:]
	indices := make([]int, 0, int(n))
	last := -1
	for range n {
		delta, k := binary.Uvarint(data)
		if k <= 0 || delta >= uint64(len(modes)) {
			return nil, fmt.Errorf("block video: invalid subtile position")
		}
		data = data[k:]
		i := last + 1 + int(delta)
		if i >= len(modes) || modes[i] != tileCode || (i%tw)*16+16 > w || (i/tw)*16+16 > h {
			return nil, fmt.Errorf("block video: bad subtile layout")
		}
		indices = append(indices, i)
		last = i
	}
	var child tileMap
	child.resize(len(indices) * 4)
	if err := child.decode(data, 4); err != nil {
		return nil, err
	}
	out := make(map[int]videoSubtiles, len(indices))
	for group, i := range indices {
		var sub videoSubtiles
		for j := range 4 {
			k := group*4 + j
			sub[j] = videoSubtile{mode: child.mode[k], shift: child.shift[k], off: child.off[k], ref: child.ref[k]}
		}
		out[i] = sub
	}
	return out, nil
}

func countSubtileCodes(modes []byte, sub map[int]videoSubtiles) int {
	count := 0
	for i, m := range modes {
		if m == tileCode {
			if s, ok := sub[i]; ok {
				for _, v := range s {
					if v.mode == tileCode {
						count++
					}
				}
			} else {
				count += 4
			}
		}
	}
	return count
}

func makeSubtileAtlas(a *image.YCbCr, f *image.YCbCr, modes []byte, sub map[int]videoSubtiles, tw, w, h int) *image.YCbCr {
	count := countSubtileCodes(modes, sub)
	cols := min(count, tw*2)
	aw, ah := cols*8, (count+cols-1)/cols*8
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
		s, split := sub[i]
		for j := range 4 {
			if split && s[j].mode != tileCode {
				continue
			}
			sx, sy := (slot%cols)*8, (slot/cols)*8
			x0, y0 := (i%tw)*16+(j%2)*8, (i/tw)*16+(j/2)*8
			for y := 0; y < 8; y++ {
				for x := 0; x < 8; x++ {
					fx, fy := min(w-1, x0+x), min(h-1, y0+y)
					o := (sy+y)*aw + sx + x
					ci := f.COffset(fx, fy)
					a.Y[o], a.Cb[o], a.Cr[o] = f.Y[f.YOffset(fx, fy)], f.Cb[ci], f.Cr[ci]
				}
			}
			slot++
		}
	}
	return a
}

func (d *BlockVideoDecoder) applySubtiles(sub map[int]videoSubtiles, im *atlasPlanes, tw int) error {
	slot := 0
	copyTile := func(x0, y0, x1, y1 int, t videoSubtile) error {
		dx, dy, off, ref := int(t.shift[0]), int(t.shift[1]), int(t.off), int(t.ref)
		if ref >= len(d.refs) || dx == 0 && dy == 0 && off == 0 && ref == 0 || absInt(dx) > 4*BlockCopyReach || absInt(dy) > 4*BlockCopyReach || off < -copyOffsetMax || off >= copyOffsetMax || off%2 != 0 || !copyInside(x0, y0, x1, y1, dx, dy, d.w, d.h) {
			return fmt.Errorf("block video: invalid subtile copy")
		}
		d.copyFrom(&d.refs[ref], x0, y0, x1, y1, dx, dy, off)
		return nil
	}
	for i, mode := range d.tiles.mode {
		x0, y0 := (i%tw)*16, (i/tw)*16
		x1, y1 := min(d.w, x0+16), min(d.h, y0+16)
		if mode == tileKeep {
			continue
		}
		if mode == tileStore {
			if err := d.storePaste(int(d.tiles.store[i]), x0, y0, x1, y1); err != nil {
				return err
			}
			continue
		}
		if mode == tileCopy {
			t := videoSubtile{mode: tileCopy, shift: d.tiles.shift[i], off: d.tiles.off[i], ref: d.tiles.ref[i]}
			if err := copyTile(x0, y0, x1, y1, t); err != nil {
				return err
			}
			continue
		}
		s, split := sub[i]
		for j := range 4 {
			x, y := x0+(j%2)*8, y0+(j/2)*8
			xx, yy := min(d.w, x+8), min(d.h, y+8)
			typ := tileCode
			if split {
				typ = s[j].mode
			}
			if typ == tileKeep {
				continue
			}
			if typ == tileCopy {
				if err := copyTile(x, y, xx, yy, s[j]); err != nil {
					return err
				}
				continue
			}
			if im == nil || im.w < 8 || im.w%8 != 0 {
				return fmt.Errorf("block video: missing subtile atlas")
			}
			cols := im.w / 8
			sx, sy := (slot%cols)*8, (slot/cols)*8
			if sy+8 > im.h {
				return fmt.Errorf("block video: short subtile atlas")
			}
			slot++
			if x >= d.w || y >= d.h {
				continue
			}
			d.paste(im, sx, sy, x, y, xx, yy)
		}
	}
	return nil
}
