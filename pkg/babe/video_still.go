package babe

import "image"

// Split video's still picture, told as block video's: a 16 x 16 stands until
// its colours differ by over a limit a pixel from the camera's where it was
// last sent (block video's for the quality, splitVideoStillFloor at least; half
// once it has stood splitStillAge frames), one beside a 16 x 16 that changed
// also until its worst 4 x 4 does; one not moving is sent again only when the
// picture shown is further from the camera's than just after its last sending
// (splitStillGain tenths), and it is coded on until it has stood
// splitStillAge frames. A frame with none changed is not sent, the 64 x 64
// tiles with none are copied whole, and with nothing moving only every
// splitVideoQuiet-th frame is decided.
var (
	splitVideoStillFloor   = 6
	splitVideoStillFloorTo = 60
	splitVideoQuiet        = 3
)

const (
	splitStill16   = 16
	splitStillAge  = 8
	splitStillGain = 15
)

// splitStill is the encoder's still picture: the camera's frame before, each
// 16 x 16's frames stood, its difference shown just after its last sending.
type splitStill struct {
	cam     [3][]byte
	age     []uint16
	stood   []uint16 // frames since it changed
	after   []int
	changed []bool
	near    []bool
	mask    []bool
	quiet   int
	moving  bool // any 16 x 16 moving in the frame looked at
}

// splitDiff is the summed |dY| + |dCb| + |dCr| of the rectangle of frame
// against the planes p (w wide).
func splitDiff(frame *image.YCbCr, p *[3][]byte, w, x0, y0, x1, y1 int) int {
	s := 0
	n := x1 - x0
	if len(p[1]) < len(p[0]) {
		// Half resolution chroma (halfChromaAt): its pixel under each.
		cw := (w + 1) / 2
		for y := y0; y < y1; y++ {
			for x := x0; x < x1; x++ {
				ci, k := frame.COffset(x, y), (y>>1)*cw+x>>1
				s += absInt(int(frame.Y[frame.YOffset(x, y)])-int(p[0][y*w+x])) + absInt(int(frame.Cb[ci])-int(p[1][k])) + absInt(int(frame.Cr[ci])-int(p[2][k]))
			}
		}
		return s
	}
	for y := y0; y < y1; y++ {
		i := y*w + x0
		if frame.SubsampleRatio == image.YCbCrSubsampleRatio444 {
			yo, co := frame.YOffset(x0, y), frame.COffset(x0, y)
			fy, fb, fr := frame.Y[yo:yo+n], frame.Cb[co:co+n], frame.Cr[co:co+n]
			py, pb, pr := p[0][i:i+n], p[1][i:i+n], p[2][i:i+n]
			for x := range fy {
				s += absInt(int(fy[x])-int(py[x])) + absInt(int(fb[x])-int(pb[x])) + absInt(int(fr[x])-int(pr[x]))
			}
			continue
		}
		if r := frame.SubsampleRatio; r == image.YCbCrSubsampleRatio420 || r == image.YCbCrSubsampleRatio422 {
			// The chroma a column of two pixels (and 4:2:0 a row of two).
			yo, co := frame.YOffset(x0, y), frame.COffset(0, y)
			fy, fb, fr := frame.Y[yo:yo+n], frame.Cb[co:], frame.Cr[co:]
			py, pb, pr := p[0][i:i+n], p[1][i:i+n], p[2][i:i+n]
			for k := range fy {
				c := (x0 + k) >> 1
				s += absInt(int(fy[k])-int(py[k])) + absInt(int(fb[c])-int(pb[k])) + absInt(int(fr[c])-int(pr[k]))
			}
			continue
		}
		for x := x0; x < x1; x++ {
			ci := frame.COffset(x, y)
			s += absInt(int(frame.Y[frame.YOffset(x, y)])-int(p[0][i])) + absInt(int(frame.Cb[ci])-int(p[1][i])) + absInt(int(frame.Cr[ci])-int(p[2][i]))
			i++
		}
	}
	return s
}

// splitDiffY2 is splitDiff by the luma of every other pixel each way, times
// 4 (as many pixels).
func splitDiffY2(frame *image.YCbCr, p *[3][]byte, w, x0, y0, x1, y1 int) int {
	s := 0
	for y := y0; y < y1; y += 2 {
		yo := frame.YOffset(x0, y)
		fy, py := frame.Y[yo:yo+x1-x0], p[0][y*w+x0:y*w+x1]
		for x := 0; x < len(fy); x += 2 {
			s += absInt(int(fy[x]) - int(py[x]))
		}
	}
	return 4 * s
}

// diff is the still picture's measure of a rectangle's change: the luma of
// every other pixel each way (splitDiffY2), not Y, Cb and Cr everywhere
// (2026-12-02: 10-15% fewer frames sent, 2-12% fewer bytes, the luma within
// 0.1 dB but q0's 0.2-0.4; crops as before by eye).
func (s *splitStill) diff(frame *image.YCbCr, p *[3][]byte, w, x0, y0, x1, y1 int) int {
	return splitDiffY2(frame, p, w, x0, y0, x1, y1)
}

// rects calls f for each 16 x 16 of a w x h frame.
func (*splitStill) rects(w, h int, f func(i, x0, y0, x1, y1 int)) {
	i := 0
	for y := 0; y < h; y += splitStill16 {
		for x := 0; x < w; x += splitStill16 {
			f(i, x, y, min(w, x+splitStill16), min(h, y+splitStill16))
			i++
		}
	}
}

// look decides which 16 x 16s of frame changed against source (the camera's
// where last sent) and shown, and whether any does or moves. Against an older
// frame (old) by the floor alone: the limit's leave would show that frame's.
func (s *splitStill) look(frame *image.YCbCr, source, shown *[3][]byte, q int, old bool) (changed bool) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	tw, th := (w+splitStill16-1)/splitStill16, (h+splitStill16-1)/splitStill16
	if len(s.changed) != tw*th {
		s.changed, s.near = make([]bool, tw*th), make([]bool, tw*th)
		s.age, s.stood, s.after = make([]uint16, tw*th), make([]uint16, tw*th), make([]int, tw*th)
		s.cam = [3][]byte{}
	}
	// Block video's change limit at this quality, at least the floor up to
	// splitVideoStillFloorTo (the camera's noise).
	_, floor, _ := BlockVideoLadder(q)
	if q <= splitVideoStillFloorTo {
		floor = max(floor, splitVideoStillFloor)
	}
	if old {
		floor = min(floor, splitVideoStillFloor)
	}
	hasCam := len(s.cam[0]) == w*h
	s.moving = false
	s.rects(w, h, func(i, x0, y0, x1, y1 int) {
		limit := floor * (x1 - x0) * (y1 - y0)
		moving := !hasCam || s.diff(frame, &s.cam, w, x0, y0, x1, y1)*10 > limit*blockVideoMoving
		s.moving = s.moving || moving
		if !moving && s.age[i] >= splitStillAge {
			limit /= 2
		}
		s.changed[i] = s.diff(frame, source, w, x0, y0, x1, y1) > limit
		if s.changed[i] && !moving && !old && s.diff(frame, shown, w, x0, y0, x1, y1)*10 < s.after[i]*splitStillGain {
			s.changed[i] = false
		}
	})
	copy(s.near, s.changed)
	s.rects(w, h, func(i, x0, y0, x1, y1 int) {
		x, y := i%tw, i/tw
		if !s.near[i] && (x > 0 && s.near[i-1] || x+1 < tw && s.near[i+1] || y > 0 && s.near[i-tw] || y+1 < th && s.near[i+tw]) {
			for sy := y0; sy+4 <= y1 && !s.changed[i]; sy += 4 {
				for sx := x0; sx+4 <= x1 && !s.changed[i]; sx += 4 {
					s.changed[i] = s.diff(frame, source, w, sx, sy, sx+4, sy+4) > floor*16
				}
			}
		}
		if s.age[i] < 1<<15 && !s.changed[i] {
			s.age[i]++
		}
		// What changed is coded on until it has stood: the bits of the motion
		// a frame leaves go with the next ones.
		if s.changed[i] {
			s.stood[i] = 0
		} else if s.stood[i] < splitStillAge {
			s.stood[i]++
			s.changed[i] = s.stood[i] < splitStillAge
		}
		changed = changed || s.changed[i]
	})
	return changed
}

// still are the 64 x 64 tiles with no 16 x 16 changed.
func (s *splitStill) still(w, h int) []bool {
	tw, bw := (w+splitStill16-1)/splitStill16, (w+bspTile-1)/bspTile
	s.mask = s.mask[:0]
	for range bw * ((h + bspTile - 1) / bspTile) {
		s.mask = append(s.mask, true)
	}
	for i, c := range s.changed {
		if c {
			s.mask[i/tw/(bspTile/splitStill16)*bw+i%tw/(bspTile/splitStill16)] = false
		}
	}
	return s.mask
}

// keep keeps the camera's frame.
func (s *splitStill) keep(frame *image.YCbCr) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	// The luma alone: the still picture reads no more (diff).
	s.cam[0] = grow(s.cam[0], w*h)
	for y := range h {
		copy(s.cam[0][y*w:(y+1)*w], frame.Y[frame.YOffset(0, y):])
	}
}

// sent notes a frame sent, shown; copied: the 64 x 64 tiles copied whole (nil:
// none).
func (s *splitStill) sent(frame *image.YCbCr, shown *[3][]byte, copied []bool) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	tw, th := (w+splitStill16-1)/splitStill16, (h+splitStill16-1)/splitStill16
	if len(s.changed) != tw*th {
		s.changed, s.near = make([]bool, tw*th), make([]bool, tw*th)
		s.age, s.stood, s.after = make([]uint16, tw*th), make([]uint16, tw*th), make([]int, tw*th)
	}
	s.rects(w, h, func(i, x0, y0, x1, y1 int) {
		if copied == nil || !copied[y0/bspTile*((w+bspTile-1)/bspTile)+x0/bspTile] {
			s.age[i], s.after[i] = 0, s.diff(frame, shown, w, x0, y0, x1, y1)
		}
	})
}
