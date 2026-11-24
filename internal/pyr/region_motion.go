package pyr

import (
	"bytes"
	"image"
)

// estimateCameraShift votes with textured luminance samples across the picture.
// The clipped error limits the influence of newly exposed edges and foreground.
func estimateCameraShift(prev, cur pixels) image.Point {
	reachX, reachY := min(32, cur.w/4), min(32, cur.h/4)
	var samples []image.Point
	for y := 1; y < cur.h-1; y += max(1, (cur.h-2)/15) {
		for x := 1; x < cur.w-1; x += max(1, (cur.w-2)/19) {
			i := y*cur.stride + x
			v := cur.p[0][i]
			if max(delta(v, cur.p[0][i+1]), delta(v, cur.p[0][i+cur.stride])) >= 12 {
				samples = append(samples, image.Pt(x, y))
			}
		}
	}
	if len(samples) < 16 {
		return image.Point{}
	}
	score := func(dx, dy int) (errorSum, support int) {
		overlap := 0
		for _, p := range samples {
			x, y := p.X-dx, p.Y-dy
			if x < 0 || x >= prev.w || y < 0 || y >= prev.h {
				continue
			}
			overlap++
			err := delta(cur.p[0][p.Y*cur.stride+p.X], prev.p[0][y*prev.stride+x])
			errorSum += min(err, 24)
			if err <= 6 {
				support++
			}
		}
		if overlap*3 < len(samples)*2 {
			return 24 * 256, 0
		}
		return errorSum * 256 / overlap, support * 100 / overlap
	}
	base, _ := score(0, 0)
	if base <= 4*256 {
		return image.Point{}
	}
	best, second := base, 24*256
	var shift image.Point
	for dy := -reachY; dy <= reachY; dy++ {
		for dx := -reachX; dx <= reachX; dx++ {
			if dx == 0 && dy == 0 {
				continue
			}
			err, support := score(dx, dy)
			if support < 60 {
				continue
			}
			if err < best {
				best, second, shift = err, best, image.Pt(dx, dy)
			} else {
				second = min(second, err)
			}
		}
	}
	if best*4 > base*3 || second-best < 128 {
		return image.Point{}
	}
	return shift
}

func (s *localRegion) rect() image.Rectangle {
	return image.Rectangle{Min: s.at, Max: s.at.Add(image.Pt(s.px.w, s.px.h))}
}

// The position can stay outside the picture while a sample is occluded or
// off screen. Only a verified visible crop is drawn or sent.
func (e *RegionEncoder) trackRegions(b []byte, shift image.Point, t int) ([]byte, image.Rectangle) {
	var covered image.Rectangle
	if e.DisableCache {
		return b, covered
	}
	for i := range e.slots {
		s := &e.slots[i]
		if s.id == 0 {
			continue
		}
		s.at = s.at.Add(shift)
		r := s.rect()
		visible := r.Intersect(e.bounds)
		tolerance := max(t, 8)
		s.visible = !visible.Empty() && matches(view(e.source, visible), view(s.px, visible.Sub(r.Min)), tolerance)
		if !s.visible && shift == (image.Point{}) && r.In(e.bounds) {
			// A foreground element can move independently of the camera.
			for dy := -2; dy <= 2 && !s.visible; dy++ {
				for dx := -2; dx <= 2; dx++ {
					target := r.Add(image.Pt(dx, dy))
					if target == r || !target.In(e.bounds) {
						continue
					}
					p := view(e.source, target)
					if distance(signature(p), s.sig) <= 27*tolerance && matches(p, s.px, tolerance) {
						s.at, s.visible = target.Min, true
						r, visible = target, target
						break
					}
				}
			}
		}
		if !s.visible {
			continue
		}
		s.last = e.tick
		if !s.ack {
			continue
		}
		w := e.bounds.Dx()
		due := false
		for y := visible.Min.Y; y < visible.Max.Y && !due; y++ {
			due = bytes.IndexByte(e.mask[y*w+visible.Min.X:y*w+visible.Max.X], 1) >= 0
		}
		if !due {
			continue
		}
		p := view(e.source, visible)
		canvas := view(e.work, visible)
		if matches(p, canvas, t) {
			continue
		}
		crop := view(s.px, visible.Sub(r.Min))
		if !matches(p, crop, t) {
			continue
		}
		var reference regionEdit
		if visible == r {
			reference = e.reuse(r, s)
		} else {
			reference = e.crop(visible, s)
		}
		b = e.apply(b, reference)
		if visible.Dx()*visible.Dy() > covered.Dx()*covered.Dy() {
			covered = visible
		}
	}
	return b, covered
}
