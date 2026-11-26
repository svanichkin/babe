package pyr

import (
	"bytes"
	"image"
)

func view(p pixels, r image.Rectangle) pixels { return p.at(r.Min.X, r.Min.Y, r.Dx(), r.Dy()) }
func delta(a, b byte) int {
	v := int(a) - int(b)
	if v < 0 {
		return -v
	}
	return v
}

// Reject a bad patch locally: a small moving feature should not disappear
// into the average error of an otherwise still large element.
func matches(a, b pixels, t int) bool {
	if a.w == 1 && a.h == 1 {
		return delta(a.p[0][0], b.p[0][0]) <= t && delta(a.p[1][0], b.p[1][0]) <= t && delta(a.p[2][0], b.p[2][0]) <= t
	}
	if t == 0 {
		if a.w == a.stride && b.w == b.stride {
			n := a.w * a.h
			return bytes.Equal(a.p[0][:n], b.p[0][:n]) && bytes.Equal(a.p[1][:n], b.p[1][:n]) && bytes.Equal(a.p[2][:n], b.p[2][:n])
		}
		for k := range a.p {
			for y := 0; y < a.h; y++ {
				if !bytes.Equal(a.p[k][y*a.stride:][:a.w], b.p[k][y*b.stride:][:b.w]) {
					return false
				}
			}
		}
		return true
	}
	peak := max(8, 2*t)
	if a.w == 2 && a.h == 2 {
		for k := range a.p {
			l, r := a.p[k], b.p[k]
			d0, d1 := delta(l[0], r[0]), delta(l[1], r[1])
			d2, d3 := delta(l[a.stride], r[b.stride]), delta(l[a.stride+1], r[b.stride+1])
			if max(d0, d1, d2, d3) > peak || d0+d1+d2+d3 > 4*t {
				return false
			}
		}
		return true
	}
	for k := range a.p {
		for y := 0; y < a.h; y += 4 {
			bh := min(4, a.h-y)
			for x := 0; x < a.w; x += 4 {
				bw := min(4, a.w-x)
				sum := 0
				for j := 0; j < bh; j++ {
					l := a.p[k][(y+j)*a.stride+x:][:bw]
					r := b.p[k][(y+j)*b.stride+x:][:bw]
					for i, v := range l {
						err := delta(v, r[i])
						if err > peak {
							return false
						}
						sum += err
					}
				}
				if sum > t*bw*bh {
					return false
				}
			}
		}
	}
	return true
}

// Sample a 3x3 thumbnail including colour. It only selects candidates;
// the final check examines all three full-resolution planes.
type thumbnail [27]byte

func signature(p pixels) (s thumbnail) {
	x0, x1, x2 := p.w/6, p.w/2, 5*p.w/6
	for j := range 3 {
		row := ((2*j + 1) * p.h / 6) * p.stride
		for k, plane := range p.p {
			i := k*9 + j*3
			s[i], s[i+1], s[i+2] = plane[row+x0], plane[row+x1], plane[row+x2]
		}
	}
	return
}
func distance(a, b thumbnail) int {
	v := 0
	for i := range a {
		v += delta(a[i], b[i])
	}
	return v
}

// A cache source needs about three seconds of quiet input at 30 fps.
const thermalFrames = 90

// A continuously moving region should become visibly hot within a fraction
// of the full cache window. The underlying activity count still spans all 90
// frames and is used unchanged for cache eligibility.
const thermalDisplayHotFrames = 12

// observeThermal keeps a full-resolution stability streak and a
// denoised running average for every pixel. The sum changes into an
// exponential average after warm-up, without retaining full camera images.
func (e *RegionEncoder) observeThermal(p pixels, threshold int) {
	n := p.w * p.h
	first := e.thermalPrev == nil
	if e.thermalPrev == nil {
		e.thermalPrev = image.NewYCbCr(e.bounds, image.YCbCrSubsampleRatio444)
		e.thermalAge = make([]uint16, n)
		e.thermalActivity = make([]uint16, n)
		e.thermalHistoryStep = (n + 7) / 8
		e.thermalHistory = make([]byte, thermalFrames*e.thermalHistoryStep)
		for k := range e.thermalSum {
			e.thermalSum[k] = make([]uint32, n)
		}
	}
	previous := planes(e.thermalPrev)
	if first {
		for y := 0; y < p.h; y++ {
			for x := 0; x < p.w; x++ {
				i := y*p.w + x
				for k := range p.p {
					v := p.p[k][y*p.stride+x]
					previous.p[k][y*previous.stride+x] = v
					e.thermalSum[k][i] = uint32(v)
				}
				e.thermalAge[i] = 1
			}
		}
		e.thermalCount = 1
		e.thermalTick = 1
		e.Stats.ThermalFrames = 1
		return
	}
	cold := 0
	e.cameraNoise.differences(p, previous, max(8, threshold), 0, e.mask)
	history := e.thermalHistory[int(e.thermalTick%thermalFrames)*e.thermalHistoryStep:]
	for y := 0; y < p.h; y++ {
		for x := 0; x < p.w; x++ {
			i := y*p.w + x
			changed := thermalChange(e.mask, p.w, p.h, x, y)
			for k := range p.p {
				v := p.p[k][y*p.stride+x]
				previous.p[k][y*previous.stride+x] = v
				if changed {
					e.thermalSum[k][i] = uint32(v)
				} else if e.thermalAge[i] < thermalFrames {
					e.thermalSum[k][i] += uint32(v)
				} else {
					e.thermalSum[k][i] += uint32(v) - e.thermalSum[k][i]/thermalFrames
				}
			}
			bit := byte(1 << (i & 7))
			byteIndex := i >> 3
			if history[byteIndex]&bit != 0 && e.thermalActivity[i] > 0 {
				e.thermalActivity[i]--
			}
			if changed {
				history[byteIndex] |= bit
				e.thermalActivity[i]++
				e.thermalAge[i] = 1
			} else {
				history[byteIndex] &^= bit
				e.thermalAge[i] = min(uint16(thermalFrames), e.thermalAge[i]+1)
			}
			if e.thermalAge[i] == thermalFrames && e.thermalActivity[i] <= 2 {
				cold++
			}
		}
	}
	e.thermalCount = min(thermalFrames, e.thermalCount+1)
	e.thermalTick++
	e.Stats.ThermalFrames, e.Stats.ColdPixels = e.thermalCount, cold
}

// A changed pixel needs two changed neighbours in the same frame. This
// removes isolated noise before it can reset the age of a cold area.
func thermalChange(mask []byte, w, h, x, y int) bool {
	if mask[y*w+x] == 0 {
		return false
	}
	var count byte
	for row := max(0, y-1); row < min(h, y+2); row++ {
		for _, changed := range mask[row*w+max(0, x-1) : row*w+min(w, x+2)] {
			if changed != 0 {
				count++
			}
		}
	}
	return count >= 3
}

// Register quiet leaves independently of this frame's pending updates.
func (e *RegionEncoder) collectCold(b []byte, n *thermalRegion, t int) []byte {
	if n.children[0] != nil {
		for _, child := range n.children {
			b = e.collectCold(b, child, t)
		}
		return b
	}
	if n.hot || n.r.Dx()*n.r.Dy() < 64 || !e.regionStillCold(n.r) {
		return b
	}
	for i := range e.slots {
		s := &e.slots[i]
		if s.visible && n.r.In(s.rect()) {
			return b
		}
	}
	e.watch(n.r)
	if !e.DisableCache && matches(view(e.source, n.r), view(e.work, n.r), t) {
		b = e.save(b, n.r, view(e.work, n.r))
	}
	return b
}

func (e *RegionEncoder) fillColdMask() {
	for i, age := range e.thermalAge {
		e.mask[i] = 0
		if age == thermalFrames && e.thermalActivity[i] <= 2 {
			e.mask[i] = 1
		}
	}
}

func (e *RegionEncoder) regionStillCold(r image.Rectangle) bool {
	w := e.bounds.Dx()
	for y := r.Min.Y; y < r.Max.Y; y++ {
		for x := r.Min.X; x < r.Max.X; x++ {
			i := y*w + x
			if e.thermalAge[i] < thermalFrames || e.thermalActivity[i] > 2 {
				return false
			}
		}
	}
	return true
}

func (e *RegionEncoder) thermalMean(r image.Rectangle) (pixels, bool) {
	avg := compact(make([]byte, 3*r.Dx()*r.Dy()), r.Dx(), r.Dy())
	w := e.bounds.Dx()
	for y := r.Min.Y; y < r.Max.Y; y++ {
		for x := r.Min.X; x < r.Max.X; x++ {
			i := y*w + x
			if e.thermalAge[i] < thermalFrames || e.thermalActivity[i] > 2 {
				return pixels{}, false
			}
			for k := range avg.p {
				avg.p[k][(y-r.Min.Y)*avg.w+x-r.Min.X] = byte((e.thermalSum[k][i] + thermalFrames/2) / thermalFrames)
			}
		}
	}
	return avg, true
}

// Bright green marks dictionary references in this frame. Dark green marks
// the same reconstructed colour at the same position in a confirmed sample.
func (e *RegionEncoder) TemperatureMap() *image.RGBA {
	if len(e.thermalAge) == 0 || e.shown == nil {
		return nil
	}
	if e.thermalImage == nil || e.thermalImage.Rect != e.bounds {
		e.thermalImage = image.NewRGBA(e.bounds)
	}
	shown := planes(e.shown)
	var snapshots [atlasSlots]pixels
	n := 0
	for _, slot := range e.atlas {
		if slot.confirmed && !e.DisableCache {
			snapshots[n] = planes(slot.frame)
			n++
		}
	}
	out := e.thermalImage.Pix
	covered := 0
	for i := range e.thermalAge {
		hot := min(255, int(e.thermalActivity[i])*255/thermalDisplayHotFrames)
		r, g, b := byte(hot), byte(40+(255-hot)/2), byte(255-hot)
		if e.usedCache != nil && dictionarySource(e.usedCache[i]) {
			r, g, b = 0, 220, 0
			covered++
		} else {
			for _, src := range snapshots[:n] {
				if sameColor(shown, i, src, i) {
					r, g, b = 0, 112, 0
					covered++
					break
				}
			}
		}
		out[4*i], out[4*i+1], out[4*i+2], out[4*i+3] = r, g, b, 255
	}
	for i := range e.slots {
		slot := &e.slots[i]
		if !slot.ack || !slot.visible {
			continue
		}
		r := slot.rect().Intersect(e.bounds)
		for y := r.Min.Y; y < r.Max.Y; y++ {
			for x := r.Min.X; x < r.Max.X; x++ {
				pos := y*shown.w + x
				// The heat ramp always has at least one nonzero red/blue channel.
				if out[4*pos] == 0 && out[4*pos+2] == 0 {
					continue
				}
				j := (y-slot.at.Y)*slot.px.stride + x - slot.at.X
				if sameColor(shown, pos, slot.px, j) {
					out[4*pos], out[4*pos+1], out[4*pos+2] = 0, 112, 0
					covered++
				}
			}
		}
	}
	e.Stats.MapCoveredPixels = covered
	e.Stats.MapPixels = len(e.thermalAge)
	return e.thermalImage
}

func sameColor(a pixels, i int, b pixels, j int) bool {
	return a.p[0][i] == b.p[0][j] && a.p[1][i] == b.p[1][j] && a.p[2][i] == b.p[2][j]
}
