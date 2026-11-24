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
	if t == 0 {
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
	for k := range p.p {
		for j := 0; j < 3; j++ {
			for i := 0; i < 3; i++ {
				s[k*9+j*3+i] = p.p[k][((2*j+1)*p.h/6)*p.stride+(2*i+1)*p.w/6]
			}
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

// TemperatureMap shows change frequency and verified, acknowledged areas.
func (e *RegionEncoder) TemperatureMap() *image.RGBA {
	if len(e.thermalAge) == 0 {
		return nil
	}
	if e.thermalImage == nil || e.thermalImage.Rect != e.bounds {
		e.thermalImage = image.NewRGBA(e.bounds)
	}
	for i := range e.thermalAge {
		hot := min(255, int(e.thermalActivity[i])*255/thermalDisplayHotFrames)
		e.thermalImage.Pix[4*i+0] = byte(hot)
		e.thermalImage.Pix[4*i+1] = byte(min(255, 40+(255-hot)/2))
		e.thermalImage.Pix[4*i+2] = byte(255 - hot)
		e.thermalImage.Pix[4*i+3] = 255
		if e.usedCache != nil && e.usedCache[i] != 0 {
			e.thermalImage.Pix[4*i], e.thermalImage.Pix[4*i+1], e.thermalImage.Pix[4*i+2] = 0, 220, 0
		}
	}
	// Confirmed cache entries are painted green over the heat map. Pending
	// definitions stay visible as heat until the decoder acknowledges them.
	w := e.bounds.Dx()
	for i := range e.slots {
		slot := &e.slots[i]
		if !slot.ack || !slot.visible {
			continue
		}
		r := slot.rect().Intersect(e.bounds)
		for y := r.Min.Y; y < r.Max.Y; y++ {
			for x := r.Min.X; x < r.Max.X; x++ {
				i := y*w + x
				e.thermalImage.Pix[4*i+0] = 0
				e.thermalImage.Pix[4*i+1] = 220
				e.thermalImage.Pix[4*i+2] = 0
			}
		}
	}
	return e.thermalImage
}
