package pyr

import "image"

// The layout lives on the encoder. The decoder only needs the ordinary
// rectangle and sample ID. Cuts persist between heat-map observations.
type thermalRegion struct {
	r        image.Rectangle
	children [2]*thermalRegion
	hot      bool
	lastSave uint64
}

const thermalActive = 2

type thermalCounts struct {
	stride int
	sum    []int32
}

func (c thermalCounts) count(r image.Rectangle) int {
	a, b := r.Min.Y*c.stride, r.Max.Y*c.stride
	return int(c.sum[b+r.Max.X] - c.sum[b+r.Min.X] - c.sum[a+r.Max.X] + c.sum[a+r.Min.X])
}

func (e *RegionEncoder) updateTree() {
	if e.tick < 4 || (e.tick-4)%8 != 0 {
		return
	}
	if e.tree == nil {
		e.tree = &thermalRegion{r: e.bounds}
	}
	w, h := e.bounds.Dx(), e.bounds.Dy()
	if e.heatCounts.sum == nil {
		e.heatCounts = thermalCounts{w + 1, make([]int32, (w+1)*(h+1))}
	}
	c := e.heatCounts
	for y := 0; y < h; y++ {
		var row int32
		for x := 0; x < w; x++ {
			if e.thermalActivity[y*w+x] >= thermalActive {
				row++
			}
			i := y*c.stride + x + 1
			c.sum[i+c.stride] = c.sum[i] + row
		}
	}
	e.tree.adapt(c)
}

func (n *thermalRegion) adapt(c thermalCounts) {
	r := n.r
	area, hot := r.Dx()*r.Dy(), c.count(r)
	n.hot = hot > 0
	if hot < 4 || area <= 128 || (hot*8 >= area*7 && area <= 1024) {
		n.children = [2]*thermalRegion{}
		return
	}
	// Split at the strongest change of hot-pixel density. Uniform, large
	// moving interiors split near their centre so individual states can recur.
	var left, right image.Rectangle
	best := -1.0
	for axis := 0; axis < 2; axis++ {
		length := r.Dx()
		if axis == 1 {
			length = r.Dy()
		}
		margin := max(4, length/8)
		for cut := margin; cut <= length-margin; cut++ {
			a, b := r, r
			if axis == 0 {
				a.Max.X = r.Min.X + cut
				b.Min.X = a.Max.X
			} else {
				a.Max.Y = r.Min.Y + cut
				b.Min.Y = a.Max.Y
			}
			// Between-group variance, in units of active pixels.
			ha := c.count(a)
			d := float64(ha)*float64(length) - float64(hot)*float64(cut)
			score := d * d / (float64(cut) * float64(length-cut) * float64(area))
			if score > best {
				best, left, right = score, a, b
			}
		}
	}
	if best < 0 || (best < 2 && area <= 1024) {
		n.children = [2]*thermalRegion{}
		return
	}
	if n.children[0] == nil {
		if best < 2 {
			left, right = r, r
			if r.Dx() >= r.Dy() {
				left.Max.X = r.Min.X + r.Dx()/2
				right.Min.X = left.Max.X
			} else {
				left.Max.Y = r.Min.Y + r.Dy()/2
				right.Min.Y = left.Max.Y
			}
		}
		n.children = [2]*thermalRegion{{r: left}, {r: right}}
	}
	for _, child := range n.children {
		child.adapt(c)
	}
}

func (e *RegionEncoder) encodeTree(b []byte, n *thermalRegion, t, step int, shift image.Point) []byte {
	due := e.updateBounds(n.r)
	if due.Empty() {
		return b
	}
	area := n.r.Dx() * n.r.Dy()
	// Try a remembered parent state before descending to its parts.
	group := n.hot && area <= 4096
	if group {
		edit := e.plan(n.r, t, t+t/2, shift)
		if edit.r.Empty() {
			return b
		}
		if len(edit.data) > 0 {
			return e.apply(b, edit)
		}
		before := len(b)
		b = e.restoreVariant(b, n.r, t)
		if len(b) != before {
			due = e.updateBounds(n.r)
			if due.Empty() {
				return b
			}
		}
	}
	if n.children[0] != nil {
		for _, child := range n.children {
			b = e.encodeTree(b, child, t, step, shift)
		}
	} else {
		// Small changes that already satisfy the local reconstruction tolerance
		// must not become hundreds of independent single-pixel commands.
		if n.hot {
			for y := n.r.Min.Y; y < n.r.Max.Y; y += 4 {
				for x := n.r.Min.X; x < n.r.Max.X; x += 4 {
					tile := image.Rect(x, y, min(x+4, n.r.Max.X), min(y+4, n.r.Max.Y))
					if !tile.Overlaps(due) || !matches(view(e.source, tile), view(e.work, tile), t) {
						continue
					}
					e.clearUpdates(tile)
				}
			}
		}
		for _, r := range components(e.mask, e.bounds.Dx(), due) {
			b = e.encodeUpdate(b, r, t, step, shift, false)
		}
	}
	// Keep different appearances of the *same* leaf or parent. A novel
	// pose need not displace a recent one on every camera frame.
	if group && !e.DisableCache && area >= 32 && (n.lastSave == 0 || e.tick-n.lastSave >= 12) {
		n.lastSave = e.tick
		p := view(e.work, n.r)
		b = e.saveVariant(b, n.r, p)
		// The working set also tracks crops and partial matches across frames.
		b = e.save(b, n.r, p)
	}
	return b
}

// A blink or a partially covered face can still share most of an old pose.
// Compare against the current canvas before spending bytes on a reference.
// Recompute the pending pixels after the copy, including any it disturbed.
func (e *RegionEncoder) restoreVariant(b []byte, r image.Rectangle, t int) []byte {
	if e.DisableCache {
		return b
	}
	p, canvas := view(e.source, r), view(e.work, r)
	const probes = 6
	errors := func(q pixels) int {
		count := 0
		for j := 0; j < probes; j++ {
			y := (2*j + 1) * p.h / (2 * probes)
			for i := 0; i < probes; i++ {
				x := (2*i + 1) * p.w / (2 * probes)
				if pixelError(p, q, y*p.stride+x, y*q.stride+x) > t {
					count++
				}
			}
		}
		return count
	}
	base := errors(canvas)
	best := probes*probes + 1
	var sample *localRegion
	var patch pixels
	for i := range e.slots {
		s := &e.slots[i]
		if !s.ack || !r.In(s.rect()) {
			continue
		}
		q := view(s.px, r.Sub(s.at))
		if score := errors(q); score < best {
			best, sample, patch = score, s, q
			if best == 0 {
				break
			}
		}
	}
	if sample == nil {
		return b
	}
	ref := func() regionEdit {
		if r == sample.rect() {
			return e.reuse(r, sample)
		}
		return e.crop(r, sample)
	}
	// A previously seen moving texture may differ by camera noise. Bound
	// the mean and peak in every 4x4 neighbourhood, even inside a large node.
	if best <= probes*probes/2 && matches(p, patch, t+t/2) {
		if !matches(canvas, patch, 0) {
			b = e.apply(b, ref())
		}
		e.clearUpdates(r)
		return b
	}
	if base < 4 || best*2 > base {
		return b
	}
	gain, remaining := 0, 0
	w := e.bounds.Dx()
	for y := 0; y < p.h; y++ {
		for x := 0; x < p.w; x++ {
			idx := (r.Min.Y+y)*w + r.Min.X + x
			gain += int(e.mask[idx])
			if pixelError(p, patch, y*p.stride+x, y*patch.stride+x) > t {
				remaining++
			}
		}
	}
	if gain-remaining < 12 || remaining*2 > gain {
		return b
	}
	b = e.apply(b, ref())
	if sample.rect() == r && remaining != 0 {
		sample.visible = false
	}
	for y := 0; y < p.h; y++ {
		for x := 0; x < p.w; x++ {
			idx := (r.Min.Y+y)*w + r.Min.X + x
			e.mask[idx] = 0
			if pixelError(p, patch, y*p.stride+x, y*patch.stride+x) > t {
				e.mask[idx] = 1
			}
		}
	}
	return b
}
func pixelError(a, b pixels, i, j int) int {
	return max(delta(a.p[0][i], b.p[0][j]), delta(a.p[1][i], b.p[1][j]), delta(a.p[2][i], b.p[2][j]))
}

func (e *RegionEncoder) clearUpdates(r image.Rectangle) {
	w := e.bounds.Dx()
	for y := r.Min.Y; y < r.Max.Y; y++ {
		clear(e.mask[y*w+r.Min.X : y*w+r.Max.X])
	}
}
