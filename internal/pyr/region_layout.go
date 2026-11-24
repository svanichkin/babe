package pyr

import (
	"bytes"
	"image"
)

// coldRectangles repeatedly selects the largest axis-aligned rectangle made
// entirely of cold pixels, removes it, and continues with the remainder. The
// rectangle boundaries come from the full-resolution mask and are not tied
// to a codec grid or scanline bands.
func coldRectangles(mask []byte, w, h int) []image.Rectangle {
	var out []image.Rectangle
	heights := make([]int, w)
	stack := make([]int, 0, w)
	for len(out) < 12 {
		best := image.Rectangle{}
		bestArea := 0
		clear(heights)
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				if mask[y*w+x] == 1 {
					heights[x]++
				} else {
					heights[x] = 0
				}
			}
			stack = stack[:0]
			for x := 0; x <= w; x++ {
				current := 0
				if x < w {
					current = heights[x]
				}
				for len(stack) > 0 && current < heights[stack[len(stack)-1]] {
					top := stack[len(stack)-1]
					stack = stack[:len(stack)-1]
					left := 0
					if len(stack) > 0 {
						left = stack[len(stack)-1] + 1
					}
					width, height := x-left, heights[top]
					width, height = min(width, 4*height), min(height, 4*width)
					area := width * height
					if width < min(8, w) || height < min(8, h) {
						continue
					}
					if area > bestArea {
						bestArea = area
						best = image.Rect(left, y-height+1, left+width, y+1)
					}
				}
				if x < w {
					stack = append(stack, x)
				}
			}
		}
		if bestArea < 128 {
			break
		}
		out = append(out, best)
		for y := best.Min.Y; y < best.Max.Y; y++ {
			clear(mask[y*w+best.Min.X : y*w+best.Max.X])
		}
	}
	return out
}

// Join neighbouring runs on consecutive scan lines. The transmitted
// bounds come from changed camera pixels, including at picture edges.
// A pathological spray of disconnected pixels falls back to one envelope.
func components(mask []byte, w int, bounds image.Rectangle) []image.Rectangle {
	if bounds.Empty() {
		return nil
	}
	type run struct{ lo, hi, id int }
	var prev, row []run
	var parent []int
	var boxes []image.Rectangle
	root := func(i int) int {
		for parent[i] != i {
			parent[i] = parent[parent[i]]
			i = parent[i]
		}
		return i
	}
	var envelope image.Rectangle
	overflow := false
	for y := bounds.Min.Y; y < bounds.Max.Y; y++ {
		row = row[:0]
		last := 0
		for x := bounds.Min.X; x < bounds.Max.X; {
			if mask[y*w+x] == 0 {
				x++
				continue
			}
			start := x
			for x < bounds.Max.X && mask[y*w+x] != 0 {
				x++
			}
			r := image.Rect(start, y, x, y+1)
			envelope = envelope.Union(r)
			if overflow {
				continue
			}
			for last < len(prev) && prev[last].hi < start {
				last++
			}
			id := -1
			for j := last; j < len(prev) && prev[j].lo <= x; j++ {
				k := root(prev[j].id)
				if id < 0 {
					id = k
				} else if id != k {
					parent[k] = id
					boxes[id] = boxes[id].Union(boxes[k])
				}
			}
			if id < 0 {
				if len(boxes) >= 8192 {
					overflow = true
					continue
				}
				id = len(boxes)
				parent = append(parent, id)
				boxes = append(boxes, r)
			} else {
				boxes[id] = boxes[id].Union(r)
			}
			row = append(row, run{start, x, id})
		}
		prev, row = row, prev
	}
	if overflow {
		return []image.Rectangle{envelope}
	}
	out := boxes[:0]
	for i, r := range boxes {
		if parent[i] == i {
			out = append(out, r)
		}
	}
	if len(out) > 512 {
		return []image.Rectangle{envelope}
	}
	return out
}

const coldUpdateDelay = 15

// Try smaller, tightly bounded areas before repainting a large component.
// This also gives cache samples inside the component a chance to match.
func (e *RegionEncoder) splitUpdate(r image.Rectangle) (image.Rectangle, image.Rectangle, bool) {
	if r.Dx()*r.Dy() <= 512 || max(r.Dx(), r.Dy()) < 24 {
		return image.Rectangle{}, image.Rectangle{}, false
	}
	a, b := r, r
	if r.Dx() >= r.Dy() {
		a.Max.X = (r.Min.X + r.Max.X) / 2
		b.Min.X = a.Max.X
	} else {
		a.Max.Y = (r.Min.Y + r.Max.Y) / 2
		b.Min.Y = a.Max.Y
	}
	return e.updateBounds(a), e.updateBounds(b), true
}

func (e *RegionEncoder) updateBounds(r image.Rectangle) image.Rectangle {
	w := e.bounds.Dx()
	var out image.Rectangle
	for y := r.Min.Y; y < r.Max.Y; y++ {
		row := e.mask[y*w+r.Min.X : y*w+r.Max.X]
		first := bytes.IndexByte(row, 1)
		if first < 0 {
			continue
		}
		last := bytes.LastIndexByte(row[first:], 1) + first
		out = out.Union(image.Rect(r.Min.X+first, y, r.Min.X+last+1, y+1))
	}
	return out
}

// A small difference in a cold area must persist before an update is due.
// Comparing against the reconstructed picture also bounds slow drift.
func (e *RegionEncoder) scheduleUpdates(t, rounding int) {
	a, b := e.source, e.work
	if e.coldDelay == nil {
		e.coldDelay = make([]byte, len(e.mask))
	}
	e.cameraNoise.differences(a, b, t, rounding, e.mask)
	for i, err := range e.mask {
		switch {
		case err == 0:
			e.coldDelay[i] = 0
		case int(err) > 2*t || e.thermalAge[i] < thermalFrames || e.thermalActivity[i] > 2:
			e.mask[i] = 1
			e.coldDelay[i] = 0
		default:
			e.coldDelay[i] = min(coldUpdateDelay, e.coldDelay[i]+1)
			e.mask[i] = 0
			if e.coldDelay[i] == coldUpdateDelay {
				e.mask[i] = 1
			}
		}
	}
}

func (e *RegionEncoder) dropRestoredUpdates(t int) {
	a, b := e.source, e.work
	for y := 0; y < a.h; y++ {
		l, r := y*a.stride, y*b.stride
		for x := 0; x < a.w; x++ {
			i := y*a.w + x
			if e.mask[i] != 0 && delta(a.p[0][l+x], b.p[0][r+x]) <= t &&
				delta(a.p[1][l+x], b.p[1][r+x]) <= t && delta(a.p[2][l+x], b.p[2][r+x]) <= t {
				e.mask[i] = 0
			}
		}
	}
}

type candidateRegion struct {
	r       image.Rectangle
	nextRow int
}

func (e *RegionEncoder) watch(r image.Rectangle) {
	if r.Empty() || r.Dx()*r.Dy() < 16 {
		return
	}
	for _, c := range e.watchlist {
		if c.r == r {
			return
		}
	}
	if len(e.watchlist) >= regionSlots {
		return
	}
	e.watchlist = append(e.watchlist, candidateRegion{r: r})
}
