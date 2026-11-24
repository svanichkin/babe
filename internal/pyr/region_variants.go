package pyr

import (
	"container/list"
	"encoding/binary"
	"image"
	"slices"
)

// The dictionary keeps more than one verified appearance per feature bucket.
// Geometry is local to the patch: screen position is deliberately absent.
type variantKey struct {
	w, h                int
	y, cb, cr, contrast int
}
type regionVariant struct {
	regionSample
	sig       thumbnail
	landmarks [9]variantPoint
	key       variantKey
	confirmed bool
	recent    *list.Element
}
type variantCache struct {
	byID    map[uint64]*regionVariant
	buckets map[variantKey][]*regionVariant
	recent  list.List
	bytes   int
	next    uint64
	pending map[uint64][]uint64
}

// Account for pixel data and a metadata allowance per dictionary entry.
const variantBudget = 512 << 20

func variantCost(w, h int) int { return 3*w*h + 512 }

// Average four spatial samples in each of nine cells, on all three planes.
func variantFeatures(p pixels) (thumbnail, variantKey) {
	var sig thumbnail
	var means [3]int
	for k, plane := range p.p {
		for y := 0; y < 3; y++ {
			y0, y1 := (4*y+1)*p.h/12, (4*y+3)*p.h/12
			for x := 0; x < 3; x++ {
				x0, x1 := (4*x+1)*p.w/12, (4*x+3)*p.w/12
				v := (int(plane[y0*p.stride+x0]) + int(plane[y0*p.stride+x1]) + int(plane[y1*p.stride+x0]) + int(plane[y1*p.stride+x1]) + 2) / 4
				sig[k*9+y*3+x] = byte(v)
				means[k] += v
			}
		}
		means[k] /= 9
	}
	// A diagonal luminance contrast separates different structures of the
	// same colour. Like the means, this projection moves by at most the
	// maximum sample error, which bounds the neighbouring bucket search.
	contrast := (255 + int(sig[0]) - int(sig[8])) / 2
	return sig, variantKey{p.w, p.h, means[0], means[1], means[2], contrast}
}

// Keep a high-contrast luminance sample in each cell. Verify its actual
// colour at lookup, so a coarse hash collision rarely needs a full scan.
type variantPoint struct {
	x, y  uint16
	color [3]byte
}

func landmarks(p pixels) (out [9]variantPoint) {
	for j := 0; j < 3; j++ {
		for i := 0; i < 3; i++ {
			x0, y0 := i*p.w/3, j*p.h/3
			x1, y1 := max(x0+1, (i+1)*p.w/3), max(y0+1, (j+1)*p.h/3)
			best := -1
			for y := y0; y < y1; y += max(1, (y1-y0)/6) {
				for x := x0; x < x1; x += max(1, (x1-x0)/6) {
					n := y*p.stride + x
					v := p.p[0][n]
					g := delta(v, p.p[0][y*p.stride+min(x+1, p.w-1)]) + delta(v, p.p[0][min(y+1, p.h-1)*p.stride+x])
					if g > best {
						best = g
						out[3*j+i] = variantPoint{uint16(x), uint16(y), [3]byte{v, p.p[1][n], p.p[2][n]}}
					}
				}
			}
		}
	}
	return
}
func (v *regionVariant) plausible(p pixels, s thumbnail, peak int) bool {
	for i, a := range v.sig {
		if delta(s[i], a) > peak {
			return false
		}
	}
	for _, point := range v.landmarks {
		n := int(point.y)*p.stride + int(point.x)
		for k, a := range point.color {
			if delta(p.p[k][n], a) > peak {
				return false
			}
		}
	}
	return true
}

func (k variantKey) bucket() variantKey {
	k.y /= 16
	k.cb /= 32
	k.cr /= 32
	k.contrast /= 32
	return k
}

func (c *variantCache) find(p pixels, t int, noise noiseRange) *regionVariant {
	if len(c.byID) == 0 || p.w*p.h < 16 {
		return nil
	}
	sig, key := variantFeatures(p)
	return c.lookup(p, t, sig, key, noise)
}

func (c *variantCache) lookup(p pixels, t int, sig thumbnail, key variantKey, noise noiseRange) *regionVariant {
	center := key.bucket()
	d := max(8, 2*t, noise[0], noise[1], noise[2])
	var pending *regionVariant
	check := func(k variantKey) *regionVariant {
		group := c.buckets[k]
		for i := len(group) - 1; i >= 0; i-- {
			v := group[i]
			if !v.plausible(p, sig, d) || !noise.matches(p, v.px, t) {
				continue
			}
			if v.confirmed {
				return v
			}
			pending = v
		}
		return nil
	}
	if v := check(center); v != nil {
		return v
	}
	// The mean of a valid match can cross a quantizer boundary. Probe every
	// neighbouring bucket reachable within the maximum allowed pixel error.
	for y := max(0, key.y-d) / 16; y <= min(255, key.y+d)/16; y++ {
		for cb := max(0, key.cb-d) / 32; cb <= min(255, key.cb+d)/32; cb++ {
			for cr := max(0, key.cr-d) / 32; cr <= min(255, key.cr+d)/32; cr++ {
				for contrast := max(0, key.contrast-d) / 32; contrast <= min(255, key.contrast+d)/32; contrast++ {
					k := variantKey{key.w, key.h, y, cb, cr, contrast}
					if k != center {
						if v := check(k); v != nil {
							return v
						}
					}
				}
			}
		}
	}
	return pending
}

func (e *RegionEncoder) saveVariant(b []byte, r image.Rectangle, p pixels) []byte {
	c := &e.variants
	t := max(4, (100-e.quality)*16/100)
	sig, key := variantFeatures(p)
	if v := c.lookup(p, t, sig, key, e.cameraNoise.region(r)); v != nil {
		c.recent.MoveToFront(v.recent)
		return b
	}
	cost := variantCost(p.w, p.h)
	if cost > variantBudget {
		return b
	}
	start := len(b)
	if c.byID == nil {
		c.byID = make(map[uint64]*regionVariant)
		c.buckets = make(map[variantKey][]*regionVariant)
		c.pending = make(map[uint64][]uint64)
	}
	for c.bytes+cost > variantBudget {
		v := c.recent.Back().Value.(*regionVariant)
		c.recent.Remove(v.recent)
		delete(c.byID, v.id)
		group := c.buckets[v.key]
		i := slices.Index(group, v)
		group = slices.Delete(group, i, i+1)
		if len(group) == 0 {
			delete(c.buckets, v.key)
		} else {
			c.buckets[v.key] = group
		}
		c.bytes -= variantCost(v.px.w, v.px.h)
		e.Stats.VariantEvictions++
		b = binary.AppendUvarint(append(b, forgetVariant), v.id)
	}
	c.next++
	px := compact(p.bytes(), p.w, p.h)
	v := &regionVariant{regionSample: regionSample{c.next, px}, sig: sig, landmarks: landmarks(px), key: key.bucket()}
	v.recent = c.recent.PushFront(v)
	c.byID[v.id] = v
	c.buckets[v.key] = append(c.buckets[v.key], v)
	c.bytes += cost
	c.pending[e.seq+1] = append(c.pending[e.seq+1], v.id)
	b = append(b, command(storeVariant, r, e.bounds.Dx())...)
	b = binary.AppendUvarint(b, v.id)
	e.Stats.Saves++
	e.Stats.Learned++
	e.Stats.Payload.Definitions += len(b) - start
	return b
}

func (e *RegionEncoder) variantEdit(r image.Rectangle, v *regionVariant) regionEdit {
	b := binary.AppendUvarint(command(useVariant, r, e.bounds.Dx()), v.id)
	if !v.confirmed {
		b = paint(r, e.bounds.Dx(), v.px, v.id)
		b[0] = defineVariant
	}
	return regionEdit{r, b, v.px, v.id}
}

// Stage dictionary edits until the entire packet has decoded successfully.
type variantEdits struct {
	base, changes map[uint64]regionSample
	bytes         int
}

func (a *variantEdits) get(id uint64) regionSample {
	if v, ok := a.changes[id]; ok {
		return v
	}
	return a.base[id]
}
func (a *variantEdits) set(id uint64, v regionSample) {
	if a.changes == nil {
		a.changes = make(map[uint64]regionSample)
	}
	a.changes[id] = v
}
func (a *variantEdits) commit() map[uint64]regionSample {
	if len(a.changes) > 0 && a.base == nil {
		a.base = make(map[uint64]regionSample)
	}
	for id, v := range a.changes {
		if v.id == 0 {
			delete(a.base, id)
		} else {
			a.base[id] = v
		}
	}
	return a.base
}

func (e *RegionEncoder) VariantState() (groups, variants int) {
	return len(e.variants.buckets), len(e.variants.byID)
}
