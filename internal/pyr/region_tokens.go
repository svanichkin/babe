package pyr

import (
	"encoding/binary"
	"image"
)

// A small encoder-only history records recurring descriptors before spending
// a shared ID. Four ways per set keep unrelated shapes from displacing each
// other on every observation. Candidates contain no full-resolution pixels.
type variantObservation struct {
	key  variantKey
	sig  thumbnail
	tick uint64
}
type variantHistory [1024][4]variantObservation

func (h *variantHistory) recurring(key variantKey, sig thumbnail, tick uint64, t int) bool {
	// Group by geometry and coarse structure. Colour comes into the descriptor
	// check, so nearby colours on either side of a bucket boundary can recur.
	bucket := key.bucket()
	hash := uint32(key.w)*73856093 ^ uint32(key.h)*19349663 ^ uint32(bucket.contrast)*83492791
	set := &h[hash%uint32(len(h))]
	oldest := &set[0]
	for i := range set {
		c := &set[i]
		if c.tick < oldest.tick {
			oldest = c
		}
		if c.tick == 0 || tick-c.tick > cacheTTL || c.key.w != key.w || c.key.h != key.h {
			continue
		}
		if distance(c.sig, sig) <= len(sig)*t {
			repeat := c.tick != tick
			c.tick = tick
			return repeat
		}
	}
	*oldest = variantObservation{key, sig, tick}
	return false
}

func (e *RegionEncoder) learnRecurring(b []byte, r image.Rectangle, p pixels) []byte {
	t := max(4, (100-e.quality)*16/100)
	sig, key := variantFeatures(p)
	if !e.history.recurring(key, sig, e.tick, t) {
		return b
	}
	return e.saveVariant(b, r, p)
}

func adjusted(v byte, offset int) byte { return byte(max(0, min(255, int(v)+offset))) }
func putTint(dst, src pixels, offset [3]int) {
	for k, d := range offset {
		for y := 0; y < dst.h; y++ {
			out := dst.p[k][y*dst.stride:][:dst.w]
			in := src.p[k][y*src.stride:][:src.w]
			for x, v := range in {
				out[x] = adjusted(v, d)
			}
		}
	}
}

// A prototype can describe the same texture under different illumination.
// ID zero predicts from the previous decoded frame at this position.
func (e *RegionEncoder) tinted(r image.Rectangle, t int) regionEdit {
	p := view(e.source, r)
	if e.prev.w == 0 || p.w*p.h < 16 {
		return regionEdit{}
	}
	sig, _ := variantFeatures(p)
	test := func(base pixels, features thumbnail, id uint64) regionEdit {
		var offsets [3]int
		for k := range offsets {
			sum := 0
			for j := 0; j < 9; j++ {
				sum += int(sig[k*9+j]) - int(features[k*9+j])
			}
			offsets[k] = sum / 9
			if abs(offsets[k]) > 48 {
				return regionEdit{}
			}
			for j := 0; j < 9; j++ {
				if delta(sig[k*9+j], adjusted(features[k*9+j], offsets[k])) > 2*t {
					return regionEdit{}
				}
			}
		}
		if offsets == ([3]int{}) {
			if id != 0 && matches(p, base, t) {
				return e.variantEdit(r, e.variants.byID[id])
			}
			return regionEdit{}
		}
		// Reject locally before allocating a reconstructed patch.
		for k, d := range offsets {
			for y := 0; y < p.h; y += 4 {
				for x := 0; x < p.w; x += 4 {
					w, h := min(4, p.w-x), min(4, p.h-y)
					sum := 0
					for j := 0; j < h; j++ {
						left := p.p[k][(y+j)*p.stride+x:][:w]
						right := base.p[k][(y+j)*base.stride+x:][:w]
						for i, v := range left {
							err := delta(v, adjusted(right[i], d))
							if err > max(8, 2*t) {
								return regionEdit{}
							}
							sum += err
						}
					}
					if sum > w*h*t {
						return regionEdit{}
					}
				}
			}
		}
		recon := compact(make([]byte, 3*p.w*p.h), p.w, p.h)
		putTint(recon, base, offsets)
		b := binary.AppendUvarint(command(tintVariant, r, e.bounds.Dx()), id)
		for _, d := range offsets {
			b = append(b, byte(int8(d)))
		}
		return regionEdit{r, b, recon, id}
	}
	prev := view(e.prev, r)
	prevSig, _ := variantFeatures(prev)
	if ed := test(prev, prevSig, 0); len(ed.data) > 0 {
		return ed
	}
	if e.DisableCache || len(e.variants.byHash) == 0 {
		return regionEdit{}
	}
	var edit regionEdit
	e.variants.hashGroups(regionHashKey{p.w, p.h, regionHash(p)}, func(group []*regionVariant) bool {
		for i := len(group) - 1; i >= max(0, len(group)-8); i-- {
			v := group[i]
			if v.confirmed {
				if found := test(v.px, v.sig, v.id); len(found.data) > 0 {
					edit = found
					e.Stats.HashHits++
					return true
				}
			}
		}
		return false
	})
	return edit
}

// Use a shared solid-colour primitive when its three parameters reproduce
// every local neighbourhood within the normal reconstruction tolerance.
func solidEdit(p pixels, r image.Rectangle, frameWidth, t int) regionEdit {
	if p.w*p.h < 2 {
		return regionEdit{}
	}
	var color [3]byte
	for k, plane := range p.p {
		lo, hi, sum := 255, 0, 0
		for y := 0; y < p.h; y++ {
			for _, v := range plane[y*p.stride:][:p.w] {
				lo = min(lo, int(v))
				hi = max(hi, int(v))
				sum += int(v)
			}
			if hi-lo > 4*t {
				return regionEdit{}
			}
		}
		avg := (sum + p.w*p.h/2) / (p.w * p.h)
		if max(avg-lo, hi-avg) > 2*t {
			return regionEdit{}
		}
		color[k] = byte(avg)
	}
	recon := compact(make([]byte, 3*p.w*p.h), p.w, p.h)
	putSolid(recon, color)
	if !matches(p, recon, t) {
		return regionEdit{}
	}
	b := append(command(solidRegion, r, frameWidth), color[:]...)
	return regionEdit{r: r, data: b, px: recon}
}

func putSolid(dst pixels, color [3]byte) {
	for k, v := range color {
		for y := 0; y < dst.h; y++ {
			row := dst.p[k][y*dst.stride:][:dst.w]
			for x := range row {
				row[x] = v
			}
		}
	}
}
