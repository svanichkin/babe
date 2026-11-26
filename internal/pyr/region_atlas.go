package pyr

import (
	"encoding/binary"
	"image"
)

// Snapshot slots are immutable decoded pictures. Both endpoints capture them
// on the same packet sequence. Only the encoder builds the search index.
const atlasInterval = 8
const atlasSlots = 2

// Final provenance for each output pixel. keepSource is local to an edit:
// preserve the label already on the canvas when a token skips that pixel.
const (
	rawSource byte = iota
	regionSource
	colorSource
	motionSource
	textureSource
	keepSource
	channelSource
)

func dictionarySource(kind byte) bool {
	return kind == regionSource || kind == colorSource || kind == textureSource || kind == channelSource
}

type atlasSlot struct {
	frame     *image.YCbCr
	seq       uint64
	confirmed bool
}

type atlasSearch struct {
	seq uint64
	p   pixels
	// Four candidate origins per texture bucket. Positions are stored plus one.
	texture   [2][65536][4]uint32
	structure [2][1 << regionHashBits][4]uint32
	palette   atlasPalette
}

func atlasColor(p pixels, i int) uint16 {
	return uint16(p.p[0][i]>>3)<<10 | uint16(p.p[1][i]>>3)<<5 | uint16(p.p[2][i]>>3)
}

func textureBucket(p pixels, x, y, side int) uint16 {
	return colorTextureBucket(p, x, y, side, regionHash(p.at(x, y, side, side)))
}
func colorTextureBucket(p pixels, x, y, side int, key uint16) uint16 {
	hash := uint32(key)
	color := uint32(atlasColor(p, (y+side/2)*p.stride+x+side/2))
	return uint16((hash*2654435761 ^ color*2246822519) >> 16)
}

// Both endpoints enumerate occupied YCbCr bins in the same order. Each ID
// resolves to an actual pixel in the confirmed snapshot.
type atlasPalette struct {
	pages        []atlasPage
	pageStride   int
	channels     [3][]byte
	channelIndex [3][256]byte
	shapes       shapeBook
	pos          [32768]uint32
	rank         [32768]int
	keys         []uint16
}

func (c *atlasPalette) build(p pixels) {
	c.shapes.build(p)
	clear(c.pos[:])
	c.keys = c.keys[:0]
	for y := 0; y < p.h; y++ {
		for x := 0; x < p.w; x++ {
			i := y*p.stride + x
			c.pos[atlasColor(p, i)] = uint32(y*p.w + x + 1)
		}
	}
	for k, plane := range p.p {
		var seen [256]bool
		for y := 0; y < p.h; y++ {
			for _, value := range plane[y*p.stride:][:p.w] {
				seen[value] = true
			}
		}
		c.channels[k] = c.channels[k][:0]
		for v, ok := range seen {
			if ok {
				c.channels[k] = append(c.channels[k], byte(v))
			}
		}
		idx := 0
		for v := range 256 {
			for idx+1 < len(c.channels[k]) && abs(v-int(c.channels[k][idx+1])) < abs(v-int(c.channels[k][idx])) {
				idx++
			}
			c.channelIndex[k][v] = byte(idx)
		}
	}
	for key, pos := range c.pos {
		if pos != 0 {
			c.rank[key] = len(c.keys)
			c.keys = append(c.keys, uint16(key))
		}
	}
	c.buildPages(p)
}
func (c *atlasPalette) nearest(p pixels, i int, src pixels, t int) (int, bool) {
	k := int(atlasColor(p, i))
	candidate := func(key int) bool {
		pos := c.pos[key]
		if pos == 0 {
			return false
		}
		j := int(pos - 1)
		return delta(p.p[0][i], src.p[0][j]) <= t && delta(p.p[1][i], src.p[1][j]) <= t && delta(p.p[2][i], src.p[2][j]) <= t
	}
	if candidate(k) {
		return c.rank[k], true
	}
	y, cb, cr := k>>10, (k>>5)&31, k&31
	for j := max(0, y-1); j <= min(31, y+1); j++ {
		for u := max(0, cb-1); u <= min(31, cb+1); u++ {
			for v := max(0, cr-1); v <= min(31, cr+1); v++ {
				key := (j << 10) | (u << 5) | v
				if key != k && candidate(key) {
					return c.rank[key], true
				}
			}
		}
	}
	return 0, false
}
func (a *atlasSearch) index(slot atlasSlot) {
	a.seq, a.p = slot.seq, planes(slot.frame)
	a.palette.build(a.p)
	for i := range a.texture {
		clear(a.texture[i][:])
		clear(a.structure[i][:])
	}
	p := a.p
	for y := 0; y < p.h; y += 2 {
		for x := 0; x < p.w; x += 2 {
			pos := uint32(y*p.w + x + 1)
			for i, side := range [...]int{2, 4} {
				if x+side > p.w || y+side > p.h {
					continue
				}
				key := regionHash(p.at(x, y, side, side))
				b := &a.texture[i][colorTextureBucket(p, x, y, side, key)]
				b[3], b[2], b[1], b[0] = b[2], b[1], b[0], pos
				h := &a.structure[i][key]
				h[3], h[2], h[1], h[0] = h[2], h[1], h[0], pos
			}
		}
	}
}

func (e *RegionEncoder) selectAtlas() {
	e.atlasIndex = -1
	if e.DisableCache {
		return
	}
	for i, s := range e.atlas {
		if s.confirmed && (e.atlasIndex < 0 || s.seq > e.atlas[e.atlasIndex].seq) {
			e.atlasIndex = i
		}
	}
	if e.atlasIndex >= 0 {
		if e.search == nil {
			e.search = new(atlasSearch)
		}
		slot := e.atlas[e.atlasIndex]
		if e.search.seq != slot.seq {
			e.search.index(slot)
		}
	}
}

// Zero splits the current rectangle. Tokens 1..49 address nearby origins.
const (
	atlasFill = 50 + iota
	atlasShape
	atlasKeep
	atlasTexture
	atlasLongShape
	atlasAbsolute
)

// Interleaved palette ranks can consume two times the palette size.
const channelToken = 2*32768 + 1

func atlasToken(x, y, sx, sy, w int) uint64 {
	dx, dy := sx-x, sy-y
	if abs(dx) <= 3 && abs(dy) <= 3 {
		return uint64(1 + (dy+3)*7 + dx + 3)
	}
	return atlasAbsolute + uint64(sy*w+sx)
}

func atlasSample(src pixels, r image.Rectangle, token uint64) (pixels, bool) {
	var sx, sy int
	switch {
	case token > 0 && token < atlasFill:
		sx = r.Min.X + int((token-1)%7) - 3
		sy = r.Min.Y + int((token-1)/7) - 3
	case token >= atlasAbsolute && token-atlasAbsolute < uint64(src.w*src.h):
		pos := int(token - atlasAbsolute)
		sx, sy = pos%src.w, pos/src.w
	default:
		return pixels{}, false
	}
	if sx < 0 || sy < 0 || sx+r.Dx() > src.w || sy+r.Dy() > src.h {
		return pixels{}, false
	}
	return src.at(sx, sy, r.Dx(), r.Dy()), true
}

func atlasMatch(p pixels, src pixels, sx, sy, t int) bool {
	if sx < 0 || sy < 0 || sx+p.w > src.w || sy+p.h > src.h {
		return false
	}
	i := sy*src.stride + sx
	if p.w == 1 && p.h == 1 {
		return delta(p.p[0][0], src.p[0][i]) <= t && delta(p.p[1][0], src.p[1][i]) <= t && delta(p.p[2][0], src.p[2][i]) <= t
	}
	// A single luma error above the existing peak limit rejects the candidate.
	if delta(p.p[0][0], src.p[0][i]) > max(8, 2*t) {
		return false
	}
	return matches(p, src.at(sx, sy, p.w, p.h), t)
}

func (a *atlasSearch) search(p pixels, x, y, t int) (uint64, int, int, bool) {
	s := a.p
	for _, d := range [...]image.Point{{}, {X: -1}, {X: 1}, {Y: -1}, {Y: 1}, {X: -1, Y: -1}, {X: 1, Y: -1}, {X: -1, Y: 1}, {X: 1, Y: 1}, {X: -2}, {X: 2}, {Y: -2}, {Y: 2}} {
		sx, sy := x+d.X, y+d.Y
		if atlasMatch(p, s, sx, sy, t) {
			return atlasToken(x, y, sx, sy, s.w), sx, sy, true
		}
	}
	if side := min(p.w, p.h); side >= 2 {
		i, n := 0, 2
		if side >= 4 {
			i, n = 1, 4
		}
		for _, pos := range a.texture[i][textureBucket(p, 0, 0, n)] {
			if pos == 0 {
				break
			}
			sx, sy := int(pos-1)%s.w, int(pos-1)/s.w
			if atlasMatch(p, s, sx, sy, t) {
				return atlasToken(x, y, sx, sy, s.w), sx, sy, true
			}
		}
	}
	return 0, 0, 0, false
}

// Recursion is implicit on the wire. Each split bisects the longer edge.
func atlasSplit(r image.Rectangle) (image.Rectangle, image.Rectangle) {
	a, b := r, r
	if r.Dx() >= r.Dy() {
		a.Max.X = r.Min.X + min(r.Dx()-1, max(1, 2*((r.Dx()+2)/4)))
		b.Min.X = a.Max.X
	} else {
		a.Max.Y = r.Min.Y + min(r.Dy()-1, max(1, 2*((r.Dy()+2)/4)))
		b.Min.Y = a.Max.Y
	}
	return a, b
}

type atlasWriter struct {
	search                                                        *atlasSearch
	canvas                                                        pixels
	target, literalSource, output                                 pixels
	origin                                                        image.Point
	t                                                             int
	data                                                          []byte
	mask                                                          []byte
	blocks, singles, composed, literal, literalBytes, channelHits int
}

func (w *atlasWriter) write(r image.Rectangle) {
	p := view(w.target, r)
	loc := r.Add(w.origin)
	if atlasMatch(p, w.canvas, loc.Min.X, loc.Min.Y, w.t) {
		w.data = append(w.data, atlasKeep)
		view(w.output, r).put(view(w.canvas, loc))
		w.mark(r, keepSource)
		return
	}
	if token, sx, sy, ok := w.search.search(p, r.Min.X+w.origin.X, r.Min.Y+w.origin.Y, w.t); ok {
		if token >= atlasAbsolute {
			token += localAbsolute - atlasAbsolute
		}
		w.data = binary.AppendUvarint(w.data, token)
		view(w.output, r).put(w.search.p.at(sx, sy, p.w, p.h))
		if p.w*p.h == 1 {
			w.mark(r, colorSource)
			w.singles++
		} else {
			w.mark(r, regionSource)
			w.blocks += p.w * p.h
		}
		return
	}
	if w.relight(r, p) {
		return
	}
	if w.shape(r) {
		return
	}
	w.data = append(w.data, 0)
	if max(p.w, p.h) <= 2 {
		src := w.search.p
		pal := &w.search.palette
		for y := r.Min.Y; y < r.Max.Y; y++ {
			for x := r.Min.X; x < r.Max.X; x++ {
				i := y*w.target.stride + x
				j := (w.origin.Y+y)*src.stride + w.origin.X + x
				at := y*w.output.w + x
				if rank, ok := pal.nearest(w.target, i, src, w.t); ok {
					d := int64(rank - pal.rank[atlasColor(src, j)])
					id := pal.page(image.Pt(w.origin.X+x, w.origin.Y+y)).id(rank)
					if id >= 0 {
						if p.w*p.h == 1 {
							w.data[len(w.data)-1] = byte(localFill + id)
						} else {
							w.data = append(w.data, byte(1+id))
						}
					} else {
						w.data = binary.AppendUvarint(w.data, localChannelToken+1+(uint64(d<<1)^uint64(d>>63)))
					}
					pos := pal.pos[pal.keys[rank]] - 1
					for k := range src.p {
						w.output.p[k][at] = src.p[k][pos]
					}
					w.mask[at] = colorSource
					w.singles++
				} else {
					var ids [3]byte
					ok := true
					for k := range ids {
						v := w.target.p[k][i]
						ids[k] = pal.channelIndex[k][v]
						if delta(v, pal.channels[k][ids[k]]) > w.t {
							ok = false
							break
						}
					}
					if ok {
						w.data = append(w.data, localChannelToken)
						w.data = append(w.data, ids[:]...)
						for k, id := range ids {
							w.output.p[k][at] = pal.channels[k][id]
						}
						w.mask[at] = channelSource
						w.channelHits++
						continue
					}
					w.data = append(w.data, 0)
					for k := range src.p {
						v := w.literalSource.p[k][y*w.literalSource.stride+x]
						w.data = append(w.data, v)
						w.output.p[k][at] = v
					}
					w.literal++
					w.literalBytes += 4
				}
			}
		}
		return
	}
	a, b := atlasSplit(r)
	w.write(a)
	w.write(b)
}

func (w *atlasWriter) mark(r image.Rectangle, kind byte) {
	for y := r.Min.Y; y < r.Max.Y; y++ {
		row := w.mask[y*w.output.w+r.Min.X : y*w.output.w+r.Max.X]
		for x := range row {
			row[x] = kind
		}
	}
}

func readAtlas(b []byte, dst, src pixels, pal *atlasPalette, r image.Rectangle, local bool) ([]byte, error) {
	token, n := binary.Uvarint(b)
	if n <= 0 {
		return nil, errRegion
	}
	b = b[n:]
	if local && token >= atlasAbsolute {
		if token < localAbsolute {
			return readLocalToken(token, b, dst, src, pal, r)
		}
		token -= localAbsolute - atlasAbsolute
	}
	if token == atlasTexture {
		return readRelit(b, dst, src, pal, r, 0, -1)
	}
	if token == atlasKeep {
		return b, nil
	}
	if token == atlasShape || token == atlasLongShape {
		return readShape(b, dst, src, pal, r, token == atlasLongShape, -1)
	}
	if token == atlasFill {
		rank, used := binary.Uvarint(b)
		if used <= 0 || rank >= uint64(len(pal.keys)) {
			return nil, errRegion
		}
		pos := pal.pos[pal.keys[rank]] - 1
		putSolid(view(dst, r), [3]byte{src.p[0][pos], src.p[1][pos], src.p[2][pos]})
		return b[used:], nil
	}
	if token != 0 {
		sample, ok := atlasSample(src, r, token)
		if !ok {
			return nil, errRegion
		}
		view(dst, r).put(sample)
		return b, nil
	}
	if max(r.Dx(), r.Dy()) <= 2 {
		for y := r.Min.Y; y < r.Max.Y; y++ {
			for x := r.Min.X; x < r.Max.X; x++ {
				v, n := binary.Uvarint(b)
				if n <= 0 || v > channelToken+localChannelToken || (!local && v > channelToken) {
					return nil, errRegion
				}
				b = b[n:]
				i := y*dst.stride + x
				if (!local && v == channelToken) || (local && v == localChannelToken) {
					if len(b) < 3 {
						return nil, errRegion
					}
					for k, id := range b[:3] {
						if int(id) >= len(pal.channels[k]) {
							return nil, errRegion
						}
						dst.p[k][i] = pal.channels[k][id]
					}
					b = b[3:]
					continue
				}
				if v == 0 {
					if len(b) < 3 {
						return nil, errRegion
					}
					for k := range dst.p {
						dst.p[k][i] = b[k]
					}
					b = b[3:]
					continue
				}
				var rank int
				if local && v < localChannelToken {
					rank = int(pal.page(image.Pt(x, y))[v-1]) - 1
				} else {
					if local {
						v -= localChannelToken
					}
					d := int((v-1)>>1) ^ -int((v-1)&1)
					rank = pal.rank[atlasColor(src, y*src.stride+x)] + d
				}
				if rank < 0 || rank >= len(pal.keys) {
					return nil, errRegion
				}
				pos := pal.pos[pal.keys[rank]] - 1
				for k := range dst.p {
					dst.p[k][i] = src.p[k][pos]
				}
			}
		}
		return b, nil
	}
	a, c := atlasSplit(r)
	b, err := readAtlas(b, dst, src, pal, a, local)
	if err != nil {
		return nil, err
	}
	return readAtlas(b, dst, src, pal, c, local)
}

func (w *atlasWriter) fill(solid pixels) bool {
	pal := &w.search.palette
	src := w.search.p
	rank, ok := pal.nearest(solid, 0, src, w.t)
	if !ok {
		return false
	}
	pos := pal.pos[pal.keys[rank]] - 1
	putSolid(w.output, [3]byte{src.p[0][pos], src.p[1][pos], src.p[2][pos]})
	if !matches(w.target, w.output, w.t) {
		return false
	}
	if id := pal.page(w.origin).id(rank); id >= 0 {
		w.data = append(w.data, byte(localFill+id))
	} else {
		w.data = binary.AppendUvarint(append(w.data, atlasFill), uint64(rank))
	}
	w.singles = w.output.w * w.output.h
	w.mark(image.Rect(0, 0, w.output.w, w.output.h), colorSource)
	return true
}

func (e *RegionEncoder) applyAtlas(b []byte, edit regionEdit, target pixels, t, budget int) ([]byte, bool) {
	r := edit.r
	w, h := r.Dx(), r.Dy()
	slot := byte(e.atlasIndex)
	code := command(localRegion0+slot, r, e.work.w)
	if w*h == 1 {
		code = binary.AppendUvarint([]byte{localPoint0 + slot}, uint64(r.Min.Y*e.work.w+r.Min.X))
	}
	// Every terminal token writes both its samples and their provenance.
	// The finished patch is copied to the canvas before the next edit.
	size := w * h
	if cap(e.atlasScratch) < 4*size {
		e.atlasScratch = make([]byte, 4*size)
	}
	a := atlasWriter{search: e.search, canvas: e.work, target: target, literalSource: edit.px, output: compact(e.atlasScratch[:3*size], w, h), origin: r.Min,
		t: t, data: code, mask: e.atlasScratch[3*size : 4*size]}
	if edit.data[0] != solidRegion || !a.fill(edit.px) {
		a.write(image.Rect(0, 0, w, h))
	}
	if a.singles+a.blocks+a.composed+a.channelHits+a.literal == 0 {
		return b, true
	}
	if (budget >= 0 && (len(a.data) > budget || !matches(target, a.output, t))) || (a.literal == w*h && len(a.data) > len(edit.data)) {
		return b, false
	}
	view(e.work, r).put(a.output)
	if e.usedCache == nil {
		e.usedCache = make([]byte, len(e.mask))
	}
	p := &e.Stats.Payload
	for y := 0; y < h; y++ {
		i := (y+r.Min.Y)*e.work.w + r.Min.X
		row := a.mask[y*w:][:w]
		for j, kind := range row {
			if kind != keepSource {
				e.usedCache[i+j] = kind
			}
			if dictionarySource(kind) && e.thermalActivity[i+j] >= thermalActive {
				p.HotReferencedPixels++
			}
		}
	}
	p.AtlasBlockPixels += a.blocks
	p.AtlasSinglePixels += a.singles
	p.AtlasLiterals += a.literal
	p.ReferencedPixels += a.blocks + a.singles + a.composed + a.channelHits
	p.References += len(a.data) - a.literalBytes
	p.Pixels += a.literalBytes
	e.Stats.Uses++
	e.atlasSpans = append(e.atlasSpans, atlasSpan{len(b), len(b) + len(code), len(b) + len(a.data), r})
	return append(b, a.data...), true
}
