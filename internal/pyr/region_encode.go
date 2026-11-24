package pyr

import (
	"encoding/binary"
	"errors"
	"image"
	"slices"
	"sort"
)

type RegionStats struct {
	Saves, Uses, Moves, Refined, Entries, Bytes int
	ThermalFrames, ColdPixels                   int
	Replaced, Expired, Merged, Learned          int
	VariantHits, VariantEvictions               int
	Payload                                     RegionPayload
}

// RegionPayload counts bytes and referenced pixels in the current packet.
type RegionPayload struct {
	Pixels, References, Definitions, Moves, Refinements int
	ReferencedPixels, HotReferencedPixels               int
}

const ThermalFrames = thermalFrames
const cacheTTL = 10 * thermalFrames

type localRegion struct {
	regionSample
	sig          thumbnail
	ack, visible bool
	at           image.Point
	last, uses   uint64
	created      uint64
}
type RegionEncoder struct {
	DisableCache       bool // A/B control; motion, quantization and refinements stay enabled
	Stats              RegionStats
	bounds             image.Rectangle
	tick, seq          uint64
	watchlist          []candidateRegion
	mask               []byte
	coldDelay          []byte
	cameraNoise        cameraNoise
	usedCache          []byte
	source, prev, work pixels
	sourceFrame        *image.YCbCr
	thermalPrev        *image.YCbCr
	thermalAge         []uint16
	thermalActivity    []uint16
	thermalHistory     []byte
	thermalHistoryStep int
	thermalTick        uint64
	thermalSum         [3][]uint32
	thermalImage       *image.RGBA
	thermalCount       int
	shown              *image.YCbCr
	slots              [regionSlots]localRegion
	pending            map[uint64][]uint64
	serial             uint64
	credit             int
	quality            int
	tree               *thermalRegion
	heatCounts         thermalCounts
	merge              regionMerge
	variants           variantCache
}

func (e *RegionEncoder) Picture() *image.YCbCr { return e.shown }
func (e *RegionEncoder) Sequence() uint64      { return e.seq }

func (e *RegionEncoder) CacheState() (confirmed, visible int) {
	for i := range e.slots {
		s := &e.slots[i]
		if s.ack {
			confirmed++
			if s.visible {
				visible++
			}
		}
	}
	return
}

// Restart at an independent frame, keeping packet numbers monotonic so
// late traffic from before the restart cannot change the new picture.
func (e *RegionEncoder) ForceKeyframe() { e.shown = nil }
func (e *RegionEncoder) Acknowledge(b []byte) {
	if len(b) != 8 {
		return
	}
	seq := le.Uint64(b)
	for _, id := range e.variants.pending[seq] {
		if v := e.variants.byID[id]; v != nil {
			v.confirmed = true
		}
	}
	delete(e.variants.pending, seq)
	for _, id := range e.pending[seq] {
		s := &e.slots[id%regionSlots]
		if s.id == id {
			s.ack = true
		}
	}
	delete(e.pending, seq)
	e.finishMerge()
}

func (e *RegionEncoder) expireCache() {
	for i := range e.slots {
		if e.slots[i].id == 0 {
			continue
		}
		if e.mergeProtects(e.slots[i].id) {
			continue
		}
		if e.tick-e.slots[i].last <= cacheTTL {
			continue
		}
		e.slots[i] = localRegion{}
		e.Stats.Entries--
		e.Stats.Expired++
	}
}

type regionEdit struct {
	r    image.Rectangle
	data []byte
	px   pixels
	id   uint64
}

func (e *RegionEncoder) shortlist(p pixels, t int) []*localRegion {
	sig := signature(p)
	var best [4]*localRegion
	var scores [4]int
	for i := range e.slots {
		s := &e.slots[i]
		if s.id == 0 || s.px.w != p.w || s.px.h != p.h {
			continue
		}
		v := distance(sig, s.sig)
		if v > len(sig)*(2*t+2) {
			continue
		}
		for j := range best {
			if best[j] == nil || v < scores[j] {
				copy(best[j+1:], best[j:])
				copy(scores[j+1:], scores[j:])
				best[j], scores[j] = s, v
				break
			}
		}
	}
	n := 0
	for n < len(best) && best[n] != nil {
		n++
	}
	return best[:n]
}

func (e *RegionEncoder) reuse(r image.Rectangle, s *localRegion) regionEdit {
	var b []byte
	if s.ack {
		b = binary.AppendUvarint(command(useRegion, r, e.bounds.Dx()), s.id)
	} else {
		b = paint(r, e.bounds.Dx(), s.px, s.id)
	}
	return regionEdit{r, b, s.px, s.id}
}

func (e *RegionEncoder) crop(r image.Rectangle, s *localRegion) regionEdit {
	off := r.Min.Sub(s.at)
	data := binary.AppendUvarint(command(cropRegion, r, e.bounds.Dx()), s.id)
	data = binary.AppendUvarint(data, uint64(off.Y*s.px.w+off.X))
	return regionEdit{r, data, s.px.at(off.X, off.Y, r.Dx(), r.Dy()), s.id}
}

func quantized(p pixels, step int) pixels {
	if step == 1 {
		return p
	}
	dst := compact(p.bytes(), p.w, p.h)
	for _, plane := range dst.p {
		for i, v := range plane {
			plane[i] = byte(min(255, (int(v)+step/2)/step*step))
		}
	}
	return dst
}
func (e *RegionEncoder) plan(r image.Rectangle, t, variantTolerance int, shift image.Point) regionEdit {
	p := view(e.source, r)
	if e.prev.w != 0 && matches(p, view(e.work, r), t) {
		return regionEdit{}
	}
	var best regionEdit
	if !e.DisableCache {
		if v := e.variants.find(p, variantTolerance, e.cameraNoise.region(r)); v != nil {
			best = e.variantEdit(r, v)
			if v.confirmed {
				if variantTolerance > t && matches(p, view(e.work, r), variantTolerance) {
					return regionEdit{}
				}
				return best
			}
		}
	}
	if !e.DisableCache && e.Stats.Entries > 0 {
		for _, s := range e.shortlist(p, t) {
			if matches(p, s.px, t) {
				c := e.reuse(r, s)
				if len(best.data) == 0 || len(c.data) < len(best.data) {
					best = c
				}
				if s.ack {
					break
				}
			}
		}
	}
	// Occlusion often exposes just a piece of a saved background.
	if len(best.data) == 0 && !e.DisableCache {
		for i := range e.slots {
			s := &e.slots[i]
			if !s.ack {
				continue
			}
			off := r.Min.Sub(s.at)
			if off.X < 0 || off.Y < 0 || off.X+r.Dx() > s.px.w || off.Y+r.Dy() > s.px.h {
				continue
			}
			crop := s.px.at(off.X, off.Y, r.Dx(), r.Dy())
			if matches(p, crop, t) {
				best = e.crop(r, s)
				break
			}
		}
	}
	if e.prev.w != 0 {
		if src := r.Sub(shift); shift != (image.Point{}) && src.In(e.bounds) {
			if q := view(e.prev, src); matches(p, q, t) {
				data := binary.AppendUvarint(command(moveRegion, r, e.bounds.Dx()), uint64(src.Min.Y*e.bounds.Dx()+src.Min.X))
				if len(best.data) == 0 || len(data) < len(best.data) {
					return regionEdit{r, data, q, 0}
				}
				return best
			}
		}
		sig := signature(p)
	search:
		for d := 1; d <= 3; d++ {
			for dx := -d; dx <= d; dx++ {
				dy := d - abs(dx)
				for sign := 1; sign >= -1; sign -= 2 {
					src := r.Add(image.Pt(dx, sign*dy))
					if src.In(e.bounds) {
						q := view(e.prev, src)
						if distance(sig, signature(q)) <= len(sig)*(2*t+2) && matches(p, q, t) {
							b := binary.AppendUvarint(command(moveRegion, r, e.bounds.Dx()), uint64(src.Min.Y*e.bounds.Dx()+src.Min.X))
							if len(best.data) == 0 || len(b) < len(best.data) {
								best = regionEdit{r, b, q, 0}
							}
							break search
						}
					}
					if dy == 0 {
						break
					}
				}
			}
		}
	}
	if len(best.data) > 0 {
		return best
	}
	return regionEdit{r: r}
}

func (e *RegionEncoder) apply(b []byte, edit regionEdit) []byte {
	view(e.work, edit.r).put(edit.px)
	cached := edit.data[0] == useVariant || edit.data[0] == useRegion || edit.data[0] == cropRegion
	if cached && e.usedCache == nil {
		e.usedCache = make([]byte, len(e.mask))
	}
	if e.usedCache != nil {
		w := e.bounds.Dx()
		for y := edit.r.Min.Y; y < edit.r.Max.Y; y++ {
			row := e.usedCache[y*w+edit.r.Min.X : y*w+edit.r.Max.X]
			if cached {
				for i := range row {
					row[i] = 1
				}
			} else {
				clear(row)
			}
		}
	}
	switch edit.data[0] {
	case useVariant, defineVariant:
		v := e.variants.byID[edit.id]
		e.variants.recent.MoveToFront(v.recent)
		if edit.data[0] == useVariant {
			e.Stats.VariantHits++
		}
		if edit.data[0] == defineVariant {
			e.Stats.Payload.Definitions += len(edit.data)
			e.variants.pending[e.seq+1] = append(e.variants.pending[e.seq+1], v.id)
		}
	case useRegion, defineRegion, cropRegion:
		s := &e.slots[edit.id%regionSlots]
		s.last = e.tick
		if edit.data[0] != cropRegion {
			s.at = edit.r.Min
			s.visible = true
		}
		if edit.data[0] == defineRegion {
			e.Stats.Payload.Definitions += len(edit.data)
			e.pending[e.seq+1] = append(e.pending[e.seq+1], s.id)
		} else {
			s.uses++
		}
	case moveRegion:
		e.Stats.Moves++
		e.Stats.Payload.Moves += len(edit.data)
	case paintRaw, paintPacked:
		e.Stats.Payload.Pixels += len(edit.data)
	}
	if cached {
		e.Stats.Uses++
		e.Stats.Payload.References += len(edit.data)
		e.Stats.Payload.ReferencedPixels += edit.r.Dx() * edit.r.Dy()
		for y := edit.r.Min.Y; y < edit.r.Max.Y; y++ {
			off := y * e.bounds.Dx()
			for _, activity := range e.thermalActivity[off+edit.r.Min.X : off+edit.r.Max.X] {
				if activity >= thermalActive {
					e.Stats.Payload.HotReferencedPixels++
				}
			}
		}
	}
	return append(b, edit.data...)
}

func (e *RegionEncoder) encodeUpdate(b []byte, r image.Rectangle, t, step int, shift image.Point, key bool) []byte {
	if r.Empty() {
		return b
	}
	edit := e.plan(r, t, t, shift)
	if edit.r.Empty() {
		return b
	}
	if len(edit.data) != 0 {
		return e.apply(b, edit)
	}
	if !key {
		if a, c, ok := e.splitUpdate(r); ok {
			b = e.encodeUpdate(b, a, t, step, shift, false)
			return e.encodeUpdate(b, c, t, step, shift, false)
		}
	}
	p := quantized(view(e.source, r), step)
	b = e.apply(b, regionEdit{r, paint(r, e.bounds.Dx(), p, 0), p, 0})
	if !e.DisableCache {
		if key {
			b = e.save(b, r, p)
		} else if e.tree == nil && r.Dx()*r.Dy() >= 16 && min(r.Dx(), r.Dy()) >= 2 {
			b = e.saveVariant(b, r, p)
		}
	}
	return b
}

func (e *RegionEncoder) save(b []byte, r image.Rectangle, p pixels) []byte {
	b, _ = e.saveSnapshot(b, r, p, nil)
	return b
}

func (e *RegionEncoder) saveSnapshot(b []byte, r image.Rectangle, p pixels, keep []uint64) ([]byte, uint64) {
	tolerance := max(4, (100-e.quality)*16/100)
	for i := range e.slots {
		s := &e.slots[i]
		if s.id != 0 && s.rect() == r && matches(s.px, p, tolerance) {
			s.last = e.tick
			return b, 0
		}
	}
	slot := -1
	// Reused samples survive short runs of one-off changes in the same bank.
	value := func(s *localRegion) uint64 { return s.last + 90*min(10, s.uses) }
	capacity := slotCapacity(0)
	for i := range e.slots {
		if slotCapacity(i) >= r.Dx()*r.Dy() {
			capacity = slotCapacity(i)
		}
	}
	for i := range e.slots {
		if slotCapacity(i) != capacity {
			continue
		}
		if id := e.slots[i].id; e.mergeProtects(id) || slices.Contains(keep, id) {
			continue
		}
		if e.slots[i].id == 0 {
			slot = i
			break
		}
		// A new thermal variant gets a full observation window to recur.
		if e.tree != nil && e.tick-e.slots[i].created < thermalFrames {
			continue
		}
		if slot < 0 || value(&e.slots[i]) < value(&e.slots[slot]) {
			slot = i
		}
	}
	if slot < 0 {
		return b, 0
	}
	if e.slots[slot].id == 0 {
		e.Stats.Entries++
	} else {
		e.Stats.Replaced++
	}
	e.serial++
	id := e.serial*regionSlots + uint64(slot)
	px := compact(p.bytes(), p.w, p.h)
	e.slots[slot] = localRegion{regionSample: regionSample{id, px}, sig: signature(px), at: r.Min, last: e.tick, created: e.tick, visible: true}
	e.pending[e.seq+1] = append(e.pending[e.seq+1], id)
	e.Stats.Saves++
	definition := binary.AppendUvarint(command(saveRegion, r, e.bounds.Dx()), id)
	e.Stats.Payload.Definitions += len(definition)
	return append(b, definition...), id
}

func (e *RegionEncoder) improve(b []byte, noise int) []byte {
	list := e.watchlist
	e.watchlist = nil
	sort.SliceStable(list, func(i, j int) bool {
		return list[i].r.Dx()*list[i].r.Dy() > list[j].r.Dx()*list[j].r.Dy()
	})
	for _, c := range list {
		if len(e.watchlist) >= regionSlots {
			break
		}
		if !e.regionStillCold(c.r) {
			continue
		}
		if e.credit < 16 {
			e.watchlist = append(e.watchlist, c)
			continue
		}
		part := c.r
		part.Min.Y += c.nextRow
		// Refinement can span packets without changing the element geometry.
		// Bound a refinement even after a long idle period with unused credit.
		limit := min(e.credit, max(1024, e.bounds.Dx()*e.bounds.Dy()/8))
		rows := max(1, (limit-32)/(3*part.Dx()))
		refineTolerance := max(2, noise/3)
		if !matches(view(e.source, part), view(e.work, part), refineTolerance) {
			part.Max.Y = min(part.Max.Y, part.Min.Y+rows)
		}
		avg, ok := e.thermalMean(part)
		if !ok || !matches(avg, view(e.source, part), max(4, noise)) {
			continue
		}
		dst := view(e.work, part)
		start := len(b)
		if !matches(avg, dst, refineTolerance) {
			edit := paint(part, e.bounds.Dx(), avg, 0)
			if len(edit)+32 > e.credit {
				e.watchlist = append(e.watchlist, c)
				continue
			}
			b = append(b, edit...)
			dst.put(avg)
			if e.usedCache != nil {
				for y := part.Min.Y; y < part.Max.Y; y++ {
					clear(e.usedCache[y*e.work.w+part.Min.X : y*e.work.w+part.Max.X])
				}
			}
			e.Stats.Refined++
			e.Stats.Payload.Refinements += len(edit)
		}
		if part.Max.Y < c.r.Max.Y {
			c.nextRow = part.Max.Y - c.r.Min.Y
			e.watchlist = append(e.watchlist, c)
		} else if !e.DisableCache {
			b = e.save(b, c.r, view(e.work, c.r))
		}
		e.credit -= len(b) - start
	}
	return b
}

func (e *RegionEncoder) Encode(im *image.YCbCr, q int) ([]byte, error) {
	if im == nil || im.SubsampleRatio != image.YCbCrSubsampleRatio444 || !dimensions(im.Rect.Dx(), im.Rect.Dy()) {
		return nil, errors.New("pyr: invalid region frame")
	}
	w, h := im.Rect.Dx(), im.Rect.Dy()
	q = max(0, min(q, 100))
	key := e.shown == nil || e.bounds.Dx() != w || e.bounds.Dy() != h
	if key {
		*e = RegionEncoder{DisableCache: e.DisableCache, seq: e.seq, serial: e.serial, bounds: image.Rect(0, 0, w, h), mask: make([]byte, w*h), pending: make(map[uint64][]uint64)}
	}
	clear(e.usedCache)
	e.Stats.Bytes = 0
	e.Stats.Payload = RegionPayload{}
	if q != e.quality {
		e.watchlist = nil
		clear(e.coldDelay)
		e.quality = q
	}
	e.sourceFrame = copyFrame(e.sourceFrame, im)
	e.source = planes(e.sourceFrame)
	e.tick++
	step := 4 + (100-q)*20/100
	// Leave headroom above quantization error for small camera fluctuations.
	t := max(4, (100-q)*16/100)
	noise := max(1, (100-q)*6/100)
	var shift image.Point
	if e.thermalPrev != nil {
		prev := planes(e.thermalPrev)
		shift = estimateCameraShift(prev, e.source)
		if shift == (image.Point{}) {
			e.cameraNoise.observe(e.source, prev)
		}
	}
	e.observeThermal(e.source, noise)
	e.updateTree()
	next := image.NewYCbCr(e.bounds, image.YCbCrSubsampleRatio444)
	e.work = planes(next)
	if !key {
		e.prev = planes(e.shown)
		e.work.put(e.prev)
	}
	b := make([]byte, regionHeader)
	var areas []image.Rectangle
	if key {
		areas = []image.Rectangle{e.bounds}
	} else {
		e.scheduleUpdates(t, step/2)
		var covered image.Rectangle
		b, covered = e.trackRegions(b, shift, t)
		e.expireCache()
		if e.tree != nil && (shift == (image.Point{}) || covered.Empty()) {
			if !covered.Empty() {
				e.dropRestoredUpdates(t)
			}
			b = e.encodeTree(b, e.tree, t, step, shift)
		} else if covered.Empty() {
			areas = components(e.mask, w, e.bounds)
		} else {
			e.dropRestoredUpdates(t)
			// Newly exposed edges can form one L-shaped component whose
			// bounding box includes the background we just restored.
			for _, remaining := range [...]image.Rectangle{
				image.Rect(0, 0, w, covered.Min.Y),
				image.Rect(0, covered.Max.Y, w, h),
				image.Rect(0, covered.Min.Y, covered.Min.X, covered.Max.Y),
				image.Rect(covered.Max.X, covered.Min.Y, w, covered.Max.Y),
				covered,
			} {
				areas = append(areas, components(e.mask, w, remaining)...)
			}
		}
	}
	for _, r := range areas {
		b = e.encodeUpdate(b, r, t, step, shift, key)
	}
	if e.tree != nil && e.thermalCount == thermalFrames && (e.tick-thermalFrames)%8 == 0 {
		b = e.collectCold(b, e.tree, t)
	}
	// Detail may accumulate bandwidth credit only while motion is cheap.
	allowance := max(128, w*h/16)
	e.credit = min(3*w*h+128, e.credit+max(0, allowance-(len(b)-regionHeader)))
	if e.thermalCount >= thermalFrames && e.tick%coldUpdateDelay == 0 && len(b)-regionHeader < allowance {
		b = e.improve(b, min(t, noise))
	}
	b = e.mergeColdRegions(b)
	if !key && len(b) == regionHeader {
		return nil, nil
	}
	e.seq++
	delete(e.pending, e.seq-256)
	delete(e.variants.pending, e.seq-256)
	copy(b, "PYRC")
	le.PutUint64(b[4:], e.seq)
	if key {
		b[12] = 1
	}
	le.PutUint16(b[13:], uint16(w))
	le.PutUint16(b[15:], uint16(h))
	e.shown = next
	e.Stats.Bytes = len(b)
	return b, nil
}
