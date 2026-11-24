package pyr

import "slices"

type regionMerge struct {
	id, started uint64
	children    []uint64
}

func (e *RegionEncoder) finishMerge() {
	m := e.merge
	s := &e.slots[m.id%regionSlots]
	if m.id == 0 || s.id != m.id || !s.ack {
		return
	}
	for _, id := range m.children {
		child := &e.slots[id%regionSlots]
		if child.id == id && child.rect().In(s.rect()) {
			*child = localRegion{}
			e.Stats.Entries--
		}
	}
	e.Stats.Merged++
	e.merge = regionMerge{}
}

// Use one snapshot of a large cold rectangle to replace multiple smaller
// confirmed entries. Keep the old IDs available until the new ID is acknowledged.
func (e *RegionEncoder) mergeColdRegions(b []byte) []byte {
	if m := e.merge; m.id != 0 {
		if e.tick-m.started < thermalFrames {
			return b
		}
		if s := &e.slots[m.id%regionSlots]; s.id == m.id {
			*s = localRegion{}
			e.Stats.Entries--
			e.Stats.Expired++
		}
		e.merge = regionMerge{}
	}
	if e.DisableCache || e.Stats.Entries < 2 || e.thermalCount < thermalFrames || (e.tick-thermalFrames)%32 != 0 {
		return b
	}
	e.fillColdMask()
	for _, r := range coldRectangles(e.mask, e.bounds.Dx(), e.bounds.Dy()) {
		var children []uint64
		confirmed := 0
		covered := false
		for i := range e.slots {
			s := &e.slots[i]
			if !s.visible {
				continue
			}
			if r.In(s.rect()) {
				covered = true
				break
			}
			if s.rect().In(r) {
				children = append(children, s.id)
				if s.ack {
					confirmed++
				}
			}
		}
		if covered || confirmed < 2 {
			continue
		}
		next, id := e.saveSnapshot(b, r, view(e.work, r), children)
		if id != 0 {
			e.merge = regionMerge{id: id, started: e.tick, children: children}
			return next
		}
	}
	return b
}

func (e *RegionEncoder) mergeProtects(id uint64) bool {
	return id != 0 && (e.merge.id == id || slices.Contains(e.merge.children, id))
}
