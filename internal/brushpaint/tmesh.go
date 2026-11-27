package brushpaint

import "math"

// tmesh: a Delaunay triangulation kept from frame to frame and changed only
// where needed: a point added goes into the triangles around it (Bowyer-
// Watson on the mesh there is), a point taken out leaves a hole filled again
// by the ring of its neighbours (ears whose circle holds no other of them).
// The vertices are the points' lasting ids (and three far ones around the
// frame); their places come from pos. Triangles go counter-clockwise
// (cross > 0).
type tmesh struct {
	tris  []mtriangle
	free  []int32
	edges map[[2]uint32][2]int32 // an edge's triangles (-1: none)
	pos   func(id uint32) point
	vtri  map[uint32]int32 // a triangle at each vertex
	last  int32            // where the last search ended (the walk's start)
}

type mtriangle struct {
	v     [3]uint32
	alive bool
}

const superID = math.MaxUint32 - 2 // the three far vertices: superID, +1, +2

func superPos(id uint32, w, h float64) point {
	switch id - superID {
	case 0:
		return point{-10 * (w + h), -10 * (w + h)}
	case 1:
		return point{20 * (w + h), -10 * (w + h)}
	}
	return point{w / 2, 20 * (w + h)}
}

func ekey(a, b uint32) [2]uint32 {
	if a > b {
		a, b = b, a
	}
	return [2]uint32{a, b}
}

func cross3(a, b, c point) float64 { return (b.x-a.x)*(c.y-a.y) - (b.y-a.y)*(c.x-a.x) }

func newTmesh(pos func(uint32) point) *tmesh {
	m := &tmesh{edges: map[[2]uint32][2]int32{}, pos: pos, vtri: map[uint32]int32{}}
	a, b, c := uint32(superID), uint32(superID+1), uint32(superID+2)
	if cross3(pos(a), pos(b), pos(c)) < 0 {
		b, c = c, b
	}
	m.addTri(a, b, c)
	return m
}

func (m *tmesh) addTri(a, b, c uint32) int32 {
	var t int32
	if n := len(m.free); n > 0 {
		t = m.free[n-1]
		m.free = m.free[:n-1]
		m.tris[t] = mtriangle{v: [3]uint32{a, b, c}, alive: true}
	} else {
		m.tris = append(m.tris, mtriangle{v: [3]uint32{a, b, c}, alive: true})
		t = int32(len(m.tris) - 1)
	}
	for e := 0; e < 3; e++ {
		m.vtri[m.tris[t].v[e]] = t
		k := ekey(m.tris[t].v[e], m.tris[t].v[(e+1)%3])
		s, ok := m.edges[k]
		if !ok {
			s = [2]int32{-1, -1}
		}
		if s[0] < 0 {
			s[0] = t
		} else {
			s[1] = t
		}
		m.edges[k] = s
	}
	return t
}

func (m *tmesh) delTri(t int32) {
	tr := &m.tris[t]
	for e := 0; e < 3; e++ {
		k := ekey(tr.v[e], tr.v[(e+1)%3])
		s := m.edges[k]
		if s[0] == t {
			s[0], s[1] = s[1], -1
		} else if s[1] == t {
			s[1] = -1
		}
		if s[0] < 0 {
			delete(m.edges, k)
		} else {
			m.edges[k] = s
		}
	}
	tr.alive = false
	m.free = append(m.free, t)
}

// across: the triangle on the other side of edge e of t (-1: none).
func (m *tmesh) across(t int32, e int) int32 {
	tr := m.tris[t]
	s := m.edges[ekey(tr.v[e], tr.v[(e+1)%3])]
	if s[0] == t {
		return s[1]
	}
	return s[0]
}

func (m *tmesh) inCircle(t int32, q point) bool {
	tr := m.tris[t]
	a, b, c := m.pos(tr.v[0]), m.pos(tr.v[1]), m.pos(tr.v[2])
	ax, ay := a.x-q.x, a.y-q.y
	bx, by := b.x-q.x, b.y-q.y
	cx, cy := c.x-q.x, c.y-q.y
	return (ax*ax+ay*ay)*(bx*cy-cx*by)-(bx*bx+by*by)*(ax*cy-cx*ay)+(cx*cx+cy*cy)*(ax*by-bx*ay) > 1e-9
}

// insert puts vertex id (at pos(id)) in; false if no triangle holds it.
func (m *tmesh) insert(id uint32) bool {
	q := m.pos(id)
	start := m.locate(q)
	if start < 0 {
		return false
	}
	cav := map[int32]bool{start: true}
	stack := []int32{start}
	for len(stack) > 0 {
		t := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		for e := 0; e < 3; e++ {
			if o := m.across(t, e); o >= 0 && !cav[o] && m.inCircle(o, q) {
				cav[o] = true
				stack = append(stack, o)
			}
		}
	}
	type edge struct{ a, b uint32 }
	var border []edge
	for t := range cav {
		for e := 0; e < 3; e++ {
			if o := m.across(t, e); o < 0 || !cav[o] {
				border = append(border, edge{m.tris[t].v[e], m.tris[t].v[(e+1)%3]})
			}
		}
	}
	for t := range cav {
		m.delTri(t)
	}
	for _, e := range border {
		m.addTri(e.a, e.b, id)
	}
	return true
}

// locate: the triangle holding q, walked to from the last one (a scan of
// all if the walk fails).
func (m *tmesh) locate(q point) int32 {
	holds := func(t int32) bool {
		tr := m.tris[t]
		a, b, c := m.pos(tr.v[0]), m.pos(tr.v[1]), m.pos(tr.v[2])
		return cross3(a, b, q) >= -1e-9 && cross3(b, c, q) >= -1e-9 && cross3(c, a, q) >= -1e-9
	}
	t := m.last
	if t < 0 || int(t) >= len(m.tris) || !m.tris[t].alive {
		t = -1
		for i := range m.tris {
			if m.tris[i].alive {
				t = int32(i)
				break
			}
		}
	}
	for steps := 0; t >= 0 && steps < 4*len(m.tris)+8; steps++ {
		tr := m.tris[t]
		moved := false
		for e := 0; e < 3; e++ {
			if cross3(m.pos(tr.v[e]), m.pos(tr.v[(e+1)%3]), q) < -1e-9 {
				if o := m.across(t, e); o >= 0 {
					t, moved = o, true
					break
				}
			}
		}
		if !moved {
			if holds(t) {
				m.last = t
				return t
			}
			break
		}
	}
	for i := range m.tris {
		if m.tris[i].alive && holds(int32(i)) {
			m.last = int32(i)
			return int32(i)
		}
	}
	return -1
}

// around: the triangles at vertex id, by turning about it from one.
func (m *tmesh) around(id uint32) []int32 {
	t0, ok := m.vtri[id]
	if !ok || !m.tris[t0].alive || (m.tris[t0].v[0] != id && m.tris[t0].v[1] != id && m.tris[t0].v[2] != id) {
		return nil
	}
	var out []int32
	t := t0
	for len(out) < 64 {
		out = append(out, t)
		tr := m.tris[t]
		e := 0
		for tr.v[e] != id {
			e++
		}
		// across the edge from id to the vertex after it
		o := m.across(t, e)
		if o < 0 {
			return nil
		}
		if t = o; t == t0 {
			return out
		}
	}
	return nil
}

// remove takes vertex id out and fills its hole; false if the hole's ring
// could not be filled (tangled).
func (m *tmesh) remove(id uint32) bool {
	next := map[uint32]uint32{}
	inc := m.around(id)
	if inc == nil {
		// no lasting start: by a scan
		for t := range m.tris {
			tr := m.tris[t]
			if tr.alive && (tr.v[0] == id || tr.v[1] == id || tr.v[2] == id) {
				inc = append(inc, int32(t))
			}
		}
	}
	for _, t := range inc {
		tr := m.tris[t]
		for e := 0; e < 3; e++ {
			if tr.v[e] == id {
				next[tr.v[(e+1)%3]] = tr.v[(e+2)%3]
			}
		}
	}
	if len(inc) == 0 {
		return true
	}
	// the ring, counter-clockwise
	var ring []uint32
	for first := range next {
		v := first
		for i := 0; i <= len(next); i++ {
			ring = append(ring, v)
			nv, ok := next[v]
			if !ok {
				return false
			}
			if v = nv; v == first {
				break
			}
		}
		break
	}
	if len(ring) != len(next) || len(ring) < 3 {
		return false // tangled or degenerate: made whole again
	}
	for _, t := range inc {
		m.delTri(t)
	}
	delete(m.vtri, id)
	for len(ring) > 3 {
		n := len(ring)
		done := false
		for pass := 0; pass < 2 && !done; pass++ {
			for i := 0; i < n; i++ {
				a, b, c := ring[(i+n-1)%n], ring[i], ring[(i+1)%n]
				pa, pb, pc := m.pos(a), m.pos(b), m.pos(c)
				if cross3(pa, pb, pc) <= 1e-9 {
					continue
				}
				ok := true
				for _, v := range ring {
					if v == a || v == b || v == c {
						continue
					}
					pv := m.pos(v)
					inside := cross3(pa, pb, pv) >= 0 && cross3(pb, pc, pv) >= 0 && cross3(pc, pa, pv) >= 0
					if inside || pass == 0 && circleHas(pa, pb, pc, pv) {
						ok = false
						break
					}
				}
				if ok {
					m.addTri(a, b, c)
					ring = append(ring[:i], ring[i+1:]...)
					done = true
					break
				}
			}
		}
		if !done {
			return false
		}
	}
	if cross3(m.pos(ring[0]), m.pos(ring[1]), m.pos(ring[2])) <= 1e-9 {
		return false
	}
	m.addTri(ring[0], ring[1], ring[2])
	return true
}

func circleHas(a, b, c, q point) bool {
	ax, ay := a.x-q.x, a.y-q.y
	bx, by := b.x-q.x, b.y-q.y
	cx, cy := c.x-q.x, c.y-q.y
	return (ax*ax+ay*ay)*(bx*cy-cx*by)-(bx*bx+by*by)*(ax*cy-cx*ay)+(cx*cx+cy*cy)*(ax*by-bx*ay) > 1e-9
}

// turned: the vertices (not far ones) of the triangles turned over.
func (m *tmesh) turned() []uint32 {
	var out []uint32
	seen := map[uint32]bool{}
	for _, tr := range m.tris {
		if !tr.alive {
			continue
		}
		if cross3(m.pos(tr.v[0]), m.pos(tr.v[1]), m.pos(tr.v[2])) > 1e-9 {
			continue
		}
		for _, v := range tr.v {
			if v < superID && !seen[v] {
				seen[v] = true
				out = append(out, v)
			}
		}
	}
	return out
}
