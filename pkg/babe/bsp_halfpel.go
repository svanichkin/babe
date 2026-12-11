package babe

import "sync"

// Split video's copies by quarter pixels (from splitVideoHalfFrom up; below,
// the shifts cost more than they save). A frame so coded is videoHalf, its
// shifts in quarter pixels; half a pixel takes the reference through the filter
// (1 -5 20 20 -5 1)/32 across, down or both, a quarter is the mean of the two
// nearest of the half grid. A pixel is the filter at the position clamped to
// the plane. The chroma goes by whole pixels (filtered it rang at an edge, a
// face had a lilac aura) and a copy's chroma error weighs copyChroma times as
// much as a picture's.

func tap6(a, b, c, d, e, f int) byte {
	return byte(max(0, min(255, (a-5*b+20*c+20*d-5*e+f+16)>>5)))
}

// halfPlanes are a reference's planes half a pixel across, down and both
// (made when first asked for).
type halfPlanes struct {
	chroma bool
	once   [4]sync.Once
	p      [4][]byte

	qonce [16]sync.Once
	q     [16][]byte
}

// halfAcross fills dst with the row r half a pixel across.
func halfAcross(dst, r []byte, w int) {
	at := func(x int) int { return int(r[max(0, min(w-1, x))]) }
	lo, hi := min(2, w), max(min(2, w), w-3)
	for x := range lo {
		dst[x] = tap6(at(x-2), at(x-1), at(x), at(x+1), at(x+2), at(x+3))
	}
	if hi > lo {
		tap6Row(dst[lo:hi], r[lo-2:], r[lo-1:], r[lo:], r[lo+1:], r[lo+2:], r[lo+3:])
	}
	for x := hi; x < w; x++ {
		dst[x] = tap6(at(x-2), at(x-1), at(x), at(x+1), at(x+2), at(x+3))
	}
}

// halfDown fills dst with r half a pixel down.
func halfDown(dst, r []byte, w, h int) {
	for y := range h {
		row := func(k int) []byte { o := max(0, min(h-1, y+k)) * w; return r[o : o+w] }
		tap6Row(dst[y*w:(y+1)*w], row(-2), row(-1), row(0), row(1), row(2), row(3))
	}
}

// tap6RowGo is the filter over rows (at least len(dst) long), from i on.
func tap6RowGo(dst, a, b, c, d, e, f []byte, i int) {
	for ; i < len(dst); i++ {
		dst[i] = tap6(int(a[i]), int(b[i]), int(c[i]), int(d[i]), int(e[i]), int(f[i]))
	}
}

// plane is the reference ref (w x h) at fraction f (1 across, 2 down, 3 both).
func (hp *halfPlanes) plane(ref []byte, w, h, f int) []byte {
	if f == 3 {
		across := hp.plane(ref, w, h, 1)
		hp.once[3].Do(func() {
			hp.p[3] = grow(hp.p[3], w*h)
			halfDown(hp.p[3], across, w, h)
		})
		return hp.p[3]
	}
	hp.once[f].Do(func() {
		hp.p[f] = grow(hp.p[f], w*h)
		if f == 1 {
			for y := range h {
				halfAcross(hp.p[1][y*w:(y+1)*w], ref[y*w:(y+1)*w], w)
			}
			return
		}
		halfDown(hp.p[2], ref, w, h)
	})
	return hp.p[f]
}

// quarter is the plane at (fx, fy) quarters, not both even: the mean of the two
// nearest samples of the half grid.
func (hp *halfPlanes) quarter(ref []byte, w, h, fx, fy int) []byte {
	k := fy*4 + fx
	hp.qonce[k].Do(func() {
		out := grow(hp.q[k], w*h)
		hp.q[k] = out
		a, b := quarterOf(fx, fy)
		at := func(p [2]int) ([]byte, [2]int) {
			whole := [2]int{p[0] >> 1, p[1] >> 1}
			fr := p[0]&1 | p[1]&1<<1
			if fr == 0 {
				return ref, whole
			}
			return hp.plane(ref, w, h, fr), whole
		}
		pa, wa := at(a)
		pb, wb := at(b)
		var ra, rb [1 << 13]byte
		for y := range h {
			edgeRow(ra[:w], pa, w, h, wa[0], y+wa[1])
			edgeRow(rb[:w], pb, w, h, wb[0], y+wb[1])
			avgRow(out[y*w:(y+1)*w], ra[:w], rb[:w])
		}
	})
	return hp.q[k]
}

// shifted is the reference and the whole pixels a shift mv takes.
func (ch *bspChannel) shifted(mv [2]int) ([]byte, [2]int) {
	if ch.half == nil {
		return ch.ref, mv
	}
	whole := [2]int{mv[0] >> 2, mv[1] >> 2}
	fx, fy := mv[0]&3, mv[1]&3
	if ch.half.chroma {
		return ch.ref, [2]int{(mv[0] + 2) >> 2, (mv[1] + 2) >> 2}
	}
	switch {
	case fx|fy == 0:
		return ch.ref, whole
	case (fx|fy)&1 == 0:
		return ch.half.plane(ch.ref, ch.w, ch.h, fx>>1|fy>>1<<1), whole
	}
	return ch.half.quarter(ch.ref, ch.w, ch.h, fx, fy), whole
}

// avgRowGo is the rounded mean of a and b, from i on.
func avgRowGo(dst, a, b []byte, i int) {
	for ; i < len(dst); i++ {
		dst[i] = byte((int(a[i]) + int(b[i]) + 1) >> 1)
	}
}

// copyChroma weighs a copy's chroma error in frames of quarter pixels.
const copyChroma = 2.0

// quarterBuf makes a copied block alone (out: rows of 64; a decoder needs no
// whole planes), the same pixels as theirs.
type quarterBuf struct {
	out, a, b [64 * 64]byte
	across    [69 * 64]byte
}

// grid fills out with the w x h block at (x, y) at the half grid's sample p
// (half pixels).
func (q *quarterBuf) grid(out *[64 * 64]byte, ref []byte, W, x, y, w, h int, p [2]int) {
	gx, gy := x+p[0]>>1, y+p[1]>>1
	switch p[0]&1 | p[1]&1<<1 {
	case 0:
		for r := range h {
			copy(out[r*64:r*64+w], ref[(gy+r)*W+gx:])
		}
	case 1:
		for r := range h {
			s := ref[(gy+r)*W+gx-2:]
			tap6Row(out[r*64:r*64+w], s, s[1:], s[2:], s[3:], s[4:], s[5:])
		}
	case 2:
		for r := range h {
			s := func(k int) []byte { return ref[(gy+r+k)*W+gx:] }
			tap6Row(out[r*64:r*64+w], s(-2), s(-1), s(0), s(1), s(2), s(3))
		}
	default:
		for r := range h + 5 {
			s := ref[(gy+r-2)*W+gx-2:]
			tap6Row(q.across[r*64:r*64+w], s, s[1:], s[2:], s[3:], s[4:], s[5:])
		}
		for r := range h {
			s := q.across[r*64:]
			tap6Row(out[r*64:r*64+w], s, s[64:], s[128:], s[192:], s[256:], s[320:])
		}
	}
}

// block fills q.out with the w x h block at (x, y) shifted by mv (quarters,
// not whole): false when it or the filter's reach leaves the plane.
func (q *quarterBuf) block(ref []byte, W, H, x, y, w, h int, mv [2]int) bool {
	x, y = x+mv[0]>>2, y+mv[1]>>2
	if w > 64 || h > 64 || x < 3 || y < 3 || x+w+4 > W || y+h+4 > H {
		return false
	}
	fx, fy := mv[0]&3, mv[1]&3
	if (fx|fy)&1 == 0 {
		q.grid(&q.out, ref, W, x, y, w, h, [2]int{fx >> 1, fy >> 1})
		return true
	}
	a, b := quarterOf(fx, fy)
	q.grid(&q.a, ref, W, x, y, w, h, a)
	q.grid(&q.b, ref, W, x, y, w, h, b)
	for r := range h {
		avgRow(q.out[r*64:r*64+w], q.a[r*64:r*64+w], q.b[r*64:r*64+w])
	}
	return true
}

// quarterOf are the two samples of the half grid (in half pixels) a quarter
// (fx, fy), not both even, is the mean of.
func quarterOf(fx, fy int) (a, b [2]int) {
	switch {
	case fy&1 == 0:
		return [2]int{fx >> 1, fy >> 1}, [2]int{fx>>1 + 1, fy >> 1}
	case fx&1 == 0:
		return [2]int{fx >> 1, fy >> 1}, [2]int{fx >> 1, fy>>1 + 1}
	}
	return [2]int{1, 2 * (fy >> 1)}, [2]int{2 * (fx >> 1), 1}
}
