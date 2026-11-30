package babe

import "sync"

// Split video's copies by half pixels (from SplitVideoHalfFrom up; below, the
// shifts cost more than they save). A frame so coded is videoHalf, its shifts
// in half pixels; a fraction takes the reference through the filter
// (1 -5 20 20 -5 1)/32 across, down or both. A pixel is the filter at the
// position clamped to the plane.

func tap6(a, b, c, d, e, f int) byte {
	return byte(max(0, min(255, (a-5*b+20*c+20*d-5*e+f+16)>>5)))
}

// halfPlanes are a reference's planes half a pixel across, down and both
// (made when first asked for).
type halfPlanes struct {
	once [4]sync.Once
	p    [4][]byte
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

// shifted is the reference and the whole pixels a shift mv takes.
func (ch *bspChannel) shifted(mv [2]int) ([]byte, [2]int) {
	if ch.half == nil {
		return ch.ref, mv
	}
	whole := [2]int{mv[0] >> 1, mv[1] >> 1}
	f := mv[0]&1 | mv[1]&1<<1
	if f == 0 {
		return ch.ref, whole
	}
	return ch.half.plane(ch.ref, ch.w, ch.h, f), whole
}
