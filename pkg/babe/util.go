package babe

import (
	"runtime"
	"sync"
	"sync/atomic"
)

// Helpers shared across the codec (moved out of the formats they began in).

func grow[T any](s []T, n int) []T {
	if cap(s) < n {
		return make([]T, n)
	}
	return s[:n]
}

func (s *symCoder) bit(m *bitModel, v uint32) uint32 {
	if s.e != nil {
		s.e.encode(m, v)
		return v
	}
	return s.d.decode(m)
}

func (s *symCoder) uint(m *uintModel, v uint32) uint32 {
	if s.e != nil {
		s.e.encodeUint(m, v)
		return v
	}
	return s.d.decodeUint(m)
}

// signed codes v with a zero flag, a sign and magnitude-1.
// direct codes v in n equiprobable bits.
func (s *symCoder) direct(v uint32, n int) uint32 {
	if s.e != nil {
		s.e.encodeDirect(v, n)
		return v
	}
	return s.d.decodeDirect(n)
}

func (s *symCoder) signed(zero, sign *bitModel, mag *uintModel, v int) int {
	var nz uint32
	if v != 0 {
		nz = 1
	}
	if s.bit(zero, nz) == 0 {
		return 0
	}
	var neg uint32
	if v < 0 {
		neg, v = 1, -v
	}
	neg = s.bit(sign, neg)
	m := int(s.uint(mag, uint32(max(v, 1)-1))) + 1
	if neg != 0 {
		return -m
	}
	return m
}

func absInt(v int) int {
	if v < 0 {
		return -v
	}
	return v
}

func bucketOf(v int) int {
	switch {
	case v <= 0:
		return 0
	case v == 1:
		return 1
	case v <= 3:
		return 2
	default:
		return 3
	}
}

// runParallel runs fn(0..n-1) on up to GOMAXPROCS goroutines.
func runParallel(n int, parallel bool, fn func(int)) {
	workers := 1
	if parallel {
		workers = min(runtime.GOMAXPROCS(0), n)
	}
	if workers <= 1 {
		for i := 0; i < n; i++ {
			fn(i)
		}
		return
	}
	// Keep the calling goroutine busy too. For one task per worker no
	// queue is necessary; larger jobs claim tasks in batches of one.
	var wg sync.WaitGroup
	var next atomic.Int64
	next.Store(int64(workers))
	work := func(i int) {
		fn(i)
		for n > workers {
			i = int(next.Add(1)) - 1
			if i >= n {
				break
			}
			fn(i)
		}
	}
	wg.Add(workers - 1)
	for k := 1; k < workers; k++ {
		go func() { defer wg.Done(); work(k) }()
	}
	work(0)
	wg.Wait()
}

// parallelRows splits [0,height) into bands for all available CPUs. Each band
// is processed by fn independently. Small images stay on one goroutine.
func parallelRows(parallel bool, width, height int, fn func(y0, y1 int)) {
	workers := 1
	if parallel && width*height >= 64<<10 {
		workers = min(runtime.GOMAXPROCS(0), max(height/16, 1))
	}
	if workers <= 1 {
		fn(0, height)
		return
	}
	runParallel(workers, true, func(i int) {
		fn(height*i/workers, height*(i+1)/workers)
	})
}

// levelMap converts quantized levels to indices: level k is min(255, k*step).
type levelMap struct {
	step, kmax int
	idx        [256]uint8
	lvl        [256]uint8
	near       [256]uint8 // the nearest level's index
}

func newLevelMap(step int) levelMap {
	m := levelMap{step: step, kmax: (255 + step - 1) / step}
	for k := 0; k <= m.kmax; k++ {
		m.lvl[k] = byte(min(255, k*step))
	}
	for v := 0; v < 256; v++ {
		k := v / step
		if v == 255 {
			k = m.kmax
		}
		m.idx[v] = byte(k)
		m.near[v] = byte(min((v+step/2)/step, m.kmax))
	}
	return m
}

func (m *levelMap) valid(v byte) bool { return m.lvl[m.idx[v]] == v }

// symCoder runs the same modelling code for encoding and decoding.
type symCoder struct {
	e *ctxEncoder
	d *ctxDecoder
}

// upscaleTap maps pixel p of an n-pixel side to the two low-resolution cells
// that bilinear interpolation blends, with the weight of the second in units
// of 1/(2f). Cell centres sit at (i+1/2)f; positions beyond the outer centres
// are clamped, so the block never reads its neighbours.
func upscaleTap(p, f, low int) (int, int, int) {
	t := 2*p + 1 - f
	if t < 0 {
		return 0, 0, 0
	}
	i0, w := t/(2*f), t%(2*f)
	if i0 >= low-1 {
		return low - 1, low - 1, 0
	}
	return i0, i0 + 1, w
}
