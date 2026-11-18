package textmap

import (
	"fmt"
	"runtime"
	"sync"
	"sync/atomic"
)

// Model is a quantized 32 -> 16 clipped-ReLU -> 1 MLP. Hidden weights are
// Q5, output weights Q3; features and hidden activations are in [0,127].
type Model struct {
	W1 [Hidden][Inputs]int8
	B1 [Hidden]int32
	W2 [Hidden]int8
	B2 int32
}

func predictGo(m *Model, in *[Inputs]int8) int32 {
	s := m.B2
	for j := range m.W1 {
		a := m.B1[j]
		for k, w := range m.W1[j] {
			a += int32(w) * int32(in[k])
		}
		h := min(int32(127), max(int32(0), (a+16)>>5))
		s += h * int32(m.W2[j])
	}
	return s
}

// Score is a sigmoid-mapped model score, not a calibrated probability on
// arbitrary photographs. Thresholds must be evaluated on the user's data.
func (m *Model) Score(in *[Inputs]int8) byte {
	s := predict(m, in)
	i := min(int32(512), max(int32(0), 256+s*32/(127*8)))
	return sigmoid[i]
}

type Map struct {
	Width, Height int
	Scores        []byte
	Skipped       int
}

// Detector reuses scratch across images. One instance is not concurrent-safe.
// Returned scores alias its scratch and remain valid until the next call.
type Detector struct {
	cells  []Cell
	scores []byte
	luma   []byte
}

func (d *Detector) Luma(src []byte, w, h, stride int) (Map, error) {
	if w <= 0 || h <= 0 || stride < w || h > len(src)/stride {
		return Map{}, fmt.Errorf("textmap: invalid plane dimensions")
	}
	cw, ch := (w+7)/8, (h+7)/8
	n := cw * ch
	if cap(d.cells) < n {
		d.cells = make([]Cell, n)
	} else {
		d.cells = d.cells[:n]
	}
	if cap(d.scores) < n {
		d.scores = make([]byte, n)
	} else {
		d.scores = d.scores[:n]
		clear(d.scores)
	}
	// Rows of cells in parallel: the features first (the scores read the
	// neighbours'), then the scores; the same map as one by one.
	rows(ch, cw, func(y0, y1 int) {
		for y := y0; y < y1; y++ {
			for x := 0; x < cw; x++ {
				d.cells[y*cw+x] = Features(src, stride, w, h, x*8, y*8)
			}
		}
	})
	var skipped atomic.Int64
	rows(ch, cw, func(y0, y1 int) {
		n := 0
		for y := y0; y < y1; y++ {
			for x := 0; x < cw; x++ {
				if d.cells[y*cw+x].Skip {
					n++
					continue
				}
				v := Input(d.cells, cw, ch, x, y)
				d.scores[y*cw+x] = Default.Score(&v)
			}
		}
		skipped.Add(int64(n))
	})
	return Map{cw, ch, d.scores, int(skipped.Load())}, nil
}

// rows runs fn over the rows 0 to n of cells cw wide in bands, one a CPU
// (GOMAXPROCS); small maps (under parallelMinCells) in one.
func rows(n, cw int, fn func(y0, y1 int)) {
	k := min(runtime.GOMAXPROCS(0), n)
	if n*cw < parallelMinCells || k <= 1 {
		fn(0, n)
		return
	}
	var wg sync.WaitGroup
	for b := 0; b < k; b++ {
		y0, y1 := b*n/k, (b+1)*n/k
		wg.Add(1)
		go func() {
			defer wg.Done()
			fn(y0, y1)
		}()
	}
	wg.Wait()
}

// parallelMinCells: below this many cells (about 0.13 megapixels) the
// goroutines cost more than they save.
const parallelMinCells = 2048

// RGBX accepts RGBA/RGBX with arbitrary row padding. Alpha is ignored.
func (d *Detector) RGBX(src []byte, w, h, stride int) (Map, error) {
	if w <= 0 || h <= 0 || w > int(^uint(0)>>1)/4 || stride < 4*w || h > len(src)/stride {
		return Map{}, fmt.Errorf("textmap: invalid RGBX dimensions")
	}
	n := w * h
	if cap(d.luma) < n {
		d.luma = make([]byte, n)
	} else {
		d.luma = d.luma[:n]
	}
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			i := y*stride + 4*x
			d.luma[y*w+x] = byte((19595*int(src[i]) + 38470*int(src[i+1]) + 7471*int(src[i+2]) + 32768) >> 16)
		}
	}
	return d.Luma(d.luma, w, h, w)
}
