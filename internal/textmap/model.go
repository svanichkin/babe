package textmap

import "fmt"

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
	for y := 0; y < ch; y++ {
		for x := 0; x < cw; x++ {
			d.cells[y*cw+x] = Features(src, stride, w, h, x*8, y*8)
		}
	}
	skipped := 0
	for y := 0; y < ch; y++ {
		for x := 0; x < cw; x++ {
			if d.cells[y*cw+x].Skip {
				skipped++
				continue
			}
			v := Input(d.cells, cw, ch, x, y)
			d.scores[y*cw+x] = Default.Score(&v)
		}
	}
	return Map{cw, ch, d.scores, skipped}, nil
}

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
