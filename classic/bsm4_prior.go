package classic

import "unsafe"

// Initial probabilities (experimental). Small files end before the
// adaptive models have learned, so models may start from trained
// probabilities instead of one half, as HEVC/VVC context initialisation
// does per QP. Tables are keyed by the coder's level step, which the header
// determines.

// all views the models as one slice: bsm3Models holds only bit models.
func (m *bsm3Models) all() []bitModel {
	n := int(unsafe.Sizeof(*m) / unsafe.Sizeof(bitModel{}))
	return unsafe.Slice((*bitModel)(unsafe.Pointer(m)), n)
}

// bsm4Prior maps a level step to initial models; bsm4PriorN is the
// starting count, which sets how fast they adapt away.
var (
	bsm4Prior  = loadBSM4Prior()
	bsm4PriorN = 8
)

func loadBSM4Prior() map[int][]bitModel {
	out := map[int][]bitModel{}
	n := len((&bsm3Models{}).all())
	for step, data := range bsm4PriorData {
		tab := make([]bitModel, n)
		resetBitModels(tab)
		for i := 0; i+2 < len(data); i += 3 {
			idx := int(data[i])<<8 | int(data[i+1])
			if idx < n {
				tab[idx].prob = uint16(data[i+2])<<8 | 0x80
			}
		}
		out[step] = tab
	}
	return out
}

func applyPrior(m *bsm3Models, step int) {
	// The textured leaves' mask contexts by the step's class.
	sc := btcStepClass(step)
	for k := range m.btcMask2 {
		for c := range m.btcMask2[k] {
			m.btcMask2[k][c] = bitModel{prob: max(1024, min(64512, btcMask2Init[sc*2+k][c])), n: btcMask2Trust}
		}
	}
	t, ok := bsm4Prior[step]
	if !ok {
		return
	}
	for i, p := range t {
		if p.prob != 1<<15 {
			m.all()[i] = bitModel{prob: p.prob, n: uint16(min(bsm4PriorN, bitModelLimit))}
		}
	}
}

// bsm4TrainHook, when set, receives every split coder's models after
// encoding (training only).
var bsm4TrainHook func(step int, m *bsm3Models)

// priorTrainer averages final model probabilities weighted by how much
// they adapted.
type priorTrainer struct {
	np, n map[int][]float64
}

func newPriorTrainer() *priorTrainer {
	return &priorTrainer{np: map[int][]float64{}, n: map[int][]float64{}}
}

func (t *priorTrainer) add(step int, m *bsm3Models) {
	all := m.all()
	if t.np[step] == nil {
		t.np[step] = make([]float64, len(all))
		t.n[step] = make([]float64, len(all))
	}
	for i, b := range all {
		if b.n == 0 {
			continue
		}
		t.np[step][i] += float64(b.n) * float64(b.prob)
		t.n[step][i] += float64(b.n)
	}
}

func (t *priorTrainer) table() map[int][]bitModel {
	out := map[int][]bitModel{}
	for step, np := range t.np {
		tab := make([]bitModel, len(np))
		for i := range tab {
			tab[i].prob = 1 << 15
			if n := t.n[step][i]; n > 0 {
				tab[i].prob = uint16(max(1024, min(64512, np[i]/n)))
			}
		}
		out[step] = tab
	}
	return out
}
