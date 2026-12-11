package babe

import "unsafe"

// Initial probabilities. Small files end before the
// adaptive models have learned, so models may start from trained
// probabilities instead of one half, as HEVC/VVC context initialisation
// does per QP. Tables are keyed by the coder's level step, which the header
// determines.

// all views the models as one slice: bspModels holds only bit models.
func (m *bspModels) all() []bitModel {
	n := int(unsafe.Sizeof(*m) / unsafe.Sizeof(bitModel{}))
	return unsafe.Slice((*bitModel)(unsafe.Pointer(m)), n)
}

// bspPrior maps a level step to initial models; bspPriorN is the
// starting count, which sets how fast they adapt away.
var (
	bspPrior  = loadBSPPrior()
	bspPriorN = 8
)

func loadBSPPrior() map[int][]bitModel {
	out := map[int][]bitModel{}
	n := len((&bspModels{}).all())
	for step, data := range bspPriorData {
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

func applyPrior(m *bspModels, step int) {
	// The textured leaves' mask contexts by the step's class.
	sc := btcStepClass(step)
	for k := range m.btcMask2 {
		for c := range m.btcMask2[k] {
			m.btcMask2[k][c] = bitModel{prob: max(1024, min(64512, btcMask2Init[sc*2+k][c])), n: btcMask2Trust}
		}
	}
	t, ok := bspPrior[step]
	if !ok {
		return
	}
	for i, p := range t {
		if p.prob != 1<<15 {
			m.all()[i] = bitModel{prob: p.prob, n: uint16(min(bspPriorN, bitModelLimit))}
		}
	}
}
