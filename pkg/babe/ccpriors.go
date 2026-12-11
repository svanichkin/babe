package babe

import (
	_ "embed"
	"encoding/binary"
)

// Trained starting models for our cell colour coder's bands: each band's
// bit models start from ccPriors, the mean of the models at the end of the
// bands of 300 screenshots coded at q22-97 (cmd/ccpriors, removed; the user's own
// pictures, only the table kept; GB82-SC left out to measure on), as if
// each had seen ccPriorN bits. Flag 128 of the layer says a stream uses
// them. GB82-SC: -0.33 to -0.50% bytes at q22-97, the same quality.

//go:embed ccpriors.bin
var ccPriors []byte

// ccPriorN is how many bits a trained starting model counts as (1 2 4 8 16
// on GB82-SC at q60: -0.40 -0.50 -0.54 -0.45 -0.23%; 2 the best over
// q22-97).
var ccPriorN uint16 = 2

// forEach calls f with every bit model of m, always in the same order.
func (m *ccModels) forEach(f func(*bitModel)) {
	for k := range m.cand {
		for i := range m.cand[k] {
			f(&m.cand[k][i])
		}
	}
	each := func(b []bitModel) {
		for i := range b {
			f(&b[i])
		}
	}
	each(m.hit[:])
	each(m.recent[:])
	each(m.idx[:])
	for k := 0; k < 3; k++ {
		each(m.z[k][:])
		each(m.sg[k][:])
		for j := range m.mag[k] {
			each(m.mag[k][j][:])
		}
	}
	each(m.lz[:])
	each(m.rep[:])
	each(m.dist[:])
	each(m.ln[:])
	for k := range m.run {
		each(m.run[k][:])
	}
	each(m.runEq[:])
}

// setPriors starts m's models from ccPriors (two bytes each, little
// endian, in forEach's order).
func (m *ccModels) setPriors() {
	i := 0
	m.forEach(func(b *bitModel) {
		if 2*i+1 < len(ccPriors) {
			b.prob = binary.LittleEndian.Uint16(ccPriors[2*i:])
			b.n = ccPriorN
		}
		i++
	})
}
