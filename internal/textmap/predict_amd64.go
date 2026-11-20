//go:build amd64 && !purego

package textmap

//go:noescape
func hiddenSSE(input *int8, weights *int8, bias *int32, out *int8)

func predict(m *Model, in *[Inputs]int8) int32 {
	var h [Hidden]int8
	hiddenSSE(&in[0], &m.W1[0][0], &m.B1[0], &h[0])
	s := m.B2
	for j, v := range h {
		s += int32(v) * int32(m.W2[j])
	}
	return s
}

//go:noescape
func cellStatsSSE(p *byte) (lo, hi, sum uint64)

func cellStats(p *[64]byte) (int, int, int) {
	a, b, c := cellStatsSSE(&p[0])
	return int(a), int(b), int(c)
}
