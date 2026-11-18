package classic

// The kernels of Say's resampling (classic_say.go): sums of weighted rows
// and the planes packed into Say's three-byte pixels. Go here, from a given
// index on: the reference, the tails and other machines.

// vsumGo writes dst[i] = Σ wts[j]·rows[j][i] from i = from (the weights of
// an area sum to 256: 8.8 fixed point, at most 65280).
func vsumGo(rows [][]byte, wts []uint16, dst []uint16, from int) {
	for i := from; i < len(dst); i++ {
		var a uint16
		for j, r := range rows {
			a += wts[j] * uint16(r[i])
		}
		dst[i] = a
	}
}

// interleave3Go writes o[3i], o[3i+1], o[3i+2] = a[i], b[i], c[i] from i =
// from.
func interleave3Go(o, a, b, c []byte, from int) {
	a, b, c = a[:len(o)/3], b[:len(o)/3], c[:len(o)/3]
	for i := from; i < len(a); i++ {
		p := o[3*i : 3*i+3 : 3*i+3]
		p[0], p[1], p[2] = a[i], b[i], c[i]
	}
}
