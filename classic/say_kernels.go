package classic

// The rows of Say's resampling (classic_say.go, areaTaps.vpass) mixed: out
// bytes from 8.8 fixed point rows, the weights summing to 256.

// lerp2Go writes o[i] = (w0·r0[i] + w1·r1[i] + 2^15) >> 16 from i = from.
func lerp2Go(r0, r1 []uint16, o []byte, w0, w1 uint32, from int) {
	r0, r1 = r0[:len(o)], r1[:len(o)]
	for i := from; i < len(o); i++ {
		o[i] = byte((w0*uint32(r0[i]) + w1*uint32(r1[i]) + 1<<15) >> 16)
	}
}

// lerp3Go is lerp2Go of three rows.
func lerp3Go(r0, r1, r2 []uint16, o []byte, w0, w1, w2 uint32, from int) {
	r0, r1, r2 = r0[:len(o)], r1[:len(o)], r2[:len(o)]
	for i := from; i < len(o); i++ {
		o[i] = byte((w0*uint32(r0[i]) + w1*uint32(r1[i]) + w2*uint32(r2[i]) + 1<<15) >> 16)
	}
}
