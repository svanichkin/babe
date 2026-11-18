//go:build arm64 && !purego

package classic

//go:noescape
func lerp2NEON(r0, r1 *uint16, o *byte, w0, w1 uint32, n int)

//go:noescape
func lerp3NEON(r0, r1, r2 *uint16, o *byte, w0, w1, w2 uint32, n int)

// lerp2 mixes two rows into o (lerp2Go), 16 bytes at a time.
func lerp2(r0, r1 []uint16, o []byte, w0, w1 uint32) {
	n := len(o) &^ 15
	if n > 0 {
		_, _ = r0[n-1], r1[n-1]
		lerp2NEON(&r0[0], &r1[0], &o[0], w0, w1, n)
	}
	lerp2Go(r0, r1, o, w0, w1, n)
}

// lerp3 mixes three rows into o (lerp3Go), 16 bytes at a time.
func lerp3(r0, r1, r2 []uint16, o []byte, w0, w1, w2 uint32) {
	n := len(o) &^ 15
	if n > 0 {
		_, _, _ = r0[n-1], r1[n-1], r2[n-1]
		lerp3NEON(&r0[0], &r1[0], &r2[0], &o[0], w0, w1, w2, n)
	}
	lerp3Go(r0, r1, r2, o, w0, w1, w2, n)
}
