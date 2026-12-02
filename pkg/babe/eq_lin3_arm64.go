//go:build arm64 && !purego

package babe

//go:noescape
func lin3NEON(a, b, c, o0, o1, o2 *byte, k *[6]int16, n8 int)

// lin3 is lin3Go, 8 pixels at a time.
func lin3(a, b, c, o0, o1, o2 []byte, k *[6]int16) {
	n := len(a) / 8
	if n > 0 {
		_, _, _, _, _ = b[8*n-1], c[8*n-1], o0[8*n-1], o1[8*n-1], o2[8*n-1]
		lin3NEON(&a[0], &b[0], &c[0], &o0[0], &o1[0], &o2[0], k, n)
	}
	lin3Go(a, b, c, o0, o1, o2, k, 8*n)
}
