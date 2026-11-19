//go:build arm64 && !purego

package classic

//go:noescape
func pyr2NEON(r0, r1 *byte, sum *uint16, lo, hi *byte, n int)

// pyr2 fills the 2x2 blocks of rows r0 and r1 (pyr2Go), 16 at a time.
func pyr2(r0, r1 []uint8, sum []uint16, lo, hi []uint8) {
	n := len(sum) &^ 15
	if n > 0 {
		_, _, _, _ = r0[2*n-1], r1[2*n-1], lo[n-1], hi[n-1]
		pyr2NEON(&r0[0], &r1[0], &sum[0], &lo[0], &hi[0], n)
	}
	pyr2Go(r0, r1, sum, lo, hi, n)
}
