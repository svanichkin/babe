//go:build arm64 && !purego

package classic

//go:noescape
func grainAddNEON(p *byte, s, t *int16, n int)

// grainAdd adds the grain s·t to p[x·step], x0 <= x < x1 (see grainAddGo);
// planes (step 1) eight pixels a step in the kernel.
func grainAdd(p []byte, step, x0, x1 int, s, t []int16) {
	n := 0
	if step == 1 {
		n = (x1 - x0) &^ 7
		if n > 0 {
			_, _, _ = p[x0+n-1], s[n-1], t[n-1]
			grainAddNEON(&p[x0], &s[0], &t[0], n)
		}
	}
	grainAddGo(p, step, x0+n, x1, s[n:], t[n:])
}
