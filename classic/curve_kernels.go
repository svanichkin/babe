package classic

// crvDiffuseGo performs one red/black diffusion sweep. Runs contain only
// interior cells of the same parity, so none reads another cell it writes.
func crvDiffuseGo(c []int32, runs []crvRun, w, channels int) {
	w4 := 4 * w
	for _, r := range runs {
		o := 4 * (int(r.y)*w + int(r.x))
		for range r.n {
			for k := o; k < o+channels; k++ {
				s := int64(c[k-4]) + int64(c[k+4]) + int64(c[k-w4]) + int64(c[k+w4])
				c[k] = int32((s*crvSpread[4] + 1<<15) >> 16)
			}
			o += 8
		}
	}
}
