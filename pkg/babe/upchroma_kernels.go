package babe

// upRowGo draws one row of a half resolution plane up (upChroma): near is
// the source row nearer the output row, far the other (weights 3 and 1);
// dst is the output row, cw the source's width. It fills the outputs of
// the source pixels i0 to i1 (2i and 2i+1), each pixel at the 2x2's
// centre, the edges repeated.
func upRowGo(dst, near, far []byte, cw, i0, i1 int) {
	v := func(i int) int {
		i = max(0, min(cw-1, i))
		return 3*int(near[i]) + int(far[i])
	}
	for i := i0; i < i1; i++ {
		t := 3 * v(i)
		if 2*i < len(dst) {
			dst[2*i] = byte((v(i-1) + t + 8) >> 4)
		}
		if 2*i+1 < len(dst) {
			dst[2*i+1] = byte((t + v(i+1) + 8) >> 4)
		}
	}
}

// upChroma draws the half resolution plane src (cw x ch) at w x h into
// dst: bilinear, its pixels at the 2x2s' centres (weights 1/4 and 3/4
// each way), the edges repeated.
func upChroma(dst, src []byte, w, h, cw, ch int, parallel bool) {
	parallelRows(parallel && w*h >= 1<<18, w, h, func(y0, y1 int) {
		for y := y0; y < y1; y++ {
			j := y >> 1
			f := j - 1 // the row above for an even row, below for an odd one
			if y&1 != 0 {
				f = j + 1
			}
			f = max(0, min(ch-1, f))
			upRow(dst[y*w:y*w+w], src[j*cw:j*cw+cw], src[f*cw:f*cw+cw], cw)
		}
	})
}
