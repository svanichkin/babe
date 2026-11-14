package classic

import "testing"

func TestDeblock4(t *testing.T) {
	const w, h = 16, 8
	pix := make([]byte, w*h*4)
	set := func(x, y int, v byte) { pix[(y*w+x)*4] = v }
	// Four solid cells in a row stepping by 4, then one cell with a strong
	// pattern; a second row of cells copies the first.
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			v := byte(100 + 4*(x/4))
			if x >= 12 {
				v = 20
				if (x+y)%2 == 0 {
					v = 220
				}
			}
			set(x, y, v)
		}
	}
	orig := append([]byte(nil), pix...)
	deblock4(pix, w*4, w, h, 0, 10, 30, make([]byte, 24), make([]bool, 24), false)
	at := func(p []byte, x, y int) int { return int(p[(y*w+x)*4]) }
	// The ramp becomes monotonic and continuous across cell boundaries.
	for x := 1; x < 12; x++ {
		if d := at(pix, x, 2) - at(pix, x-1, 2); d < 0 || d > 2 {
			t.Fatalf("x=%d: step %d", x, d)
		}
	}
	// Cell centres keep their level; the high-contrast cell is untouched.
	for y := 0; y < h; y++ {
		for x := 12; x < w; x++ {
			if at(pix, x, y) != at(orig, x, y) {
				t.Fatalf("pattern pixel %d,%d changed", x, y)
			}
		}
	}
	// Other channels are not touched.
	for i := range pix {
		if i%4 != 0 && pix[i] != orig[i] {
			t.Fatal("other channel changed")
		}
	}
}
