package babe

import (
	"bytes"
	"math/rand"
	"testing"
)

// The Go versions of the SIMD kernels run on the platforms without them
// (and in WebAssembly): each must give exactly what the kernel gives here.

func randBytes(r *rand.Rand, n int) []byte {
	b := make([]byte, n)
	r.Read(b)
	return b
}

func TestKernelsMatchGo(t *testing.T) {
	r := rand.New(rand.NewSource(7))
	const W = 96
	for round := 0; round < 20; round++ {
		a, b := randBytes(r, W*70), randBytes(r, W*70)
		if round%4 == 0 {
			for i := range b {
				b[i] = a[i] // equal blocks: zero differences
			}
		}
		for _, w := range []int{16, 32, 48, 64} {
			for _, rows := range []int{1, 7, 16, 64} {
				if got, want := sadRows(a, b, W, w, rows), sadRowsGo(a, b, W, w, rows); got != want {
					t.Fatalf("sadRows %d %d: %d, Go %d", w, rows, got, want)
				}
				for _, off := range []int{-300, -40, 0, 17, 255} {
					if got, want := sadOffRows(a, b, W, w, rows, off), sadOffRowsGo(a, b, W, w, rows, max(-255, min(255, off))); got != want {
						t.Fatalf("sadOffRows %d %d %d: %d, Go %d", w, rows, off, got, want)
					}
				}
				if got, want := sumRows(a, W, w, rows), sumRowsGo(a, W, w, rows); got != want {
					t.Fatalf("sumRows: %d, Go %d", got, want)
				}
			}
		}
		for _, rows := range []int{1, 8, 64} {
			var s1, s2 [65 * 65]uint32
			satSqDiff(a, b, W, &s1, rows)
			satSqDiffGo(a, b, W, &s2, rows)
			if s1 != s2 {
				t.Fatalf("satSqDiff rows %d", rows)
			}
			s1, s2 = [65 * 65]uint32{}, [65 * 65]uint32{}
			satSum(a, W, &s1, rows)
			satSumGo(a, W, &s2, rows)
			if s1 != s2 {
				t.Fatalf("satSum rows %d", rows)
			}
			if got, want := sad8(a, b, W, W-8, rows), sad8Go(a, b, W, W-8, rows); got != want {
				t.Fatalf("sad8: %d, Go %d", got, want)
			}
		}
		// Bounds of a tile's smallest rectangles.
		var o1, o2 [6][1024]byte
		boundsBase64(a, W, o1[0][:], o1[1][:], o1[2][:], o1[3][:], o1[4][:], o1[5][:])
		boundsBase64Go(a, W, o2[0][:], o2[1][:], o2[2][:], o2[3][:], o2[4][:], o2[5][:])
		if o1 != o2 {
			t.Fatal("boundsBase64 differs from Go")
		}
		for _, n := range []int{5, 16, 37, 64} {
			l1, h1 := make([]byte, n), make([]byte, n)
			l2, h2 := make([]byte, n), make([]byte, n)
			al, ah, bl, bh := a[:n], b[:n], a[n:2*n], b[n:2*n]
			boundsRows(l1, h1, al, ah, bl, bh)
			boundsRowsGo(l2, h2, al, ah, bl, bh, 0)
			if !bytes.Equal(l1, l2) || !bytes.Equal(h1, h2) {
				t.Fatalf("boundsRows %d differs from Go", n)
			}
			o3, o4 := make([]byte, 3*n), make([]byte, 3*n)
			interleave3(o3, a[:n], b[:n], a[2*n:3*n])
			interleave3Go(o4, a[:n], b[:n], a[2*n:3*n], 0)
			if !bytes.Equal(o3, o4) {
				t.Fatalf("interleave3 %d differs from Go", n)
			}
			s1, s2 := make([]uint16, n), make([]uint16, n)
			boxRows(s1, a, W, 9)
			boxRowsGo(s2, a, W, 9)
			for i := range s1 {
				if s1[i] != s2[i] {
					t.Fatalf("boxRows %d differs from Go", n)
				}
			}
		}
		// Text cells: the mask and the sums under a pattern.
		var blk cellBlock
		for i := range blk {
			blk[i] = r.Uint32() & 0xffffff
			if round%3 == 0 {
				blk[i] &= 0xf0f0f0 // fewer levels: ties
			}
		}
		if got, want := cellMask(&blk), cellMaskGo(&blk); got != want {
			t.Fatalf("cellMask %x, Go %x", got, want)
		}
		pat := r.Uint32()
		var c1, c2 [6]uint32
		cellSums(&blk, pat, &c1)
		cellSumsGo(&blk, pat, &c2)
		if c1 != c2 {
			t.Fatal("cellSums differs from Go")
		}
	}
}

// TestBoxBlurLargeRadius checks the Go box blur (radii past the kernels'
// lanes) against the kernels' radius on a plane flat enough for both.
func TestBoxBlurLargeRadius(t *testing.T) {
	r := rand.New(rand.NewSource(3))
	w, h := 300, 290
	p := randBytes(r, w*h)
	q := bytes.Clone(p)
	boxBlurPlane(p, w, h, 140, false)
	boxBlurPlaneGo(q, w, h, 140, true)
	if !bytes.Equal(p, q) {
		t.Fatal("box blur differs with parallel rows")
	}
	// A constant plane stays constant at any radius.
	c := bytes.Repeat([]byte{77}, w*h)
	boxBlurPlane(c, w, h, 200, false)
	for _, v := range c {
		if v != 77 {
			t.Fatal("constant plane changed")
		}
	}
}

// TestKernelsNoRows calls the kernels with no rows: nothing summed, the
// tables left alone.
func TestKernelsNoRows(t *testing.T) {
	var sat [65 * 65]uint32
	if sadRows(nil, nil, 64, 16, 0) != 0 || sadOffRows(nil, nil, 64, 16, 0, 3) != 0 || sumRows(nil, 64, 16, 0) != 0 || sad8(nil, nil, 8, 8, 0) != 0 {
		t.Fatal("a sum of no rows")
	}
	satSqDiff(nil, nil, 64, &sat, 0)
	satSum(nil, 64, &sat, 0)
	if s, _ := halfSAD16(nil, nil, 16, 0, 1, 0); s != 0 {
		t.Fatal("a half SAD of no rows")
	}
}
