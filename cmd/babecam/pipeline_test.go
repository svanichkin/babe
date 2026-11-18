package main

import (
	"image"
	"image/color"
	"testing"
	"time"
)

func TestCameraImageYCbCr(t *testing.T) {
	input := []byte{10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120}
	out, err := cameraImage(input, 2, 2, nil)
	if err != nil {
		t.Fatal(err)
	}
	for i := 0; i < 4; i++ {
		if out.Y[i] != input[i*3] || out.Cb[i] != input[i*3+1] || out.Cr[i] != input[i*3+2] {
			t.Fatalf("pixel %d", i)
		}
	}
	again, err := cameraImage(input, 2, 2, out)
	if err != nil || again != out {
		t.Fatal("buffer not reused")
	}
	for _, d := range [][2]int{{0, 1}, {1, 0}, {3, 2}, {16385, 1}, {1, 16385}} {
		if _, e := cameraImage(input, d[0], d[1], nil); e == nil {
			t.Fatalf("accepted %v", d)
		}
	}
}
func TestCodecCameraCycle(t *testing.T) {
	const w, h = 16, 16
	input := make([]byte, w*h*3)
	for i := 0; i < w*h; i++ {
		input[i*3] = byte((i * 7) % 256)
		input[i*3+1] = byte(128 + i%8)
		input[i*3+2] = byte(128 - i%8)
	}
	p := newProcessor()
	for _, q := range []int{0, 20, 50, 100, 20} {
		got, n, e := p.process(input, w, h, q)
		if e != nil {
			t.Fatal(e)
		}
		if n <= 0 || got.Bounds() != image.Rect(0, 0, w, h) {
			t.Fatalf("q%d bad frame", q)
		}
		if q == 100 {
			src, _ := cameraImage(input, w, h, nil)
			for y := 0; y < h; y++ {
				for x := 0; x < w; x++ {
					if got.RGBAAt(x, y) != color.RGBAModel.Convert(src.At(x, y)).(color.RGBA) {
						t.Fatalf("q100 differs at %d,%d", x, y)
					}
				}
			}
		}
	}
}
func TestMeter(t *testing.T) {
	var m meter
	t0 := time.Unix(1, 0)
	m.add(t0, 1024, 0, 0, false)
	m.add(t0.Add(500*time.Millisecond), 1024, 0, 0, false)
	if m.fps != 0 {
		t.Fatal("early update")
	}
	m.add(t0.Add(time.Second), 1024, 0, 0, false)
	if m.fps != 3 || m.frameB != 1024 || m.rateB != 3072 {
		t.Fatalf("got %.1f fps, %.0f B a frame, %.0f B/s", m.fps, m.frameB, m.rateB)
	}
	m.add(t0.Add(2*time.Second), 512, 0, 0, false)
	if m.fps != 1 || m.frameB != 512 || m.rateB != 512 {
		t.Fatal("window reset")
	}
}
