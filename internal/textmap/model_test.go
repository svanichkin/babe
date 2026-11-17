package textmap

import (
	"math/rand"
	"testing"
)

func TestKernelMatchesIntegerReference(t *testing.T) {
	r := rand.New(rand.NewSource(91))
	for trial := 0; trial < 2000; trial++ {
		var m Model
		var in [Inputs]int8
		for k := range in {
			in[k] = int8(r.Intn(128))
		}
		for j := range m.W1 {
			for k := range m.W1[j] {
				m.W1[j][k] = int8(r.Intn(256) - 128)
			}
			m.B1[j] = int32(r.Intn(200001) - 100000)
			m.W2[j] = int8(r.Intn(256) - 128)
		}
		m.B2 = int32(r.Intn(100001) - 50000)
		if a, b := predict(&m, &in), predictGo(&m, &in); a != b {
			t.Fatalf("trial%d: %d != %d", trial, a, b)
		}
	}
}

func TestMapEdgesAndEarlyExit(t *testing.T) {
	var d Detector
	for _, dims := range [][2]int{{1, 1}, {7, 9}, {8, 8}, {15, 17}, {640, 480}} {
		w, h := dims[0], dims[1]
		p := make([]byte, (w+3)*h)
		for i := range p {
			p[i] = 110
		}
		m, e := d.Luma(p, w, h, w+3)
		if e != nil {
			t.Fatal(e)
		}
		if len(m.Scores) != ((w+7)/8)*((h+7)/8) || m.Skipped != len(m.Scores) {
			t.Fatal("flat map size/skip")
		}
		for _, v := range m.Scores {
			if v != 0 {
				t.Fatal("flat predicted text")
			}
		}
	}
	p := make([]byte, 64)
	for y := 0; y < 8; y++ {
		for x := 0; x < 8; x++ {
			p[y*8+x] = byte(20 + 3*x + 2*y)
		}
	}
	if !Features(p, 8, 8, 8, 0, 0).Skip {
		t.Fatal("plane was not skipped")
	}
	// Thin strokes must survive even when none of the corners sees them.
	for y := 0; y < 8; y++ {
		p[y*8+3] = 220
	}
	if Features(p, 8, 8, 8, 0, 0).Skip {
		t.Fatal("thin stroke skipped")
	}
	if _, e := d.RGBX(nil, 1, 1, 4); e == nil {
		t.Fatal("accepted short RGBX")
	}
}

func BenchmarkTextMap640(b *testing.B) {
	for _, name := range []string{"flat", "textured"} {
		b.Run(name, func(b *testing.B) {
			p := make([]byte, 640*480)
			r := rand.New(rand.NewSource(1))
			for i := range p {
				p[i] = 100
				if name == "textured" {
					p[i] = byte(r.Intn(256))
				}
			}
			var d Detector
			d.Luma(p, 640, 480, 640)
			b.ReportAllocs()
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				if _, e := d.Luma(p, 640, 480, 640); e != nil {
					b.Fatal(e)
				}
			}
		})
	}
}

// BenchmarkStages640 reports individual costs for 4800 non-flat cells.
// It uses one CPU and compares phases on the same deterministic input.
func BenchmarkStages640(b *testing.B) {
	const w, h = 640, 480
	p := make([]byte, w*h)
	r := rand.New(rand.NewSource(78))
	r.Read(p)
	cells := make([]Cell, w*h/64)
	inputs := make([][Inputs]int8, len(cells))
	for y := 0; y < h/8; y++ {
		for x := 0; x < w/8; x++ {
			cells[y*(w/8)+x] = Features(p, w, w, h, x*8, y*8)
		}
	}
	for y := 0; y < h/8; y++ {
		for x := 0; x < w/8; x++ {
			inputs[y*(w/8)+x] = Input(cells, w/8, h/8, x, y)
		}
	}
	var sink int32
	b.Run("features", func(b *testing.B) {
		for i := 0; i < b.N; i++ {
			for y := 0; y < h/8; y++ {
				for x := 0; x < w/8; x++ {
					cells[y*(w/8)+x] = Features(p, w, w, h, x*8, y*8)
				}
			}
		}
		sink += int32(cells[0].F[0])
	})
	b.Run("context", func(b *testing.B) {
		for i := 0; i < b.N; i++ {
			for y := 0; y < h/8; y++ {
				for x := 0; x < w/8; x++ {
					inputs[y*(w/8)+x] = Input(cells, w/8, h/8, x, y)
				}
			}
		}
		sink += int32(inputs[0][0])
	})
	b.Run("mlp", func(b *testing.B) {
		for i := 0; i < b.N; i++ {
			for j := range inputs {
				sink += predict(&Default, &inputs[j])
			}
		}
	})
	if sink == 123456789 {
		b.Fatal(sink)
	}
}
