package main

import (
	"fmt"
	"image"
	"image/color"
	"sync"
	"time"

	"github.com/svanichkin/Babe/internal/brushpaint"
)

// brushPhoto is internal/brushpaint live: a camera frame painted with
// brushes as in a paint program, up to 5 KB, with no time limit (seconds a
// frame, on all cores, in the background); the last finished painting is
// shown while the next one is made.
type brushPhoto struct {
	mu    sync.Mutex
	gen   int // a stop forgets a painting under way
	busy  bool
	out   *image.RGBA
	st    brushpaint.Stats
	spent time.Duration
}

const brushPhotoBytes = 5000

func (*brushPhoto) name() string { return "Кисти (фото, 5 КБ, без сжатия)" }

func (v *brushPhoto) stop() {
	v.mu.Lock()
	v.gen++
	v.busy, v.out = false, nil
	v.mu.Unlock()
}

func (v *brushPhoto) panel() string {
	v.mu.Lock()
	defer v.mu.Unlock()
	if v.out == nil {
		return "Кисти как в фотошопе (мягкие круглые пятна, овалы, линии, края; без сетки)\n\nРисую первый кадр… (несколько секунд)"
	}
	s := v.st
	return fmt.Sprintf("Кисти как в фотошопе: мягкие круглые пятна, овалы, линии, края; любой размер, поворот и место, без сетки. Кадр с камеры рисуется с нуля до %d Б без ограничения времени; показан последний готовый\n\nОтпечатков: %d\n  круглых: %d\n  овалов: %d\n  линий: %d\n  краёв: %d\nY PSNR: %.2f dB\nРисовался: %.1f с\n\nКадр: %d Б (отпечаток 6 Б)",
		brushPhotoBytes, s.Stamps, s.ByKind[0], s.ByKind[1], s.ByKind[2], s.ByKind[3], s.PSNR, v.spent.Seconds(), s.Bytes)
}

func (v *brushPhoto) run(frame *image.YCbCr, _ *image.RGBA, _ int) (*image.RGBA, int, error) {
	if frame.SubsampleRatio != image.YCbCrSubsampleRatio444 {
		return nil, 0, fmt.Errorf("brushes: 4:4:4 frames only")
	}
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	v.mu.Lock()
	if !v.busy {
		var src [3][]byte
		for k := range src {
			src[k] = make([]byte, w*h)
		}
		for y := 0; y < h; y++ {
			copy(src[0][y*w:][:w], frame.Y[y*frame.YStride:])
			copy(src[1][y*w:][:w], frame.Cb[y*frame.CStride:])
			copy(src[2][y*w:][:w], frame.Cr[y*frame.CStride:])
		}
		v.busy = true
		gen := v.gen
		go func() {
			start := time.Now()
			shown, st := brushpaint.Paint(src, w, h, brushPhotoBytes)
			out := image.NewRGBA(image.Rect(0, 0, w, h))
			for i := 0; i < w*h; i++ {
				r, g, b := color.YCbCrToRGB(shown[0][i], shown[1][i], shown[2][i])
				o := 4 * i
				out.Pix[o], out.Pix[o+1], out.Pix[o+2], out.Pix[o+3] = r, g, b, 255
			}
			v.mu.Lock()
			if gen == v.gen {
				v.out, v.st, v.spent, v.busy = out, st, time.Since(start), false
			}
			v.mu.Unlock()
		}()
	}
	out, n := v.out, v.st.Bytes
	v.mu.Unlock()
	if out == nil || out.Rect.Dx() != w || out.Rect.Dy() != h {
		// Nothing painted yet: the camera's frame as it is, 0 bytes.
		out = image.NewRGBA(image.Rect(0, 0, w, h))
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				r, g, b := color.YCbCrToRGB(frame.Y[y*frame.YStride+x], frame.Cb[y*frame.CStride+x], frame.Cr[y*frame.CStride+x])
				o := 4 * (y*w + x)
				out.Pix[o], out.Pix[o+1], out.Pix[o+2], out.Pix[o+3] = r, g, b, 255
			}
		}
		n = 0
	}
	return out, n, nil
}
