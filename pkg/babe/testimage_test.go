package babe

import (
	"image"
	"image/color"
)

func splitTestImage(w, h int) *image.RGBA {
	img := image.NewRGBA(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			// A smooth ramp, a textured half and a sharp diagonal edge.
			v := 30 + x*150/max(w, 1) + y*50/max(h, 1)
			if x > w/2 && (x*7+y*3)%11 < 4 {
				v += 60
			}
			if x+y < w/3 {
				v = 230
			}
			v = min(v, 255)
			img.SetRGBA(x, y, color.RGBA{uint8(v), uint8(v * 3 / 4), uint8(255 - v/2), 255})
		}
	}
	return img
}
