package main

import (
	"fmt"
	"image"
	"image/color"

	"github.com/svanichkin/Babe/internal/anchorhash"
)

// anchorHashVideo is internal/anchorhash live (the anchors' scheme as the
// user gave it): no packets, the decoder's picture, the bytes as sent.
type anchorHashVideo struct {
	c    anchorhash.Coder
	src  [3][]byte
	out  *image.RGBA
	dark bool
}

func (*anchorHashVideo) name() string { return "Якоря + хеш (8×8, без сжатия)" }

// stop forgets the stream: coming back starts from a live frame.
func (v *anchorHashVideo) stop() { *v = anchorHashVideo{} }

func (v *anchorHashVideo) panel() string {
	s := v.c.Stats
	a := max(1, s.Anchors)
	return fmt.Sprintf("Якоря на блоках 8×8, хеш 32 бита, общий кеш; без сжатия\n\nЯкорей: %d\nСдвинулись: %d (%.0f%%)\nТот же вид: %d (%.0f%%)\nПрежний вид по хешу: %d (%.0f%%)\nПоправка яркости и цвета: %d\nВид соседа: %d\nИз общего кеша: %d\nНовый вид: %d (%.0f%%)\nГрупп: %d (якорей в них %d), единиц событий %d\n\nКадр: %d Б\n  номера и флаги: %d Б\n  сдвиги: %d Б\n  хеши: %d Б\n  поправки цвета: %d Б\n  виды соседей: %d Б\n  новые виды: %d Б\n  состав групп: %d Б",
		s.Anchors, s.Moved, 100*float64(s.Moved)/float64(a), s.Same, 100*float64(s.Same)/float64(a), s.Hashed, 100*float64(s.Hashed)/float64(a), s.Offset, s.Shared, s.Global, s.New, 100*float64(s.New)/float64(a), s.Groups, s.Grouped, s.Units,
		s.Bytes, s.IDBytes, s.MoveBytes, s.HashBytes, s.OffsetBytes, s.SharedBytes, s.NewBytes, s.GroupBytes)
}

// cacheMap is the picture with what the anchors did this frame tinted: red
// a new look (sent whole), green a look from the cache, yellow the
// brightness only; the unchanged as they are.
func (v *anchorHashVideo) cacheMap() *image.RGBA {
	if v.out == nil {
		return nil
	}
	m := image.NewRGBA(v.out.Rect)
	copy(m.Pix, v.out.Pix)
	w, h := m.Rect.Dx(), m.Rect.Dy()
	tint := map[byte][3]int{anchorhash.EventNew: {255, 0, 0}, anchorhash.EventCache: {0, 255, 0}, anchorhash.EventOffset: {255, 220, 0}}
	for _, e := range v.c.Events {
		t := tint[e.Kind]
		for y := e.Y; y < min(h, e.Y+anchorhash.B); y++ {
			for x := e.X; x < min(w, e.X+anchorhash.B); x++ {
				o := 4 * (y*w + x)
				for k := 0; k < 3; k++ {
					m.Pix[o+k] = byte((int(m.Pix[o+k]) + t[k]) / 2)
				}
			}
		}
	}
	return m
}

func (v *anchorHashVideo) run(frame *image.YCbCr, _ *image.RGBA, _ int) (*image.RGBA, int, error) {
	if frame.SubsampleRatio != image.YCbCrSubsampleRatio444 {
		return nil, 0, fmt.Errorf("anchors: 4:4:4 frames only")
	}
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	for k := range v.src {
		if len(v.src[k]) != w*h {
			v.src[k] = make([]byte, w*h)
		}
	}
	sum := 0
	for y := 0; y < h; y++ {
		copy(v.src[0][y*w:][:w], frame.Y[y*frame.YStride:])
		copy(v.src[1][y*w:][:w], frame.Cb[y*frame.CStride:])
		copy(v.src[2][y*w:][:w], frame.Cr[y*frame.CStride:])
		for _, p := range v.src[0][y*w:][:w] {
			sum += int(p)
		}
	}
	// A nearly black start (the camera warming up) is begun again.
	if v.dark {
		v.c = anchorhash.Coder{}
	}
	v.c.StayRadius, v.c.Phases, v.c.RecallRadius, v.c.EyeGuard, v.c.Layers = 4, true, 1, 20, true // the experiment: the cache within 1 bit, the eye's guard; two layers' motion
	v.c.StoreVariants, v.c.StoreGate, v.c.Persist, v.c.Palette = 4, 28, 4, 28                     // the experiment: looks chosen by what the decoder shows; a stuck look renewed; the place's palette
	v.c.Correct, v.c.PackEvents, v.c.Brush, v.c.Strokes = 48, true, true, 2                       // the experiment: a new look as a known one (or a flat colour), learned brush strokes and a correction; the events packed; soft brushes
	shown := v.c.Encode(v.src, w, h)
	if v.c.Stats.New == v.c.Stats.Anchors {
		v.dark = sum < 24*w*h
	}
	if v.out == nil || v.out.Rect.Dx() != w || v.out.Rect.Dy() != h {
		v.out = image.NewRGBA(image.Rect(0, 0, w, h))
	}
	for i := 0; i < w*h; i++ {
		r, g, b := color.YCbCrToRGB(shown[0][i], shown[1][i], shown[2][i])
		o := 4 * i
		v.out.Pix[o], v.out.Pix[o+1], v.out.Pix[o+2], v.out.Pix[o+3] = r, g, b, 255
	}
	return v.out, v.c.Stats.Bytes, nil
}
