package main

import (
	"fmt"
	"image"

	"github.com/svanichkin/Babe/pkg/babe"
)

// ptsVideo is Babe pts (pkg/babe/pts.go): video as points that move and
// carry their areas, each with its palette of views. Frames go straight
// (no simulated path yet).
type ptsVideo struct {
	enc   *babe.PtsEncoder
	dec   *babe.PtsDecoder
	q     int
	src   []byte
	shown *image.RGBA
}

// name: the menu's before the first frame, then the palette's state.
func (c *ptsVideo) name() string {
	if c.enc == nil {
		return "Pts (видео, точки)"
	}
	return fmt.Sprintf("Pts (видео, q%d: точек %d, на месте или сдвинуты %d, из палитры %d, новых %d, видов в палитрах %d)", c.q, c.enc.Points, c.enc.Kept, c.enc.FromViews, c.enc.New, c.enc.Views)
}

func (c *ptsVideo) source() []byte { return c.src }

// outlined is the picture shown with the points' areas outlined (the
// window's switch; display only), twice the size or more.
func (c *ptsVideo) outlined() *image.RGBA {
	if c.dec == nil || c.shown == nil {
		return nil
	}
	return c.dec.Outlined(max(2, min(8, (1920+c.shown.Rect.Dx()-1)/c.shown.Rect.Dx())))
}

func (c *ptsVideo) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	if c.enc == nil {
		c.enc, c.dec = &babe.PtsEncoder{}, &babe.PtsDecoder{}
	}
	c.q, c.src = q, frame.Y
	b, err := c.enc.Encode(frame, q)
	if err != nil {
		return nil, 0, err
	}
	im, err := c.dec.Decode(b)
	if err != nil {
		return nil, 0, err
	}
	if c.shown == nil || c.shown.Rect != im.Rect {
		c.shown = image.NewRGBA(im.Rect)
	}
	copy(c.shown.Pix, im.Pix)
	return c.shown, len(b), nil
}
