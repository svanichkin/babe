package main

import (
	"fmt"
	"image"

	"github.com/svanichkin/Babe/pkg/babe"
)

// expVideo is Babe exp (pkg/babe/exp.go): video as coloured shapes from a
// palette learnt on the way. Frames go straight (no simulated path yet).
type expVideo struct {
	enc   *babe.ExpEncoder
	dec   *babe.ExpDecoder
	q     int
	src   []byte
	shown *image.RGBA
}

// name: the menu's before the first frame, then the palette's state.
func (c *expVideo) name() string {
	if c.enc == nil {
		return "Exp (видео, формы)"
	}
	return fmt.Sprintf("Exp (видео, q%d: форм в палитре %d, областей в кадре %d, из палитры %d, сдвиг %d,%d по %d точкам)", c.q, c.enc.Shapes, c.enc.Sent, c.enc.Hits, c.enc.Shift[0], c.enc.Shift[1], c.enc.Tracked)
}

func (c *expVideo) source() []byte { return c.src }

// outlined is the picture shown with the shapes outlined (the window's
// switch; display only), larger so the lines fall between pixels: at
// least 1920 wide, 2 to 8 times.
func (c *expVideo) outlined() *image.RGBA {
	if c.dec == nil || c.shown == nil {
		return nil
	}
	return c.dec.Outlined(max(2, min(8, (1920+c.shown.Rect.Dx()-1)/c.shown.Rect.Dx())))
}

func (c *expVideo) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	if c.enc == nil {
		c.enc, c.dec = &babe.ExpEncoder{}, &babe.ExpDecoder{}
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
