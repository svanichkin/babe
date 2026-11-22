package main

import (
	"fmt"
	"image"
	"image/draw"

	"github.com/svanichkin/Babe/internal/pyr"
)

type pyrVideo struct {
	enc         pyr.Encoder
	dec         pyr.Decoder
	shown       *image.RGBA
	packetBytes int
}

func (*pyrVideo) name() string { return "Pyr (видео, пирамида без потерь)" }

func (c *pyrVideo) panel() string {
	s := c.enc.Stats
	payload := "блоки"
	switch {
	case s.Raw:
		payload = "пиксели"
	case s.Repeat:
		payload = "без изменений"
	case s.Solid:
		payload = "один цвет"
	case s.ChangedPixels > 0:
		payload = fmt.Sprintf("изменено пикселей: %d", s.ChangedPixels)
	}
	payload += fmt.Sprintf(" (%d Б)", c.packetBytes)
	return fmt.Sprintf("YCbCr 4:4:4 без потерь\nКачество не меняется\n\nКадр: %s\nПикселей отдельно: %d\nПравил в палитре: %d\nНовых: %d (%d Б)\n\nСсылки по размеру:\n2×1: %d\n2×2: %d\n4×2: %d\n4×4: %d\n8×4: %d\n8×8: %d", payload, s.Literals, s.Rules, s.NewRules, s.DefinitionBytes, s.Refs[0], s.Refs[1], s.Refs[2], s.Refs[3], s.Refs[4], s.Refs[5])
}

func (c *pyrVideo) run(frame *image.YCbCr, _ *image.RGBA, _ int) (*image.RGBA, int, error) {
	p, err := c.enc.Encode(frame)
	if err != nil {
		return nil, 0, err
	}
	c.packetBytes = len(p)
	if len(p) == 0 {
		return c.shown, 0, nil
	}
	im, err := c.dec.Decode(p)
	if err != nil {
		return nil, 0, err
	}
	if c.shown == nil || c.shown.Rect != im.Rect {
		c.shown = image.NewRGBA(im.Rect)
	}
	draw.Draw(c.shown, c.shown.Rect, im, im.Rect.Min, draw.Src)
	return c.shown, len(p), nil
}
