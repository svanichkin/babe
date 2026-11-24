package main

import (
	"encoding/binary"
	"fmt"
	"image"
	"image/draw"
	"time"

	"github.com/svanichkin/Babe/internal/pyr"
)

type regionVideo struct {
	enc                pyr.RegionEncoder
	dec                pyr.RegionDecoder
	shown              *image.RGBA
	src                []byte
	sc                 int
	path               *netPath
	forward            []blockDgram
	back               []regionControl
	probeAt            time.Duration
	confirmed, lastKey uint64
	shownAt            time.Duration
	bytes, replies     int
}
type regionControl struct {
	at   time.Duration
	seq  uint64
	kind byte
}

const (
	regionACK byte = iota
	regionProbe
	regionProgress
	regionRepair
)
const probeInterval = 500 * time.Millisecond

func (*regionVideo) name() string                  { return "Pyr (видео, кеш областей)" }
func (c *regionVideo) source() []byte              { return c.src }
func (c *regionVideo) temperatureMap() *image.RGBA { return c.enc.TemperatureMap() }
func (c *regionVideo) panel() string {
	s := c.enc.Stats
	p := s.Payload
	confirmed, visible := c.enc.CacheState()
	groups, variants := c.enc.VariantState()
	return fmt.Sprintf("Словарь: %d групп · %d вариантов · %d попаданий\nТрекинг: %d занято · %d подтверждено · %d видно\nЗаписей %d · из обновлений %d · объединений %d\nЗамен %d · удалений %d\nТепловая карта: %d/%d · холодных пикселей %d\nПакет: %d Б · ответы: %d Б\nСсылки на кеш: %d Б (%d пикс., горячих %d) · всего %d ссылок\nПиксели: %d Б · сдвиги: %d Б\nЗаписи: %d Б · уточнения: %d Б",
		groups, variants, s.VariantHits, s.Entries, confirmed, visible, s.Saves, s.Learned, s.Merged, s.Replaced, s.Expired,
		s.ThermalFrames, pyr.ThermalFrames, s.ColdPixels, c.bytes, c.replies,
		p.References, p.ReferencedPixels, p.HotReferencedPixels, s.Uses, p.Pixels, p.Moves, p.Definitions, p.Refinements)
}
func (c *regionVideo) netStatus() string {
	if c.path == nil {
		return ""
	}
	now := c.path.now()
	return pathLine(c.path, now, c.shown != nil, now-c.shownAt)
}
func (c *regionVideo) display(src []byte, t time.Duration) {
	im := c.dec.Picture()
	if c.shown == nil || im.Rect != c.shown.Rect {
		c.shown = image.NewRGBA(im.Rect)
	}
	draw.Draw(c.shown, im.Rect, im, im.Rect.Min, draw.Src)
	c.src, c.shownAt = src, t
}

func (c *regionVideo) reply(now time.Duration, seq uint64, kind byte) {
	c.replies += 9 // message type and packet sequence
	if at, ok := c.path.back(now); ok {
		c.back = append(c.back, regionControl{at, seq, kind})
	}
}
func (c *regionVideo) receive(now time.Duration) {
	queue := c.forward[:0]
	for _, p := range c.forward {
		if p.at > now {
			queue = append(queue, p)
			continue
		}
		if len(p.data) == 9 && p.data[0] == regionProbe {
			seq := binary.LittleEndian.Uint64(p.data[1:])
			if c.dec.Sequence() < seq {
				c.reply(now, seq, regionRepair)
			} else {
				c.reply(now, seq, regionProgress)
			}
			continue
		}
		seq := uint64(p.seq)
		if seq <= c.dec.Sequence() {
			continue
		}
		if _, err := c.dec.Decode(p.data); err != nil {
			c.reply(now, seq, regionRepair)
			continue
		}
		c.display(p.src, p.sentAt)
		c.reply(now, seq, regionACK)
	}
	c.forward = queue
	controls := c.back[:0]
	for _, p := range c.back {
		if p.at > now {
			controls = append(controls, p)
			continue
		}
		switch p.kind {
		case regionRepair:
			if p.seq >= c.lastKey && p.seq > c.confirmed {
				c.enc.ForceKeyframe()
			}
		case regionACK:
			c.enc.Acknowledge(binary.LittleEndian.AppendUint64(nil, p.seq))
			fallthrough
		case regionProgress:
			c.confirmed = max(c.confirmed, p.seq)
		}
	}
	c.back = controls
}

func (c *regionVideo) run(frame *image.YCbCr, _ *image.RGBA, q int) (*image.RGBA, int, error) {
	if c.sc != netChoice {
		*c = regionVideo{sc: netChoice}
		if netChoice > 0 {
			c.path = newNetPath(&netScenarios[netChoice])
		}
	}
	c.bytes, c.replies = 0, 0
	var now time.Duration
	if c.path != nil {
		now = c.path.now()
		c.receive(now)
	}
	b, err := c.enc.Encode(frame, q)
	if err != nil {
		return nil, 0, err
	}
	if len(b) > 0 {
		c.bytes = len(b)
		if c.path == nil {
			ack, err := c.dec.Decode(b)
			if err != nil {
				return nil, 0, err
			}
			c.enc.Acknowledge(ack)
			c.replies = 9
			c.display(frame.Y, now)
		} else {
			if b[12] == 1 {
				c.lastKey = c.enc.Sequence()
			}
			if at, ok := c.path.send(now, len(b)); ok {
				c.forward = append(c.forward, blockDgram{at: at, sentAt: now, seq: int(c.enc.Sequence()), data: b, src: append([]byte(nil), frame.Y...)})
			}
			c.probeAt = now + probeInterval
		}
	} else if c.path == nil {
		c.src = frame.Y
	} else if c.confirmed < c.enc.Sequence() && now >= c.probeAt {
		// An otherwise silent stream must also discover a lost final delta.
		// A probe carries no region definition and cannot install one.
		p := binary.LittleEndian.AppendUint64([]byte{regionProbe}, c.enc.Sequence())
		c.bytes = len(p)
		c.probeAt = now + probeInterval
		if at, ok := c.path.send(now, len(p)); ok {
			c.forward = append(c.forward, blockDgram{at: at, data: p})
		}
	}
	return c.shown, c.bytes + c.replies, nil
}
