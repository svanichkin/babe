package main

import (
	"fmt"
	"image"
	"os"
	"path/filepath"
	"time"

	"github.com/svanichkin/Babe/pkg/babe"
)

// ptsVideo is Babe pts (pkg/babe/pts.go): video as points that move and
// carry their areas, each with its palette of views. Frames go straight
// (no simulated path yet). Its traffic by part (the last second's) is in
// its name and each frame's in ptsLogPath.
type ptsVideo struct {
	enc   *babe.PtsEncoder
	dec   *babe.PtsDecoder
	q     int
	src   []byte
	shown *image.RGBA
	// The traffic by part: this second's sums, the last second's.
	since       time.Time
	sum, last   [5]float64
	frames, fps int
	log         *os.File
}

// ptsLogPath is the frames' log: a line a frame (the time, q, the bytes,
// by part, the points and what they were).
func ptsLogPath() string {
	home, _ := os.UserHomeDir()
	return filepath.Join(home, "Library", "Logs", "BabeCam", "pts.log")
}

// name: the menu's before the first frame, then the traffic by part.
func (c *ptsVideo) name() string {
	if c.enc == nil {
		return "Pts (видео, точки)"
	}
	l := c.last
	return fmt.Sprintf("Pts (q%d, точек %d: перенесено %d, из палитры %d, новых %d, отброшено 8×8 %d) · за секунду, Б: новые виды %.0f, сдвиги %.0f, флаги %.0f, отбросы %.0f, индексы %.0f",
		c.q, c.enc.Points, c.enc.Kept, c.enc.FromViews, c.enc.New, c.enc.Carved,
		l[babe.PtsNewViews], l[babe.PtsShifts], l[babe.PtsFlags], l[babe.PtsDropped], l[babe.PtsIndices])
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
		c.since = time.Now()
		if err := os.MkdirAll(filepath.Dir(ptsLogPath()), 0o755); err == nil {
			c.log, _ = os.OpenFile(ptsLogPath(), os.O_CREATE|os.O_WRONLY|os.O_APPEND, 0o644)
		}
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
	p := c.enc.Parts
	for i := range c.sum {
		c.sum[i] += p[i]
	}
	c.frames++
	if now := time.Now(); now.Sub(c.since) >= time.Second {
		c.last, c.sum, c.fps, c.frames, c.since = c.sum, [5]float64{}, c.frames, 0, now
	}
	if c.log != nil {
		fmt.Fprintf(c.log, "%s q%d %d B: new views %.0f, shifts %.0f, flags %.0f, dropped %.0f, indices %.0f; points %d (kept %d, views %d, new %d), 8x8s dropped %d\n",
			time.Now().Format("15:04:05.000"), q, len(b), p[babe.PtsNewViews], p[babe.PtsShifts], p[babe.PtsFlags], p[babe.PtsDropped], p[babe.PtsIndices],
			c.enc.Points, c.enc.Kept, c.enc.FromViews, c.enc.New, c.enc.Carved)
	}
	if c.shown == nil || c.shown.Rect != im.Rect {
		c.shown = image.NewRGBA(im.Rect)
	}
	copy(c.shown.Pix, im.Pix)
	return c.shown, len(b), nil
}
