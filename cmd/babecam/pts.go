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
// its panel and each frame's in ptsLogPath.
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
	sent        time.Time // when the last frame was coded
}

// ptsOneFps is the window's switch: the frames coded a second at most (the
// picture between kept, nothing sent).
var ptsOneFps bool

// ptsLogPath is the frames' log: a line a frame (the time, q, the bytes,
// by part, the points and what they were).
func ptsLogPath() string {
	home, _ := os.UserHomeDir()
	return filepath.Join(home, "Library", "Logs", "BabeCam", "pts.log")
}

// name: the menu's.
func (c *ptsVideo) name() string { return "Pts (видео, точки)" }

// panel is the lines left of the picture: the last second's traffic by
// part and the last frame's points and 8 x 8s.
func (c *ptsVideo) panel() string {
	if c.enc == nil {
		return ""
	}
	l := c.last
	total := 0.0
	for _, v := range l {
		total += v
	}
	pct := func(v float64) float64 { return 100 * v / max(total, 1) }
	return fmt.Sprintf("q%d, %d к/с\n\nЗа секунду, байт:\n  новые 8×8  %6.0f %3.0f%%\n  сдвиги     %6.0f %3.0f%%\n  флаги      %6.0f %3.0f%%\n  отбросы    %6.0f %3.0f%%\n  индексы    %6.0f %3.0f%%\n  всего      %6.0f\n\nКадр:\n  точек      %6d\n  сдвинулось %6d\n  8×8 перенесено %d\n  8×8 из палитры %d\n  8×8 новых      %d\n  8×8 отброшено  %d\n  видов в палитрах %d",
		c.q, c.fps,
		l[babe.PtsNewViews], pct(l[babe.PtsNewViews]), l[babe.PtsShifts], pct(l[babe.PtsShifts]), l[babe.PtsFlags], pct(l[babe.PtsFlags]),
		l[babe.PtsDropped], pct(l[babe.PtsDropped]), l[babe.PtsIndices], pct(l[babe.PtsIndices]), total,
		c.enc.Points, c.enc.Moving, c.enc.Kept, c.enc.FromViews, c.enc.New, c.enc.Carved, c.enc.Views)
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
	if ptsOneFps && c.shown != nil && time.Since(c.sent) < time.Second {
		return c.shown, 0, nil
	}
	c.sent = time.Now()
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
		fmt.Fprintf(c.log, "%s q%d %d B: new views %.0f, shifts %.0f, flags %.0f, dropped %.0f, indices %.0f; points %d (moved %d); 8x8s kept %d, views %d, new %d, dropped %d\n",
			time.Now().Format("15:04:05.000"), q, len(b), p[babe.PtsNewViews], p[babe.PtsShifts], p[babe.PtsFlags], p[babe.PtsDropped], p[babe.PtsIndices],
			c.enc.Points, c.enc.Moving, c.enc.Kept, c.enc.FromViews, c.enc.New, c.enc.Carved)
	}
	if c.shown == nil || c.shown.Rect != im.Rect {
		c.shown = image.NewRGBA(im.Rect)
	}
	copy(c.shown.Pix, im.Pix)
	return c.shown, len(b), nil
}
