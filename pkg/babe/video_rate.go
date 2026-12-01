package babe

import (
	"image"
	"math"
	"time"
)

// VideoRate fits a video (split or block) into a channel of Rate bytes a
// second: before each camera frame it says whether to send one and at which
// quality, from what the channel has room for and how much the picture
// changed since the last one sent.
//
// The channel is a bucket of bytes filled at Rate, up to videoRateHold seconds
// of it. A frame's size is foreseen as the codec's at the quality (curve, from
// the calls) times a power of the change, the rest learnt from the frames sent;
// the quality is the one that takes half of the bucket and a little more. A
// frame waits only for the bucket to be out of debt (waiting for a better
// quality, q5 or q10, cost 1 to 2.5 dB of the calls: the picture late).
type VideoRate struct {
	Rate float64 // bytes a second

	curve    []float64
	keyTimes float64 // a keyframe's bytes against a frame's
	tokens   float64
	at       time.Duration // the last Next
	started  bool
	q        float64
	bias     float64 // learnt: log2 of the size against the foreseen
	luma     []byte  // the camera frame last sent, shrunk by 4
	now      []byte
	change   float64
	foreseen float64
	refresh  float64 // a refresh's bytes (mean)
}

const (
	videoRateHold  = 2.0
	videoRateMin   = 400.0 // the bucket holds this at least (a refresh)
	videoRateRise  = 1.5   // the quality rises by this a frame at most
	videoRateOwes  = 3.0   // seconds of the rate owed at most (a keyframe)
	videoRatePower = 0.8   // of the change
)

// The bytes a frame of the call by quality, in steps of 10 (call1).
var (
	splitRateCurve = []float64{33, 72, 104, 169, 272, 500, 1171, 2900, 6984, 13900, 20000}
	blockRateCurve = []float64{90, 119, 199, 318, 464, 660, 1380, 3000, 5800, 11000, 18000}
)

// NewSplitVideoRate and NewBlockVideoRate fit split and block video into rate
// bytes a second.
func NewSplitVideoRate(rate float64) *VideoRate {
	return &VideoRate{Rate: rate, curve: splitRateCurve, keyTimes: 6, refresh: 300}
}

func NewBlockVideoRate(rate float64) *VideoRate {
	return &VideoRate{Rate: rate, curve: blockRateCurve, keyTimes: 20, refresh: 100}
}

// size is the call's bytes at quality q.
func (r *VideoRate) size(q float64) float64 {
	q = max(0, min(100, q)) / 10
	i := min(int(q), len(r.curve)-2)
	t := q - float64(i)
	return math.Exp((1-t)*math.Log(r.curve[i]) + t*math.Log(r.curve[i+1]))
}

// quality is the quality of size b on the curve (0-99).
func (r *VideoRate) quality(b float64) float64 {
	lo, hi := 0.0, 99.0
	for range 20 {
		if m := (lo + hi) / 2; r.size(m) > b {
			hi = m
		} else {
			lo = m
		}
	}
	return lo
}

// shrink is frame's luma by 4 each way (the mean of each 4 x 4).
func (r *VideoRate) shrink(frame *image.YCbCr) {
	w, h := frame.Rect.Dx()/4, frame.Rect.Dy()/4
	r.now = grow(r.now, w*h)
	for y := range h {
		for x := range w {
			s := 0
			for k := range 4 {
				p := frame.Y[frame.YOffset(4*x, 4*y+k):]
				s += int(p[0]) + int(p[1]) + int(p[2]) + int(p[3])
			}
			r.now[y*w+x] = byte((s + 8) >> 4)
		}
	}
}

// factor is the size's dependence on the change (1 at a talking head's).
func (r *VideoRate) factor() float64 {
	return math.Pow((r.change+0.3)/1.8, videoRatePower) * math.Exp2(r.bias)
}

// Next says whether to send the camera's frame at time now (from the start),
// at which quality, and whether the codec may refresh in it.
func (r *VideoRate) Next(frame *image.YCbCr, now time.Duration) (q int, send, refresh bool) {
	if !r.started {
		r.started, r.at = true, now
		r.tokens = r.Rate / 4
		r.shrink(frame)
		r.change = 1.5
		r.q = min(r.quality(r.Rate/r.keyTimes), 20) // a keyframe of a second
		r.foreseen = 0                              // a keyframe teaches nothing
		return int(r.q), true, false
	}
	r.tokens = min(max(r.Rate*videoRateHold, videoRateMin), r.tokens+r.Rate*(now-r.at).Seconds())
	r.at = now
	if r.tokens <= 0 {
		return 0, false, false
	}
	r.shrink(frame)
	r.change = 0
	if len(r.luma) == len(r.now) {
		s := 0
		for i, v := range r.now {
			s += absInt(int(v) - int(r.luma[i]))
		}
		r.change = float64(s) / float64(len(r.now))
	}
	budget := r.Rate/60 + r.tokens/2
	f := r.factor()
	want := r.quality(budget / f)
	r.q = min(want, r.q+videoRateRise)
	r.foreseen = r.size(r.q) * f
	return int(r.q), true, r.tokens >= r.refresh/2
}

// Sent tells what the frame Next let go took (0: the codec sent nothing) and
// whether it was a refresh.
func (r *VideoRate) Sent(n int, refreshed bool) {
	r.tokens = max(-r.Rate*videoRateOwes, r.tokens-float64(n))
	if n == 0 {
		return
	}
	r.luma = append(r.luma[:0], r.now...)
	switch {
	case refreshed:
		r.refresh = 0.7*r.refresh + 0.3*float64(n)
	case r.foreseen > 0:
		r.bias = max(-5, min(5, r.bias+0.25*max(-2, min(2, math.Log2(float64(n)/r.foreseen)))))
	}
}

// Quality is the quality Next gave last.
func (r *VideoRate) Quality() int { return int(r.q) }
