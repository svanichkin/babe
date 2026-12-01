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
// the calls) times a power of the change, by what the frames sent took at the
// quality and the change (stat) and a bias, both learnt on; the quality is the
// highest that takes half of the bucket and a little more. A frame waits only
// for the bucket to be out of debt (waiting for a better quality, q5 or q10,
// cost 1 to 2.5 dB of the calls: the picture late).
type VideoRate struct {
	Rate float64 // bytes a second

	curve    []float64
	keyTimes float64 // a keyframe's bytes against a frame's
	tokens   float64
	at       time.Duration // the last Next
	started  bool
	q        float64
	stat     videoRateStat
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
	videoRateLearn = 0.15  // of a frame's error, to the bias
	videoRateTrust = 4.0   // frames a statistic is trusted half after
)

// The bytes a frame of the call by quality, in steps of 10 (call1).
var (
	splitRateCurve = []float64{33, 72, 104, 169, 272, 500, 1171, 2900, 6984, 13900, 20000}
	blockRateCurve = []float64{90, 119, 199, 318, 464, 660, 1380, 3000, 5800, 11000, 18000}
)

// videoRateStat is what the frames sent took against the foreseen (log2), by the
// quality's ten (the frame's) and the change (log2), and how many were seen:
// the calls' to start with, learnt on.
type videoRateStat [10][6][2]float64

var (
	splitRateStat = videoRateStat{
		{{}, {-0.10, 8}, {0.01, 8}, {-0.01, 8}, {-0.09, 8}, {-0.24, 8}},
		{{}, {0.36, 8}, {0.25, 8}, {0.20, 8}, {0.01, 8}, {-0.12, 8}},
		{{}, {-0.19, 8}, {0.11, 8}, {0.13, 8}, {-0.17, 8}, {-0.24, 8}},
		{{}, {-0.23, 8}, {-0.03, 8}, {0.13, 8}, {0.01, 8}, {-0.27, 8}},
		{{}, {-0.25, 8}, {-0.08, 8}, {0.05, 8}, {-0.03, 8}, {-0.17, 8}},
		{{}, {-0.10, 8}, {0.11, 8}, {0.27, 8}, {-0.26, 8}, {}},
		{{}, {0.30, 8}, {0.82, 8}, {}, {}, {}},
		{{}, {}, {}, {}, {}, {}},
		{{}, {}, {}, {}, {}, {}},
		{{}, {}, {}, {}, {}, {}},
	}
	blockRateStat = videoRateStat{
		{{}, {0.52, 8}, {0.23, 8}, {-0.02, 8}, {-0.19, 8}, {-0.22, 8}},
		{{}, {0.21, 8}, {0.09, 8}, {0.28, 8}, {-0.17, 8}, {-0.10, 8}},
		{{}, {0.26, 8}, {0.05, 8}, {0.12, 8}, {-0.06, 8}, {-0.35, 8}},
		{{}, {-0.46, 8}, {0.08, 8}, {0.16, 8}, {-0.15, 8}, {-0.39, 8}},
		{{}, {-0.31, 8}, {0.25, 8}, {0.40, 8}, {-0.15, 8}, {}},
		{{}, {-0.25, 8}, {0.72, 8}, {}, {}, {}},
		{{}, {-0.40, 8}, {0.67, 8}, {}, {}, {}},
		{{}, {-0.56, 8}, {}, {}, {}, {}},
		{{}, {-0.04, 8}, {}, {}, {}, {}},
		{{}, {0.02, 8}, {}, {}, {}, {}},
	}
)

// changeBin is the change's column of the statistics.
func (r *VideoRate) changeBin() int {
	return min(5, max(0, int(math.Log2(r.change+0.3)+3)))
}

// learnt is the statistics' correction (log2) at quality q, between the rows'
// middles.
func (r *VideoRate) learnt(q float64) float64 {
	at := func(i int) float64 {
		c := r.stat[max(0, min(9, i))][r.changeBin()]
		return c[0] * c[1] / (c[1] + videoRateTrust)
	}
	p := q/10 - 0.5
	i := int(math.Floor(p))
	t := p - float64(i)
	return (1-t)*at(i) + t*at(i+1)
}

// NewSplitVideoRate and NewBlockVideoRate fit split and block video into rate
// bytes a second.
func NewSplitVideoRate(rate float64) *VideoRate {
	return &VideoRate{Rate: rate, curve: splitRateCurve, keyTimes: 6, refresh: 300, stat: splitRateStat}
}

func NewBlockVideoRate(rate float64) *VideoRate {
	return &VideoRate{Rate: rate, curve: blockRateCurve, keyTimes: 20, refresh: 100, stat: blockRateStat}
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
	// The highest quality all up to which fit.
	want := 0.0
	for q := 1.0; q <= 99 && r.size(q)*f*math.Exp2(r.learnt(q)) <= budget; q++ {
		want = q
	}
	r.q = min(want, r.q+videoRateRise)
	r.foreseen = r.size(r.q) * f * math.Exp2(r.learnt(r.q))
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
		e := max(-2, min(2, math.Log2(float64(n)/r.foreseen)))
		r.bias = max(-5, min(5, r.bias+videoRateLearn*e))
		c := &r.stat[min(9, int(r.q)/10)][r.changeBin()]
		c[0] += e * max(0.1, 1/(c[1]+2))
		c[1]++
	}
}

// Quality is the quality Next gave last.
func (r *VideoRate) Quality() int { return int(r.q) }
