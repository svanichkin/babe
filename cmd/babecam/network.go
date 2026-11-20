package main

import (
	"fmt"
	"image"
	"math"
	"math/rand"
	"time"
)

// A simulated path between two Say peers (the window's network menu): one
// way it carries the video datagrams through a link of limited rate and its
// queue, loses packets in bursts and delays them by half the round trip plus
// up to netJitter more (so they may arrive out of order); the other way it
// carries the receiver's messages, delayed the same, without a queue. Each
// scenario says how the path goes over time, repeating.
type netScenario struct {
	label string
	at    func(t time.Duration) pathState // nil: no network, frames go straight
}

// pathState is the path at a moment.
type pathState struct {
	ping  time.Duration // round trip, without the jitter and the queue
	rate  float64       // the link's rate in kbit/s (0: unlimited)
	loss  float64       // packet loss rate
	burst float64       // mean length of a loss burst in packets
	down  bool          // nothing gets through
	what  string        // what goes on, for the window
}

const (
	netJitter = 50 * time.Millisecond // up to this much more one way
	netQueue  = time.Second           // the link's queue drops a packet that would wait longer
	netFrag   = 1400                  // IP fragment size: a datagram is lost when one of its fragments is
	netHeader = 28                    // IP and UDP headers
)

// switchPing is the round trip t after the path switched to another: up to
// 6 s within a second, then back down to about 200 ms over some 15 s.
func switchPing(t time.Duration) time.Duration {
	const base, peak = 200 * time.Millisecond, 6000 * time.Millisecond
	if t < time.Second {
		return base + time.Duration(float64(peak-base)*t.Seconds())
	}
	return base + time.Duration(float64(peak-base)*math.Exp(-(t-time.Second).Seconds()/4))
}

var netScenarios = []netScenario{
	{label: "Сеть: нет, кадры напрямую"},
	{label: "Сеть: потери 3% пачками", at: func(t time.Duration) pathState {
		return pathState{ping: 100 * time.Millisecond, loss: 0.03, burst: 3, what: "потери 3% пачками"}
	}},
	{label: "Сеть: сужение канала (30 с по кругу)", at: func(t time.Duration) pathState {
		if t%(30*time.Second) >= 20*time.Second {
			return pathState{ping: 100 * time.Millisecond, rate: 150, what: "канал сузился до 150 кбит/с"}
		}
		return pathState{ping: 100 * time.Millisecond, rate: 1000, what: "канал 1000 кбит/с"}
	}},
	{label: "Сеть: смена пути, пинг до 6 с (40 с по кругу)", at: func(t time.Duration) pathState {
		switch t %= 40 * time.Second; {
		case t < 20*time.Second:
			return pathState{ping: 200 * time.Millisecond, what: "путь стоит"}
		case t < 21*time.Second:
			return pathState{ping: 200 * time.Millisecond, down: true, what: "обрыв: путь меняется"}
		default:
			return pathState{ping: switchPing(t - 21*time.Second), what: "новый путь"}
		}
	}},
	{label: "Сеть: всё вместе (60 с по кругу)", at: func(t time.Duration) pathState {
		s := pathState{ping: 150 * time.Millisecond, rate: 1000, loss: 0.01, burst: 2, what: "потери 1%"}
		switch t %= 60 * time.Second; {
		case t >= 15*time.Second && t < 27*time.Second:
			s.rate, s.what = 150, "канал сузился до 150 кбит/с, потери 1%"
		case t >= 30*time.Second && t < 31*time.Second:
			s.down, s.what = true, "обрыв: путь меняется"
		case t >= 31*time.Second && t < 45*time.Second:
			s.ping, s.what = switchPing(t-31*time.Second), "новый путь, потери 1%"
		case t >= 45*time.Second && t < 55*time.Second:
			s.loss, s.burst, s.what = 0.05, 3, "потери 5% пачками"
		}
		return s
	}},
	{label: "Сеть: всё сразу, тяжело (30 с по кругу)", at: func(t time.Duration) pathState {
		s := pathState{ping: 200 * time.Millisecond, rate: 300, loss: 0.03, burst: 3, what: "300 кбит/с, потери 3% пачками"}
		t %= 30 * time.Second
		if t >= 5*time.Second && t < 12*time.Second {
			s.rate, s.what = 100, "100 кбит/с, потери 3% пачками"
		}
		switch {
		case t >= 15*time.Second && t < 16*time.Second:
			s.down, s.what = true, "обрыв: путь меняется"
		case t >= 16*time.Second:
			s.ping, s.what = switchPing(t-16*time.Second), "новый путь, "+s.what
		}
		return s
	}},
}

// netPath is a scenario running: times count from its start, by its clock
// (the wall clock's; a measurement may run it on its own time instead, so
// that a run repeats exactly and goes as fast as the coding).
type netPath struct {
	sc       *netScenario
	clock    func() time.Duration
	rng      *rand.Rand
	bad      bool          // the loss model's bad state (Gilbert)
	linkFree time.Duration // when the link has sent what it holds
}

func newNetPath(sc *netScenario) *netPath {
	start := time.Now()
	return &netPath{sc: sc, rng: rand.New(rand.NewSource(1)), clock: func() time.Duration { return time.Since(start) }}
}

// now is the time since the path started.
func (p *netPath) now() time.Duration { return p.clock() }

func (p *netPath) state(t time.Duration) pathState { return p.sc.at(t) }

// oneWay is a packet's trip one way, without the queue.
func (p *netPath) oneWay(s pathState) time.Duration {
	return s.ping/2 + time.Duration(p.rng.Int63n(int64(netJitter)))
}

// lose says whether the next packet is lost: the bad state loses every
// packet, its mean stay burst packets, the long-run loss rate s.loss.
func (p *netPath) lose(s pathState) bool {
	if s.loss <= 0 {
		p.bad = false
		return false
	}
	toGood := 1 / max(1, s.burst)
	toBad := s.loss * toGood / (1 - s.loss)
	if p.bad {
		p.bad = p.rng.Float64() >= toGood
	} else {
		p.bad = p.rng.Float64() < toBad
	}
	return p.bad
}

// send puts a datagram of n bytes on the way at t: when it arrives, or
// false when a fragment is lost (or dropped by the queue).
func (p *netPath) send(t time.Duration, n int) (time.Duration, bool) {
	s := p.state(t)
	size := n + netHeader
	ok := !s.down
	var arrive time.Duration
	for off := 0; off < size; off += netFrag {
		part := min(netFrag, size-off)
		depart := t
		if s.rate > 0 {
			start := max(t, p.linkFree)
			if start-t > netQueue {
				ok = false // the queue is full
				continue
			}
			depart = start + time.Duration(float64(part*8)/s.rate*float64(time.Millisecond))
			p.linkFree = depart
		}
		if p.lose(s) {
			ok = false
		}
		arrive = max(arrive, depart+p.oneWay(s))
	}
	return arrive, ok
}

// back is when a message the receiver sends at t reaches the sender (the
// way back has no queue), false when it is lost.
func (p *netPath) back(t time.Duration) (time.Duration, bool) {
	s := p.state(t)
	if s.down || p.lose(s) {
		return 0, false
	}
	return t + p.oneWay(s), true
}

// reliable is when a message the receiver sends at t over the control
// connection (TCP: never lost, held through an outage) reaches the sender.
func (p *netPath) reliable(t time.Duration) time.Duration {
	for k := 0; k < 300 && p.state(t).down; k++ {
		t += 100 * time.Millisecond
	}
	return t + p.oneWay(p.state(t))
}

// pathLine is the path at now and how far behind the camera the picture
// shown is (shown false: none yet), for the window.
func pathLine(p *netPath, now time.Duration, shown bool, behind time.Duration) string {
	s := p.state(now)
	link := "канал без предела"
	if s.rate > 0 {
		link = fmt.Sprintf("канал %.0f кбит/с", s.rate)
	}
	if s.down {
		link = "обрыв"
	}
	b := "—"
	if shown {
		b = fmt.Sprintf("%.2f с", behind.Seconds())
	}
	return fmt.Sprintf("%s: пинг %d мс ±%d, %s · картинка отстаёт на %s", s.what, s.ping.Milliseconds(), netJitter.Milliseconds(), link, b)
}

// picNet sends pictures (a codec's frames, each standing alone) through a
// simulated path, a datagram each: a lost one is not shown, the one before
// stays. The receiver shows the newest arrived (an older one arriving after
// it is passed over).
type picNet struct {
	path     *netPath
	sc       int
	frames   []picFrame // on the way, by arrival
	no       int        // frames sent
	shown    *image.RGBA
	shownSrc []byte
	shownNo  int
	shownAt  time.Duration
	sent     int
	lost     int
}

type picFrame struct {
	at, sentAt time.Duration
	no         int
	im         *image.RGBA
	src        []byte
}

func newPicNet(sc int) *picNet {
	return &picNet{path: newNetPath(&netScenarios[sc]), sc: sc, shownNo: -1}
}

// frame sends a coded picture of n bytes (im decoded, luma its camera
// frame's) and returns what the receiver shows (nil: nothing yet) and its
// camera frame's luma.
func (p *picNet) frame(im *image.RGBA, n int, luma []byte) (*image.RGBA, []byte) {
	now := p.path.now()
	if im != nil && n > 0 {
		p.sent++
		if at, ok := p.path.send(now, n); ok {
			c := image.NewRGBA(im.Rect)
			copy(c.Pix, im.Pix)
			p.frames = append(p.frames, picFrame{at: at, sentAt: now, no: p.no, im: c, src: append([]byte(nil), luma...)})
			for k := len(p.frames) - 1; k > 0 && p.frames[k].at < p.frames[k-1].at; k-- {
				p.frames[k], p.frames[k-1] = p.frames[k-1], p.frames[k]
			}
		} else {
			p.lost++
		}
		p.no++
	}
	for len(p.frames) > 0 && p.frames[0].at <= now {
		f := p.frames[0]
		p.frames = p.frames[1:]
		if f.no > p.shownNo {
			p.shown, p.shownSrc, p.shownNo, p.shownAt = f.im, f.src, f.no, f.sentAt
		}
	}
	return p.shown, p.shownSrc
}

func (p *picNet) status() string {
	now := p.path.now()
	return fmt.Sprintf("%s · кадров %d, потеряно %d (каждая картинка сама по себе: потерянная не показывается)",
		pathLine(p.path, now, p.shown != nil, now-p.shownAt), p.sent, p.lost)
}
