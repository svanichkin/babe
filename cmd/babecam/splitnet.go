package main

import (
	"fmt"
	"image"
	"math"
	"sort"
	"time"

	"github.com/svanichkin/Babe/pkg/babe"
)

// splitNet is Babe split's video (babe.SplitVideoEncoder) through a
// simulated path, as Say sends its video: a frame a datagram, with
// references. A frame lost breaks the frames after it (they copy it): the
// receiver shows noise until one decodes again, and asks to recover from
// the newest frame it has (a keyframe before any); for sayAckWindow after a
// loss it acknowledges every frame it decodes, and the sender codes every
// frame against the newest acknowledged (ackEveryFrame), so a lost frame is
// lost alone. Its reports name the frames it has too: when they stop for
// splitSilent (an outage, a path switching), the sender codes every frame
// against those, so that the frames after the outage decode without a
// round trip to ask. The datagrams wait in the receiver up to
// sayReorderWait to go in order.
//
// The rate (rateCtl) from the receiver's reports every rateReportEvery. The
// sender fits it: the quality goes down from the window's (each change
// frame steers it to the bytes a frame the rate allows), and a frame the
// budget has no room for is not sent (the picture's rate drops instead).
type splitNet struct {
	path *netPath
	w, h int

	// the sender
	enc           *babe.SplitVideoEncoder
	rc            rateCtl
	q             float64 // the quality the rate allows (up to the window's)
	interval      float64 // seconds between camera frames (mean)
	lastFrame     time.Duration
	perFrame      float64  // bytes of a change frame (mean), at q
	g             int      // datagrams sent
	acked         []uint16 // the receiver's newest frame and mark
	ackedAt       time.Duration
	recover       []uint16
	rxHas         []uint16 // the frames the receiver has, as its newest report says
	lastReport    time.Duration
	queue         time.Duration // the standing queue on the way, as the newest report says
	got           float64       // kbit/s that arrived in the second before it
	went          float64       // kbit/s sent in the second before its newest frame
	prevQNow      time.Duration // what the newest frame waited, by the report before
	silentAt      time.Duration // the reports stopped last (an outage)
	keyReq        bool
	lastForcedKey time.Duration
	sentNow       int

	// on the way
	pkts []splitDgram // by arrival
	msgs []netMsg     // the receiver's, by arrival

	// the receiver
	dec         *babe.SplitVideoDecoder
	pending     []splitDgram
	rr          rateRx
	haveSeq     bool
	lastSeq     int
	broken      bool // a frame could not be decoded: noise until one does
	lastRequest time.Duration
	lastLoss    time.Duration
	img         *image.RGBA
	shownSrc    []byte
	shownAt     time.Duration

	// for the window
	sentPkts, lostPkts, keys, recovers, skipped, brokenFrames int
}

type splitDgram struct {
	at, sentAt time.Duration
	g          int
	data       []byte
	src        []byte
}

const (
	splitDgramHead = 5                      // a datagram's own (media header, counter)
	splitFill      = 0.9                    // of the rate a frame is steered to
	splitQPerTwice = 13                     // quality points that about double a change frame
	splitQMin      = 10                     // the quality goes no lower: below it the frames' rate drops instead
	splitSilent    = 300 * time.Millisecond // no report this long: the path is out
)

// splitQStart is the quality a call starts at (at most the window's).
var splitQStart = 40.0

func newSplitNet(sc *netScenario) *splitNet {
	e, d := newSplitCoders()
	_, d2 := newSplitCoders()
	enc := babe.NewSplitVideoEncoder(e, d)
	enc.SkipUnchanged = true
	return &splitNet{path: newNetPath(sc), enc: enc,
		dec: babe.NewSplitVideoDecoder(d2), rc: newRateCtl(), q: -1, rr: newRateRx(),
		lastRequest: -time.Hour, lastLoss: -time.Hour, lastForcedKey: -time.Hour, silentAt: -time.Hour}
}

// frame sends a camera frame at the window's quality qmax and returns what
// the receiver shows (nil: nothing yet), the codec's bytes sent and the
// luma of the camera frame shown.
func (n *splitNet) frame(frame *image.YCbCr, qmax int) (*image.RGBA, int, []byte, error) {
	now := n.path.now()
	n.w, n.h = frame.Rect.Dx(), frame.Rect.Dy()
	n.sentNow = 0
	if n.lastFrame > 0 {
		dt := min(0.5, (now - n.lastFrame).Seconds())
		if n.interval == 0 {
			n.interval = dt
		} else {
			n.interval = 0.9*n.interval + 0.1*dt
		}
	}
	n.lastFrame = now
	switch {
	case n.q < 0:
		// The start: the first keyframe small (it goes before any rate is
		// known), the quality rising from there by the steering.
		n.q = min(float64(qmax), splitQStart)
	case n.q > float64(qmax):
		n.q = float64(qmax)
	}
	n.deliver(now)
	// What the picture would take at the window's quality: the rate may
	// rise to it while the stream uses less.
	if n.perFrame > 0 && n.interval > 0 {
		n.rc.demand = n.perFrame * math.Exp2((float64(qmax)-n.q)/splitQPerTwice) * 8 / 1000 / n.interval
	}
	allowed := n.rc.allow(now)
	if n.queued() && n.rc.sending(now) >= n.rate() {
		allowed = false // a queue: let it drain
	}
	if allowed {
		if err := n.send(now, frame, qmax); err != nil {
			return nil, 0, nil, err
		}
	} else {
		n.skipped++
	}
	n.receive(now)
	return n.compose(), n.sentNow, n.shownSrc, nil
}

// send codes a frame and puts it on the way.
func (n *splitNet) send(now time.Duration, frame *image.YCbCr, qmax int) error {
	if n.keyReq && now-n.lastForcedKey >= sayKeyRequestGap {
		n.lastForcedKey = now
		n.enc.ForceKeyframe()
	}
	n.keyReq = false
	switch {
	case ackEveryFrame && len(n.acked) > 0 && now-n.ackedAt < sayAckHold:
		n.enc.CodeAgainst(n.acked...) // after a loss: a lost frame is lost alone
	case len(n.rxHas) > 0 && now-n.lastReport >= splitSilent:
		n.enc.CodeAgainst(n.rxHas...) // an outage: what goes in it may be lost
	case len(n.recover) > 0:
		n.enc.RecoverFrom(n.recover...)
	}
	n.recover = nil
	b, _, _, _, err := n.enc.Encode(frame, int(math.Round(n.q)))
	if err != nil {
		return err
	}
	if len(b) == 0 {
		// An empty datagram keeps packet-loss detection alive.
	} else if n.enc.LastKey() {
		n.keys++
	} else {
		n.steer(len(b), qmax)
	}
	src := append([]byte(nil), frame.Y...)
	size := splitDgramHead + len(b)
	n.rc.spent(now, size)
	n.sentNow += len(b)
	n.sentPkts++
	d := splitDgram{sentAt: now, g: n.g, data: b, src: src}
	n.g++
	if at, ok := n.path.send(now, size); ok {
		d.at = at
		n.pkts = append(n.pkts, d)
		sort.Slice(n.pkts, func(i, j int) bool { return n.pkts[i].at < n.pkts[j].at })
	} else {
		n.lostPkts++
	}
	return nil
}

// steer moves the quality toward the bytes a frame the rate allows, from a
// change frame of b bytes: a frame twice too large takes about
// splitQPerTwice/2 points off, growing back slower.
func (n *splitNet) steer(b, qmax int) {
	if n.perFrame == 0 {
		n.perFrame = float64(b)
	} else {
		n.perFrame = 0.8*n.perFrame + 0.2*float64(b)
	}
	if n.interval <= 0 {
		return
	}
	target := splitFill * n.rate() * 1000 / 8 * n.interval
	if splitSteer >= 3 && n.rc.tokens < 0 {
		target = max(target/4, target+n.rc.tokens/10) // pay the debt back over some 10 frames
	}
	step := 0.5 * splitQPerTwice * math.Log2(target/max(1, float64(b)))
	lo, hi := -8.0, 2.0
	if splitSteer >= 1 {
		if step < 0 {
			step *= 2
		}
		lo, hi = -15, 1
	}
	n.q = min(float64(qmax), max(min(splitQMin, float64(qmax)), n.q+min(hi, max(lo, step))))
}

// splitSteer: experimental (0 as was; 1 down twice as fast; 2 and a cut of
// the rate cuts the quality as much; 3 and the budget's debt).
var splitSteer = 1

// rate is the kbit/s to send at: the rate's, but while a queue stands on
// the way (splitQueueHigh, with less arriving than went: a path that turned
// shorter after a longer one looks like a queue too, but more arrives) at
// most splitDrain of what arrived, so that it drains: the rate's own cuts
// come a round trip apart, and the round trip grows with the queue.
func (n *splitNet) rate() float64 {
	if n.queued() {
		return min(n.rc.rate, splitDrain*n.got)
	}
	return n.rc.rate
}

// queued says whether a queue stands on the way (see rate).
func (n *splitNet) queued() bool {
	afterSilent := n.path.now()-n.rc.silentAt < rateAfterSilent // a new path's delay is no queue
	return splitDrainOn && !afterSilent && n.queue >= splitQueueHigh && n.got > 0 && n.got < rateOverShare*n.went
}

var splitDrainOn = true

// splitFast: the rate cut as soon as the newest frame waited
// splitQueueFast (experimental switch).
var (
	splitFast      = true
	splitQueueFast = 100 * time.Millisecond
	splitFastWin   = 3 * rateReportEvery
	// After an outage a path may be another, longer: its delay is no queue.
	splitAfterSilent = 5 * time.Second
)

var (
	splitQueueHigh = 150 * time.Millisecond // a standing queue this long ...
	splitDrain     = 0.7                    // ... sends at most this share of what arrives
)

// deliver hands the sender what reached it by now.
func (n *splitNet) deliver(now time.Duration) {
	sort.Slice(n.msgs, func(i, j int) bool { return n.msgs[i].at < n.msgs[j].at })
	for len(n.msgs) > 0 && n.msgs[0].at <= now {
		m := n.msgs[0]
		n.msgs = n.msgs[1:]
		switch m.kind {
		case msgReport:
			before := n.rc.rate
			n.rc.report(now, m.rep)
			if splitSteer >= 2 && n.rc.rate < before {
				n.q = max(min(splitQMin, n.q), n.q-splitQPerTwice*math.Log2(before/n.rc.rate))
			}
			if n.lastReport > 0 && now-n.lastReport >= splitSilent {
				n.silentAt = now // an outage: the path may be another
			}
			n.lastReport = now
			if !m.rep.none && splitFast && m.rep.queueNow >= splitQueueFast && m.rep.queueNow > n.prevQNow && now-n.silentAt >= splitAfterSilent {
				// A queue growing now, less arriving than went over the
				// last splitFastWin: cut at once (see rateCtl.queueing).
				gotNow := float64(m.rep.bytes300*8) / 1000 / splitFastWin.Seconds()
				if gotNow < rateOverShare*n.rc.sentBetween(m.rep.newestAt-splitFastWin, m.rep.newestAt) {
					n.rc.queueing(now, gotNow, m.rep.queueNow)
				}
			}
			if !m.rep.none {
				n.prevQNow = m.rep.queueNow
			}
			if !m.rep.none {
				n.queue, n.got = m.rep.queue, float64(m.rep.bytes1s*8)/1000
				n.went = n.rc.sentBetween(m.rep.newestAt-time.Second, m.rep.newestAt)
			}
			if len(m.ids) > 0 {
				n.rxHas = m.ids
			}
		case msgKeyframe:
			n.keyReq = true
		case msgRecover:
			n.recover = m.ids
		case msgAck:
			n.acked, n.ackedAt = m.ids, now
		}
	}
}

// receive takes the datagrams that arrived by now, and reports to the
// sender every rateReportEvery.
func (n *splitNet) receive(now time.Duration) {
	for len(n.pkts) > 0 && n.pkts[0].at <= now {
		d := n.pkts[0]
		n.pkts = n.pkts[1:]
		n.rr.arrived(d.g, splitDgramHead+len(d.data), d.sentAt, d.at)
		n.pending = append(n.pending, d)
		n.drain(d.at)
	}
	n.drain(now)
	n.rr.reports(now, func(at time.Duration, r rateReport) { n.tell(at, netMsg{kind: msgReport, rep: r, ids: n.has()}) })
}

// drain decodes the datagrams in order of their numbers, a missing one
// waited for up to sayReorderWait.
func (n *splitNet) drain(now time.Duration) {
	sort.Slice(n.pending, func(i, j int) bool { return n.pending[i].g < n.pending[j].g })
	for len(n.pending) > 0 {
		d := n.pending[0]
		if n.haveSeq && d.g > n.lastSeq+1 && now-d.at < sayReorderWait {
			return // wait a little for the one before
		}
		n.pending = n.pending[1:]
		n.take(d, max(now, d.at))
	}
}

// take decodes a frame, as Say's receiver.
func (n *splitNet) take(d splitDgram, now time.Duration) {
	gap := false
	if n.haveSeq {
		switch {
		case d.g <= n.lastSeq:
			return // older than the last: its turn has passed
		case d.g != n.lastSeq+1:
			n.lastLoss = now
			gap = true
		}
	}
	n.haveSeq, n.lastSeq = true, d.g
	var err error
	if len(d.data) == 0 {
		if gap || n.broken || n.img == nil {
			err = babe.ErrVideoNoRef
		}
	} else {
		_, _, _, _, _, err = n.dec.Decode(d.data)
	}
	if err != nil { // its reference lost (babe.ErrVideoNoRef), or broken
		n.broken = true
		n.brokenFrames++
		n.lastLoss = now
		if now-n.lastRequest >= sayKeyframeRetry {
			n.lastRequest = now
			if ids := n.has(); len(ids) > 0 {
				n.recovers++
				n.tell(now, netMsg{kind: msgRecover, ids: ids})
			} else {
				n.tell(now, netMsg{kind: msgKeyframe})
			}
		}
		return
	}
	if len(d.data) == 0 {
		return
	}
	n.broken = false
	if im, err := n.dec.Picture(); err == nil {
		n.img = im
	}
	n.shownSrc, n.shownAt = d.src, d.sentAt
	if now-n.lastLoss < sayAckWindow {
		if ids := n.has(); len(ids) > 0 {
			n.tell(now, netMsg{kind: msgAck, ids: ids})
		}
	}
}

// has is the receiver's newest frame and newest mark (none: nothing yet).
func (n *splitNet) has() []uint16 {
	var ids []uint16
	if id, ok := n.dec.LastGood(); ok {
		ids = append(ids, id)
	}
	if id, ok := n.dec.LastMark(); ok && (len(ids) == 0 || id != ids[0]) {
		ids = append(ids, id)
	}
	return ids
}

// tell sends the sender a message from the receiver at now.
func (n *splitNet) tell(now time.Duration, m netMsg) {
	if at, ok := n.path.back(now); ok {
		m.at = at
		n.msgs = append(n.msgs, m)
	}
}

// compose is what the receiver shows: the newest frame decoded, noise
// while the frames do not decode.
func (n *splitNet) compose() *image.RGBA {
	if n.img == nil {
		return nil
	}
	if !n.broken {
		return n.img
	}
	out := image.NewRGBA(n.img.Rect)
	drawNoiseInto(out, 0, n.img.Rect.Dy())
	return out
}

// status is the path and the call as the window shows them.
func (n *splitNet) status() string {
	now := n.path.now()
	why := ""
	if n.rc.why != "" {
		why = " (снижение в " + n.rc.why + ")"
	}
	return fmt.Sprintf("%s · пакетов %d, потеряно %d, пропущено бюджетом %d, ключевых %d, восстановлений %d, не декодировано %d · цель %.0f кбит/с%s · качество %.0f",
		pathLine(n.path, now, n.shownSrc != nil, now-n.shownAt), n.sentPkts, n.lostPkts, n.skipped, n.keys, n.recovers,
		n.brokenFrames, n.rc.rate, why, n.q)
}
