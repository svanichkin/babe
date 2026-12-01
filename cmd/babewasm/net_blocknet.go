//go:build js && wasm

// Copied from BabeCam (its simulated network), the strings in English.

package main

import (
	"errors"
	"fmt"
	"image"
	"math"
	"sort"
	"time"

	"github.com/svanichkin/Babe/pkg/babe"
)

// blockNet is Babe block's video (babe.BlockVideoEncoder) through
// a simulated path: a frame a datagram, in order. The block video has no
// references to recover from: a frame lost leaves the receiver's picture
// behind the sender's, so it shows the last picture it decoded (frozen)
// and asks for a keyframe (again every blockNetAsk while none comes);
// the sender codes the next frame as one. No rate control: the window's
// quality as it is.
type blockNet struct {
	path *netPath

	// the sender
	enc      *babe.BlockVideoEncoder
	seq      int
	lastKey  time.Duration
	sentNow  int
	pkts     []blockDgram // on the way, by arrival
	requests []blockReq
	acks     []blockAck
	sent     map[int][]byte
	// The newest frame the receiver acknowledged (the coder's number) and
	// when; the last loss it told: for netAckWindow after it every frame
	// is a resync against the newest acknowledged (a loss in it breaks
	// nothing).
	acked     uint32
	ackedAt   time.Duration
	lossAt    time.Duration
	resyncs   int
	ackFrames int
	// The rate, as split's (splitNet): the receiver's reports, the
	// ladder's quality steered to the bytes a frame it allows, a frame the
	// budget has no room for not sent.
	rc         rateCtl
	rr         rateRx
	msgs       []netMsg // the receiver's reports, by arrival
	q          float64
	interval   float64
	lastFrame  time.Duration
	perFrame   float64
	queue      time.Duration
	got, went  float64
	prevQNow   time.Duration
	lastReport time.Duration
	silentAt   time.Duration
	skipped    int

	// the receiver
	dec         *babe.BlockVideoDecoder
	next        int  // the sequence number expected
	broken      bool // a frame lost: frozen until a keyframe
	paletteLost bool // the palette out of step: ask it started again
	askedAt     time.Duration
	img         *image.RGBA
	shownSrc    []byte
	shownAt     time.Duration
	pending     []blockDgram  // arrived, waiting for one before
	rtt         time.Duration // the newest acknowledgement's
	sentAt      map[int]time.Duration
	keyNo       uint32 // the last keyframe's number
	good        uint32 // the newest frame decoded (the coder's number; 0: none)
	sentPkts    int
	lostPkts    int
	keys        int
	asks        int
	frozen      int
	delivered   int
}

type blockDgram struct {
	at, sentAt time.Duration
	seq        int
	frame      uint32 // the coder's number (the text's frames carry theirs)
	data       []byte
	src        []byte
}

// blockReq is a receiver's request for a keyframe, with the palette
// started again when it lost step (babe.ErrPaletteSync).
type blockReq struct {
	at    time.Duration
	reset bool
	since uint32 // the newest frame the receiver holds (0: none: a keyframe)
}

type blockAck struct {
	at    time.Duration
	seq   int
	frame uint32
}

// blockNetAsk is how often a frozen receiver asks for a keyframe (a
// resync) again.
const blockNetAsk = 300 * time.Millisecond

// blockResync: a frozen receiver asks a resync from the newest frame it
// holds, not a keyframe, and after a loss every frame is a resync against
// the newest acknowledged (babe.BlockVideoEncoder.Resync; experiment).
var blockResync = true

// blockAckWindow: after a loss every frame is a resync for this long.
var blockAckWindow = 10 * time.Second

// blockResyncEvery: in that window every this-th frame is a resync (the
// others plain: a loss of one freezes the picture till the next resync).
var blockResyncEvery = 2

func newBlockNet(sc *netScenario) *blockNet {
	n := &blockNet{path: newNetPath(sc), enc: babe.NewBlockVideoEncoder(cellsEncoder()),
		dec: babe.NewBlockVideoDecoder(babe.NewDecoder()), lastKey: -time.Hour, askedAt: -time.Hour,
		lossAt: -time.Hour, ackedAt: -time.Hour, rc: newRateCtl(), rr: newRateRx(), q: -1, silentAt: -time.Hour}
	n.enc.UseAcknowledgedPalette()
	n.dec.UseAcknowledgedPalette()
	n.enc.Chat = true // the chat mode below q60 (pkg/babe/block_chat.go)
	n.sent = make(map[int][]byte)
	n.sentAt = make(map[int]time.Duration)
	return n
}

// frame sends a camera frame at the video's quality q and returns what the
// receiver shows (nil: nothing yet), the codec's bytes sent and the luma
// of the camera frame shown.
func (n *blockNet) frame(frame *image.YCbCr, qmax int) (*image.RGBA, int, []byte, error) {
	now := n.path.now()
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
	case !blockRate:
		n.q = float64(qmax)
	case n.q < 0:
		n.q = min(float64(qmax), splitQStart) // the first keyframe small, as split's
	case n.q > float64(qmax):
		n.q = float64(qmax)
	}
	n.reports(now)
	for len(n.acks) > 0 && n.acks[0].at <= now {
		ack := n.acks[0]
		n.acks = n.acks[1:]
		if frame, ok := n.sent[ack.seq]; ok {
			if err := n.enc.AcknowledgePaletteFrame(frame); err != nil {
				return nil, 0, nil, err
			}
			delete(n.sent, ack.seq)
		}
		if t, ok := n.sentAt[ack.seq]; ok {
			n.rtt = now - t
			delete(n.sentAt, ack.seq)
		}
		if ack.frame > n.acked {
			n.acked = ack.frame
		}
		n.ackedAt = now
	}
	// The receiver's requests that have arrived: a keyframe next.
	for len(n.requests) > 0 && n.requests[0].at <= now {
		r := n.requests[0]
		n.requests = n.requests[1:]
		n.lossAt = now
		// A keyframe on the way is not sent again before it could be told of.
		keyed := now-n.lastKey <= max(blockNetAsk/2, n.rtt+blockNetAsk)
		switch {
		case r.reset:
			if !keyed {
				n.enc.ResetPalette()
				n.enc.ForceKeyframe()
			}
		case r.since > 0 && blockResync && r.since >= n.keyNo:
			n.enc.Resync(r.since) // from what the receiver holds: no keyframe
			n.resyncs++
		case !keyed:
			n.enc.ForceKeyframe()
		}
	}
	// After a loss, and in an outage (what goes in it may be lost), each
	// frame against the newest acknowledged, not before a keyframe is.
	outage := n.lastReport > 0 && now-n.lastReport >= splitSilent
	if blockResync && (now-n.lossAt < blockAckWindow && now-n.ackedAt < max(netAckHold, 2*n.rtt) || outage) && n.acked > 0 && n.acked >= n.keyNo {
		if n.ackFrames++; n.ackFrames%blockResyncEvery == 0 {
			n.enc.Resync(n.acked) // after a loss: frames against the newest acknowledged
		}
	}
	if blockRate && n.perFrame > 0 && n.interval > 0 {
		n.rc.demand = n.perFrame * math.Exp2((float64(qmax)-n.q)/splitQPerTwice) * 8 / 1000 / n.interval
	}
	if blockRate {
		allowed := n.rc.allow(now)
		if n.queued() && n.rc.sending(now) >= n.rate() {
			allowed = false // a queue: let it drain
		}
		if !allowed {
			n.skipped++
			n.receive(now)
			return n.img, 0, n.shownSrc, nil
		}
	}
	b, err := n.enc.EncodeLadder(frame, int(math.Round(n.q)))
	if err != nil {
		return nil, 0, nil, err
	}
	if b != nil {
		if babe.BlockVideoKeyframe(b) {
			n.lastKey, n.keyNo = now, n.enc.FrameNumber()
			n.keys++
		} else if blockRate {
			n.steer(len(b), qmax)
		}
		n.rc.spent(now, splitDgramHead+len(b))
		n.sentPkts++
		n.sentNow = len(b)
		src := append([]byte(nil), frame.Y...)
		if at, ok := n.path.send(now, len(b)); ok {
			announcement, err := babe.PaletteFrameAcknowledgement(b)
			if err != nil {
				return nil, 0, nil, err
			}
			if len(announcement) > 0 {
				n.sent[n.seq] = announcement
			}
			n.pkts = append(n.pkts, blockDgram{at: at, sentAt: now, seq: n.seq, frame: n.enc.FrameNumber(), data: append([]byte(nil), b...), src: src})
			sort.Slice(n.pkts, func(i, j int) bool { return n.pkts[i].at < n.pkts[j].at })
		} else {
			n.lostPkts++
		}
		n.sentAt[n.seq] = now
		n.seq++
		delete(n.sent, n.seq-513)
		delete(n.sentAt, n.seq-513)
	}
	n.receive(now)
	return n.img, n.sentNow, n.shownSrc, nil
}

// receive takes the datagrams that have arrived, in order (one missing waited
// for up to netReorderWait); a gap (a frame
// lost, or out of order) freezes the picture until a keyframe.
func (n *blockNet) receive(now time.Duration) {
	for len(n.pkts) > 0 && n.pkts[0].at <= now {
		d := n.pkts[0]
		n.pkts = n.pkts[1:]
		n.delivered++
		n.rr.arrived(d.seq, splitDgramHead+len(d.data), d.sentAt, d.at)
		n.pending = append(n.pending, d)
	}
	sort.Slice(n.pending, func(i, j int) bool { return n.pending[i].seq < n.pending[j].seq })
	for len(n.pending) > 0 {
		d := n.pending[0]
		if d.seq > n.next && now-d.at < netReorderWait {
			break // wait a little for the one before
		}
		n.pending = n.pending[1:]
		if d.seq < n.next {
			continue
		}
		key := babe.BlockVideoKeyframe(d.data)
		// A resync from a frame the receiver holds (or an earlier one)
		// makes the picture whatever came between.
		since, isResync := babe.BlockVideoResyncSince(d.data)
		fits := key || isResync && n.good > 0 && since <= n.good
		if d.seq != n.next && !fits {
			n.broken = true
		}
		if d.seq >= n.next {
			n.next = d.seq + 1
		}
		if n.broken && !fits {
			n.frozen++
			continue
		}
		if err := n.dec.Decode(d.data); err != nil {
			n.broken = true
			n.frozen++
			n.paletteLost = n.paletteLost || errors.Is(err, babe.ErrPaletteSync)
			continue
		}
		n.good = d.frame
		if at, ok := n.path.back(now); ok {
			n.acks = append(n.acks, blockAck{at: at, seq: d.seq, frame: d.frame})
			sort.Slice(n.acks, func(i, j int) bool { return n.acks[i].at < n.acks[j].at })
		}
		n.broken = false
		p := n.dec.Picture()
		if n.img == nil || n.img.Rect != p.Rect {
			n.img = image.NewRGBA(p.Rect)
		}
		copy(n.img.Pix, p.Pix)
		n.shownSrc, n.shownAt = d.src, d.sentAt
	}
	n.rr.reports(now, func(at time.Duration, r rateReport) {
		if at2, ok := n.path.back(at); ok {
			n.msgs = append(n.msgs, netMsg{at: at2, kind: msgReport, rep: r})
		}
	})
	if n.broken && now-n.askedAt >= blockNetAsk {
		n.askedAt = now
		n.asks++
		if at, ok := n.path.back(now); ok {
			n.requests = append(n.requests, blockReq{at, n.paletteLost, n.good})
			n.paletteLost = false
		}
	}
}

// blockRate: block video's rate as split's (experiment; else the window's
// quality as it is).
var blockRate = true

// reports takes the receiver's rate reports that reached the sender by
// now (as splitNet.deliver's).
func (n *blockNet) reports(now time.Duration) {
	sort.Slice(n.msgs, func(i, j int) bool { return n.msgs[i].at < n.msgs[j].at })
	for len(n.msgs) > 0 && n.msgs[0].at <= now {
		m := n.msgs[0]
		n.msgs = n.msgs[1:]
		n.rc.report(now, m.rep)
		if n.lastReport > 0 && now-n.lastReport >= splitSilent {
			n.silentAt = now
		}
		n.lastReport = now
		if m.rep.loss1s > 0 {
			n.lossAt = now // the resyncs hide the losses: no request tells of them
		}
		if !m.rep.none && splitFast && m.rep.queueNow >= splitQueueFast && m.rep.queueNow > n.prevQNow && now-n.silentAt >= splitAfterSilent {
			gotNow := float64(m.rep.bytes300*8) / 1000 / splitFastWin.Seconds()
			if gotNow < rateOverShare*n.rc.sentBetween(m.rep.newestAt-splitFastWin, m.rep.newestAt) {
				n.rc.queueing(now, gotNow, m.rep.queueNow)
			}
		}
		if !m.rep.none {
			n.prevQNow = m.rep.queueNow
			n.queue, n.got = m.rep.queue, float64(m.rep.bytes1s*8)/1000
			n.went = n.rc.sentBetween(m.rep.newestAt-time.Second, m.rep.newestAt)
		}
	}
}

// steer, rate and queued as splitNet's.
func (n *blockNet) steer(b, qmax int) {
	if n.perFrame == 0 {
		n.perFrame = float64(b)
	} else {
		n.perFrame = 0.8*n.perFrame + 0.2*float64(b)
	}
	if n.interval <= 0 {
		return
	}
	target := splitFill * n.rate() * 1000 / 8 * n.interval
	step := 0.5 * splitQPerTwice * math.Log2(target/max(1, float64(b)))
	if step < 0 {
		step *= 2
	}
	n.q = min(float64(qmax), max(0, n.q+min(1, max(-15, step))))
}

func (n *blockNet) rate() float64 {
	if n.queued() {
		return min(n.rc.rate, splitDrain*n.got)
	}
	return n.rc.rate
}

func (n *blockNet) queued() bool {
	afterSilent := n.path.now()-n.rc.silentAt < rateAfterSilent
	return splitDrainOn && !afterSilent && n.queue >= splitQueueHigh && n.got > 0 && n.got < rateOverShare*n.went
}

// status is the path and the call as the window shows them.
func (n *blockNet) status() string {
	now := n.path.now()
	return fmt.Sprintf("%s · packets %d, lost %d, left by the budget %d, keyframes %d, asked %d (resyncs %d), frames frozen %d · aim %.0f kbit/s · quality %.0f",
		pathLine(n.path, now, n.shownSrc != nil, now-n.shownAt), n.sentPkts, n.lostPkts, n.skipped, n.keys, n.asks, n.resyncs, n.frozen, n.rc.rate, n.q)
}
