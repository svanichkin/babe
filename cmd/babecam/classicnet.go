package main

import (
	"fmt"
	"image"
	"sort"
	"time"

	"github.com/svanichkin/Babe/classic"
)

// classicNet is Babe classic's video (classic.ClassicVideoEncoder) through
// a simulated path: a frame a datagram, in order. The classic video has no
// references to recover from: a frame lost leaves the receiver's picture
// behind the sender's, so it shows the last picture it decoded (frozen)
// and asks for a keyframe (again every classicNetAsk while none comes);
// the sender codes the next frame as one. No rate control: the window's
// quality as it is.
type classicNet struct {
	path *netPath

	// the sender
	enc      *classic.ClassicVideoEncoder
	seq      int
	lastKey  time.Duration
	sentNow  int
	pkts     []classicDgram // on the way, by arrival
	requests []time.Duration

	// the receiver
	dec       *classic.ClassicVideoDecoder
	next      int  // the sequence number expected
	broken    bool // a frame lost: frozen until a keyframe
	askedAt   time.Duration
	img       *image.RGBA
	shownSrc  []byte
	shownAt   time.Duration
	sentPkts  int
	lostPkts  int
	keys      int
	asks      int
	frozen    int
	delivered int
}

type classicDgram struct {
	at, sentAt time.Duration
	seq        int
	data       []byte
	src        []byte
}

// classicNetAsk is how often a frozen receiver asks for a keyframe again.
const classicNetAsk = 300 * time.Millisecond

func newClassicNet(sc *netScenario) *classicNet {
	return &classicNet{path: newNetPath(sc), enc: classic.NewClassicVideoEncoder(classic.NewEncoder()),
		dec: classic.NewClassicVideoDecoder(classic.NewDecoder()), lastKey: -time.Hour, askedAt: -time.Hour}
}

// frame sends a camera frame at the video's quality q and returns what the
// receiver shows (nil: nothing yet), the codec's bytes sent and the luma
// of the camera frame shown.
func (n *classicNet) frame(frame *image.YCbCr, q int) (*image.RGBA, int, []byte, error) {
	now := n.path.now()
	n.sentNow = 0
	// The receiver's requests that have arrived: a keyframe next.
	for len(n.requests) > 0 && n.requests[0] <= now {
		n.requests = n.requests[1:]
		if now-n.lastKey > classicNetAsk/2 {
			n.enc.ForceKeyframe()
		}
	}
	b, err := n.enc.EncodeLadder(frame, q)
	if err != nil {
		return nil, 0, nil, err
	}
	if b != nil {
		if len(b) > 0 && b[0] == 'k' {
			n.lastKey = now
			n.keys++
		}
		n.sentPkts++
		n.sentNow = len(b)
		src := append([]byte(nil), frame.Y...)
		if at, ok := n.path.send(now, len(b)); ok {
			n.pkts = append(n.pkts, classicDgram{at: at, sentAt: now, seq: n.seq, data: append([]byte(nil), b...), src: src})
			sort.Slice(n.pkts, func(i, j int) bool { return n.pkts[i].at < n.pkts[j].at })
		} else {
			n.lostPkts++
		}
		n.seq++
	}
	n.receive(now)
	return n.img, n.sentNow, n.shownSrc, nil
}

// receive takes the datagrams that have arrived, in order; a gap (a frame
// lost, or out of order) freezes the picture until a keyframe.
func (n *classicNet) receive(now time.Duration) {
	for len(n.pkts) > 0 && n.pkts[0].at <= now {
		d := n.pkts[0]
		n.pkts = n.pkts[1:]
		n.delivered++
		key := len(d.data) > 0 && d.data[0] == 'k'
		if d.seq != n.next && !key {
			n.broken = true
		}
		if d.seq >= n.next {
			n.next = d.seq + 1
		}
		if n.broken && !key {
			n.frozen++
			continue
		}
		if err := n.dec.Decode(d.data); err != nil {
			n.broken = true
			n.frozen++
			continue
		}
		n.broken = false
		p := n.dec.Picture()
		if n.img == nil || n.img.Rect != p.Rect {
			n.img = image.NewRGBA(p.Rect)
		}
		copy(n.img.Pix, p.Pix)
		n.shownSrc, n.shownAt = d.src, d.sentAt
	}
	if n.broken && now-n.askedAt >= classicNetAsk {
		n.askedAt = now
		n.asks++
		if at, ok := n.path.back(now); ok {
			n.requests = append(n.requests, at)
		}
	}
}

// status is the path and the call as the window shows them.
func (n *classicNet) status() string {
	now := n.path.now()
	return fmt.Sprintf("%s · пакетов %d, потеряно %d, ключевых %d, запросов ключевого %d, застывших кадров %d",
		pathLine(n.path, now, n.shownSrc != nil, now-n.shownAt), n.sentPkts, n.lostPkts, n.keys, n.asks, n.frozen)
}
