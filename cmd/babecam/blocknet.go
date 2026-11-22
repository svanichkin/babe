package main

import (
	"errors"
	"fmt"
	"image"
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

	// the receiver
	dec         *babe.BlockVideoDecoder
	next        int  // the sequence number expected
	broken      bool // a frame lost: frozen until a keyframe
	paletteLost bool // the palette out of step: ask it started again
	askedAt     time.Duration
	img         *image.RGBA
	shownSrc    []byte
	shownAt     time.Duration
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
	data       []byte
	src        []byte
}

// blockReq is a receiver's request for a keyframe, with the palette
// started again when it lost step (babe.ErrPaletteSync).
type blockReq struct {
	at    time.Duration
	reset bool
}

type blockAck struct {
	at  time.Duration
	seq int
}

// blockNetAsk is how often a frozen receiver asks for a keyframe again.
const blockNetAsk = 300 * time.Millisecond

func newBlockNet(sc *netScenario) *blockNet {
	n := &blockNet{path: newNetPath(sc), enc: babe.NewBlockVideoEncoder(countCells(babe.NewEncoder())),
		dec: babe.NewBlockVideoDecoder(babe.NewDecoder()), lastKey: -time.Hour, askedAt: -time.Hour}
	n.enc.UseAcknowledgedPalette()
	n.dec.UseAcknowledgedPalette()
	n.enc.Chat = true // the chat mode below q60 (pkg/babe/block_chat.go)
	n.sent = make(map[int][]byte)
	return n
}

// frame sends a camera frame at the video's quality q and returns what the
// receiver shows (nil: nothing yet), the codec's bytes sent and the luma
// of the camera frame shown.
func (n *blockNet) frame(frame *image.YCbCr, q int) (*image.RGBA, int, []byte, error) {
	now := n.path.now()
	n.sentNow = 0
	for len(n.acks) > 0 && n.acks[0].at <= now {
		ack := n.acks[0]
		n.acks = n.acks[1:]
		if frame, ok := n.sent[ack.seq]; ok {
			if err := n.enc.AcknowledgePaletteFrame(frame); err != nil {
				return nil, 0, nil, err
			}
			delete(n.sent, ack.seq)
		}
	}
	// The receiver's requests that have arrived: a keyframe next.
	for len(n.requests) > 0 && n.requests[0].at <= now {
		if n.requests[0].reset {
			n.enc.ResetPalette()
		}
		n.requests = n.requests[1:]
		if now-n.lastKey > blockNetAsk/2 {
			n.enc.ForceKeyframe()
		}
	}
	b, err := n.enc.EncodeLadder(frame, q)
	if err != nil {
		return nil, 0, nil, err
	}
	if b != nil {
		if babe.BlockVideoKeyframe(b) {
			n.lastKey = now
			n.keys++
		}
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
			n.pkts = append(n.pkts, blockDgram{at: at, sentAt: now, seq: n.seq, data: append([]byte(nil), b...), src: src})
			sort.Slice(n.pkts, func(i, j int) bool { return n.pkts[i].at < n.pkts[j].at })
		} else {
			n.lostPkts++
		}
		n.seq++
		delete(n.sent, n.seq-513)
	}
	n.receive(now)
	return n.img, n.sentNow, n.shownSrc, nil
}

// receive takes the datagrams that have arrived, in order; a gap (a frame
// lost, or out of order) freezes the picture until a keyframe.
func (n *blockNet) receive(now time.Duration) {
	for len(n.pkts) > 0 && n.pkts[0].at <= now {
		d := n.pkts[0]
		n.pkts = n.pkts[1:]
		n.delivered++
		if d.seq < n.next {
			continue
		}
		key := babe.BlockVideoKeyframe(d.data)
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
			n.paletteLost = n.paletteLost || errors.Is(err, babe.ErrPaletteSync)
			continue
		}
		if at, ok := n.path.back(now); ok {
			n.acks = append(n.acks, blockAck{at: at, seq: d.seq})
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
	if n.broken && now-n.askedAt >= blockNetAsk {
		n.askedAt = now
		n.asks++
		if at, ok := n.path.back(now); ok {
			n.requests = append(n.requests, blockReq{at, n.paletteLost})
			n.paletteLost = false
		}
	}
}

// status is the path and the call as the window shows them.
func (n *blockNet) status() string {
	now := n.path.now()
	return fmt.Sprintf("%s · пакетов %d, потеряно %d, ключевых %d, запросов ключевого %d, застывших кадров %d",
		pathLine(n.path, now, n.shownSrc != nil, now-n.shownAt), n.sentPkts, n.lostPkts, n.keys, n.asks, n.frozen)
}
