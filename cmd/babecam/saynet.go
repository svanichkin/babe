package main

import (
	"fmt"
	"image"
	"image/color"
	"math"
	"math/rand/v2"
	"sort"
	"time"

	say "github.com/svanichkin/Babe/third_party/saycodec"
)

// sayNet is Say's video through a simulated path (netPath), sent in bands of
// small packets, so that a loss never stops the picture: the grid the rate
// allows is cut into bands of bandChoice rows (the window's menu), each band
// a stream of its own (its own frames, references, recovery and
// acknowledgements): a lost packet breaks its band only, and only until the
// band recovers; meanwhile the band shows noise. The bands go while the
// rate's budget holds, the longest waiting first: short of rate, the picture
// changes a part at a time instead of stopping.
//
// Each band is sent as Say sends its video: frames with references; the
// receiver asks to recover from the newest frame it decoded when one is lost
// (a keyframe before any), and for sayAckWindow after a loss acknowledges
// every frame it decodes; the sender then codes every frame against the
// newest frame acknowledged (ackEveryFrame; else one every sayAckEvery
// frames), so a lost datagram is lost alone. The packets wait in the
// receiver up to sayReorderWait to go in their band's order.
//
// The rate (rateCtl) from the receiver's reports every rateReportEvery; the
// grid fills it, from what a cell costs a second on the picture as it is,
// down to a quarter of the pane's rows. A new grid starts its bands afresh
// (a small keyframe each); until a band of it comes, what was shown there
// stays.
type sayNet struct {
	path               *netPath
	paneCols, paneRows int
	w, h               int // the camera's frame

	// the sender
	hi             []*layerTx
	hiCols, hiRows int // the grid
	gen            int // the grid's number
	g              int // datagrams sent
	rc             rateCtl
	lastGrid       time.Duration
	next           int // the band the scan goes on from (sendOne, sendScan)
	bandRows       int // the grid's bands' height
	level          int // the ladder's step (sendLadder)
	sentNow        int // the codec's bytes sent this frame

	// on the way
	pkts []netDgram // by arrival
	msgs []netMsg   // the receiver's, by arrival

	// the receiver
	pending    []netPkt
	rr         rateRx
	hiRx       []*layerRx
	rxGen      int
	rxRows     int
	rxBandRows int
	img        *image.RGBA
	drawn      bool          // img holds a picture
	shownSrc   []byte        // the camera frame of the newest frame decoded
	shownAt    time.Duration // when it was captured
	noiseBands int           // bands showing noise
	lastShown  time.Duration // the picture last changed (a frame of a band decoded)

	// for the window
	sentPkts, lostPkts, keys, recovers int
}

// layerTx is a band at the sender.
type layerTx struct {
	enc           *say.Encoder
	cols, rows    int
	r0, r1        int // the grid's rows it covers
	seq           byte
	lastSent      time.Duration
	sinceAckRef   int
	acked         uint16
	haveAck       bool
	ackedAt       time.Duration // the newest acknowledgement came
	keyReq        bool
	lastForcedKey time.Duration
}

// layerRx is a band at the receiver.
type layerRx struct {
	dec         *say.Decoder
	haveSeq     bool
	lastSeq     byte
	tf          *say.TextFrame
	broken      bool          // a frame could not be decoded: waiting to recover
	at          time.Duration // when the frame shown was captured
	lastArrival time.Duration
	lastRequest time.Duration
	lastLoss    time.Duration
}

// netDgram is a datagram: a band's frame.
type netDgram struct {
	at, sentAt time.Duration
	g          int // its number
	size       int // on the way: the codec's bytes and the heads
	parts      []netPkt
}

// netPkt is a band's frame.
type netPkt struct {
	at, sentAt time.Duration
	layer      int // the band
	gen, rows  int // the grid
	bands      int
	bandRows   int
	seq        byte
	data       []byte
	src        []byte
}

// netMsg is a message on its way to the sender.
type netMsg struct {
	at         time.Duration
	kind       int
	layer, gen int
	id         uint16
	ids        []uint16 // splitNet's: the frames the receiver has, newest first
	rep        rateReport
}

const (
	msgKeyframe = iota
	msgRecover
	msgAck
	msgReport
)

// Say's own (network/udp/video.go).
const (
	sayReorderWait   = 80 * time.Millisecond
	sayAckWindow     = 10 * time.Second
	sayAckEvery      = 3
	sayAckHold       = time.Second // acknowledgements this recent: the peer is after a loss
	sayKeyframeRetry = 300 * time.Millisecond
	sayKeyRequestGap = 250 * time.Millisecond
	sayHoldBaseCells = 88 * 36
	sayHoldBaseLarge = 160 * 65
	sayPktHeader     = 8 // a packet's own: number, band, grid
	sayDgramHead     = 5 // a datagram's own (media header, video head, the frames in it)
	sayPartHead      = 7 // a band's frame in a datagram: band, grid, counter, length
)

// The bands and the grid (see sayNet).
const (
	sayBandHeartbeat = 500 * time.Millisecond // an unchanged band goes at least this often
	sayLayerSilence  = 2 * time.Second        // no packet of a band this long: whatever comes next is its next
	sayGridFill      = 0.85                   // of the rate the grid is chosen to fill
	sayGridDownGap   = time.Second            // between grids (each starts its bands afresh)
	sayGridUpGap     = 2 * time.Second
	sayGridUpMost    = 1.25
	sayGridDownAt    = 0.8 // a smaller grid only when the rate asks for this share of the rows or less
	sayGridUpAt      = 1.2 // a larger one at this share or more
	sayGridLeastPart = 4   // the least grid: the pane's rows over this
)

func newSayNet(sc *netScenario, cols, rows int) *sayNet {
	n := &sayNet{path: newNetPath(sc), paneCols: cols, paneRows: rows,
		lastGrid: -time.Hour, rr: newRateRx(), rc: newRateCtl()}
	n.setHi(0, rows)
	return n
}

func newLayerEncoder(hold int) *say.Encoder {
	e := say.NewEncoder(false, 0, 0, false)
	e.SetRefs(true)
	e.SetShapeHold(hold)
	return e
}

func newLayerRx() *layerRx {
	return &layerRx{dec: say.NewDecoder(), lastRequest: -time.Hour, lastLoss: -time.Hour}
}

// colsFor is the pane's aspect at rows.
func (n *sayNet) colsFor(rows int) int {
	return max(1, (n.paneCols*rows+n.paneRows/2)/n.paneRows)
}

// bandChoices are the band heights the window offers, in rows (0: one
// band, the whole grid); bandChoice is the one picked, set by the camera's
// loop before each frame.
var (
	bandChoices = []int{1, 2, 4, 8, 16, 32, 0}
	bandChoice  = 4 // 16 rows: the picture looks whole
	// ackEveryFrame: after a loss every frame goes against the newest frame
	// acknowledged (the window's switch), else every sayAckEvery-th.
	ackEveryFrame = true
	// sendMode is how the bands go (the window's menu): sendBudget all
	// that the rate's budget holds, the longest waiting first; sendOne one a
	// camera frame, in turn from the top down (the picture is refreshed like
	// a scan, its traffic a band's); sendScan in turn from the top down,
	// as many as the budget holds, one at least.
	// sendLadder: one band a camera frame, in turn from the top down, the
	// bands and the grid a level of sayLadder by the rate.
	sendMode = sendLadder
)

const (
	sendBudget = iota
	sendOne
	sendScan
	sendLadder
)

// ladderLevel is a step of the ladder: the grid's rows and its bands, one
// sent a camera frame (each band refreshed 30/bands times a second).
type ladderLevel struct{ rows, bands int }

// ladderLevels steps down from the whole picture every frame: 2, 4 ... 32
// bands, each band half as tall as before less a row, the grid as many rows
// as its bands hold (64 rows: 2x31, 4x15, 8x7, 16x3, 32x1), each step about
// half the traffic.
func ladderLevels(rows int) []ladderLevel {
	l := []ladderLevel{{rows, 1}}
	for b := 2; b <= 32; b *= 2 {
		h := max(1, rows/b-1)
		l = append(l, ladderLevel{b * h, b})
	}
	return l
}

// The ladder's steps (sendLadder): down when the rate was cut (a queue
// or loss: the path is over) and is under what goes; up when no cut for
// ladderUpGap and the rate allows twice what goes; not too often (each step
// starts its bands afresh). A still picture lowers the rate with what goes
// without any cut: that is no reason to step down.
const (
	ladderDownGap = 1500 * time.Millisecond
	ladderUpGap   = 2500 * time.Millisecond
	ladderDownAt  = 0.9
	ladderUpAt    = 1.8
)

// bandRanges cuts rows into bands of band rows (0: one band; a short last
// one joins the one before).
func bandRanges(rows, band int) [][2]int {
	if band <= 0 {
		band = rows
	}
	var b [][2]int
	for r0 := 0; r0 < rows; {
		r1 := min(rows, r0+band)
		if rows-r1 < band/2 {
			r1 = rows
		}
		b = append(b, [2]int{r0, r1})
		r0 = r1
	}
	return b
}

// setHi starts a grid of rows.
func (n *sayNet) setHi(now time.Duration, rows int) {
	n.gen++
	n.lastGrid = now
	n.hi = nil
	n.hiRows, n.hiCols = rows, n.colsFor(rows)
	hold := sayBaseHold(sayShapeHold, n.hiCols*rows)
	n.bandRows = bandChoices[bandChoice]
	if sendMode == sendLadder {
		l := ladderLevels(n.paneRows)[n.level]
		n.bandRows = rows / l.bands
	}
	for _, r := range bandRanges(rows, n.bandRows) {
		n.hi = append(n.hi, &layerTx{enc: newLayerEncoder(hold), cols: n.hiCols, rows: r[1] - r[0], r0: r[0], r1: r[1],
			lastSent: -time.Hour, lastForcedKey: -time.Hour})
	}
}

// frame takes a camera frame at now: sends the bands the budget allows,
// carries what is due, and returns the picture the receiver shows (nil:
// none yet), the codec's bytes sent and the luma of the camera frame of the
// newest frame it decoded.
func (n *sayNet) frame(f say.Frame, luma []byte) (*image.RGBA, int, []byte, error) {
	now := n.path.now()
	n.w, n.h = f.Width, f.Height
	n.sentNow = 0
	n.deliver(now)
	n.rc.tick(now)
	if sendMode == sendLadder {
		n.rc.demand = 0 // the ladder steps by what goes
		n.adaptLadder(now)
	} else {
		n.rc.demand = n.rc.perCell * float64(n.paneCols*n.paneRows) / 1000
		n.adaptGrid(now)
	}
	n.rc.allow(now)

	src := append([]byte(nil), luma...) // the camera frame, to measure what is shown
	var parts []netPkt
	code := func(b int) error {
		t := n.hi[b]
		y0, y1 := n.h*t.r0/n.hiRows, n.h*t.r1/n.hiRows
		band := say.Frame{Data: f.Data[3*f.Width*y0 : 3*f.Width*y1], Width: f.Width, Height: y1 - y0}
		p, err := n.codeBand(now, t, b, band, src)
		if p != nil {
			parts = append(parts, *p)
		}
		return err
	}
	switch sendMode {
	case sendBudget:
		// The longest waiting first, while the budget holds (an unchanged
		// band's heartbeat aside).
		order := make([]int, len(n.hi))
		for i := range order {
			order[i] = i
		}
		sort.SliceStable(order, func(i, j int) bool { return n.hi[order[i]].lastSent < n.hi[order[j]].lastSent })
		for _, b := range order {
			if n.rc.tokens <= 0 && now-n.hi[b].lastSent < sayBandHeartbeat {
				continue
			}
			if err := code(b); err != nil {
				return nil, 0, nil, err
			}
		}
	case sendLadder:
		// One band a camera frame, in turn from the top down (one with
		// nothing new costs nothing, its turn passes all the same).
		b := n.next % len(n.hi)
		if err := code(b); err != nil {
			return nil, 0, nil, err
		}
		n.next = (b + 1) % len(n.hi)
	default:
		// In turn from the top down, from where the last frame stopped: one
		// band that changed (sendOne), or as many as the budget holds, one
		// at least (sendScan). A band with nothing new costs nothing.
		for k := 0; k < len(n.hi); k++ {
			b := (n.next + k) % len(n.hi)
			if len(parts) > 0 && (sendMode == sendOne || n.rc.tokens <= 0) {
				break
			}
			if err := code(b); err != nil {
				return nil, 0, nil, err
			}
			n.next = (b + 1) % len(n.hi)
		}
	}
	n.sendParts(now, parts)
	n.receive(now)
	return n.compose(), n.sentNow, n.shownSrc, nil
}

// codeBand codes a band's frame (nil: nothing changed).
func (n *sayNet) codeBand(now time.Duration, t *layerTx, band int, f say.Frame, src []byte) (*netPkt, error) {
	if t.keyReq && now-t.lastForcedKey >= sayKeyRequestGap {
		t.lastForcedKey = now
		t.enc.ForceKeyframe()
	}
	t.keyReq = false
	switch {
	case ackEveryFrame:
		// After a loss (the peer acknowledges then), every frame against
		// the newest frame acknowledged: a lost datagram is lost alone,
		// the frames after it decode.
		if t.haveAck && now-t.ackedAt < sayAckHold {
			t.enc.CodeAgainst(t.acked)
		}
	case t.haveAck && t.sinceAckRef >= sayAckEvery:
		t.enc.CodeAgainst(t.acked)
		t.haveAck, t.sinceAckRef = false, 0
	}
	t.sinceAckRef++
	t.enc.SetSkipEmpty(now-t.lastSent < sayBandHeartbeat)
	b, err := t.enc.Encode(f, t.cols, t.rows)
	if err != nil || b == nil {
		return nil, err
	}
	key := len(b) > 4 && b[4] == 5 // a keyframe with references
	if !key {
		n.rc.measure(len(b), t.cols*t.rows, min(now-t.lastSent, time.Second))
	}
	t.lastSent = now
	p := &netPkt{sentAt: now, layer: band, gen: n.gen, rows: n.hiRows, bands: len(n.hi), bandRows: n.bandRows, seq: t.seq, data: b, src: src}
	t.seq++
	n.rc.spent(now, sayDgramHead+sayPartHead+len(b)) // the budget, as it is coded
	n.sentNow += len(b)
	if key {
		n.keys++
	}
	return p, nil
}

// sendParts puts the bands' frames on the way, each in its own datagram.
func (n *sayNet) sendParts(now time.Duration, parts []netPkt) {
	for _, p := range parts {
		d := netDgram{sentAt: now, g: n.g, size: sayDgramHead + sayPartHead + len(p.data), parts: []netPkt{p}}
		n.g++
		n.sentPkts++
		if at, ok := n.path.send(now, d.size); ok {
			d.at = at
			n.pkts = append(n.pkts, d)
			sort.Slice(n.pkts, func(i, j int) bool { return n.pkts[i].at < n.pkts[j].at })
		} else {
			n.lostPkts++
		}
	}
}

// deliver hands the sender what reached it by now.
func (n *sayNet) deliver(now time.Duration) {
	sort.Slice(n.msgs, func(i, j int) bool { return n.msgs[i].at < n.msgs[j].at })
	for len(n.msgs) > 0 && n.msgs[0].at <= now {
		m := n.msgs[0]
		n.msgs = n.msgs[1:]
		if m.kind == msgReport {
			n.rc.report(now, m.rep)
			continue
		}
		if m.gen != n.gen || m.layer >= len(n.hi) {
			continue // a grid gone
		}
		t := n.hi[m.layer]
		switch m.kind {
		case msgKeyframe:
			t.keyReq = true
		case msgRecover:
			t.enc.RecoverFrom(m.id)
		case msgAck:
			t.acked, t.haveAck, t.ackedAt = m.id, true, now
		}
	}
}

// adaptLadder steps the ladder by the rate against what goes.
func (n *sayNet) adaptLadder(now time.Duration) {
	levels := ladderLevels(n.paneRows)
	sending := n.rc.sending(now)
	switch {
	case n.rc.lastCut > n.lastGrid && n.rc.rate < ladderDownAt*sending && n.level < len(levels)-1 && now-n.lastGrid >= ladderDownGap:
		n.level++
	case now-n.rc.lastCut >= ladderUpGap && n.rc.rate >= ladderUpAt*sending && n.level > 0 && now-n.lastGrid >= ladderUpGap:
		n.level--
	default:
		return
	}
	n.next = 0
	n.setHi(now, levels[n.level].rows)
}

// adaptGrid picks the grid for the rate.
func (n *sayNet) adaptGrid(now time.Duration) {
	if n.rc.perCellN < 1 || n.rc.perCell <= 0 {
		return // not known yet
	}
	aspect := float64(n.paneCols) / float64(n.paneRows)
	cells := max(0, sayGridFill*n.rc.rate*1000/n.rc.perCell)
	want := min(n.paneRows, int(math.Sqrt(cells/aspect)))
	want = max(want, min(n.paneRows, max(4, n.paneRows/sayGridLeastPart)))
	switch {
	case float64(want) <= sayGridDownAt*float64(n.hiRows) && now-n.lastGrid >= sayGridDownGap:
		n.setHi(now, want)
	case want > n.hiRows && (float64(want) >= sayGridUpAt*float64(n.hiRows) || want == n.paneRows) && now-n.lastGrid >= sayGridUpGap:
		n.setHi(now, min(want, max(n.hiRows+1, int(float64(n.hiRows)*sayGridUpMost))))
	}
}

// receive takes the packets that arrived by now, and reports to the sender
// every rateReportEvery.
func (n *sayNet) receive(now time.Duration) {
	for len(n.pkts) > 0 && n.pkts[0].at <= now {
		d := n.pkts[0]
		n.pkts = n.pkts[1:]
		n.rr.arrived(d.g, d.size, d.sentAt, d.at)
		for _, p := range d.parts {
			p.at = d.at
			n.pending = append(n.pending, p)
		}
		n.drain(d.at)
	}
	n.drain(now)
	n.rr.reports(now, func(at time.Duration, r rateReport) { n.tell(at, netMsg{kind: msgReport, rep: r}) })
}

// drain takes the packets: each band's in order of its own numbers (the
// bands do not wait for each other), a missing one waited for up to
// sayReorderWait.
func (n *sayNet) drain(now time.Duration) {
	for moved := true; moved; {
		moved = false
		for k := 0; k < len(n.pending); k++ {
			p := n.pending[k]
			rx := n.rxOf(p)
			if rx != nil && rx.haveSeq && p.seq != rx.lastSeq+1 && p.seq-rx.lastSeq <= 128 && now-p.at < sayReorderWait {
				continue // wait a little for the one before
			}
			n.pending = append(n.pending[:k], n.pending[k+1:]...)
			n.process(p, max(now, p.at))
			moved = true
			break
		}
	}
}

// rxOf is the band a packet is for at the receiver (nil: none yet).
func (n *sayNet) rxOf(p netPkt) *layerRx {
	if p.gen == n.rxGen && p.layer < len(n.hiRx) {
		return n.hiRx[p.layer]
	}
	return nil
}

func (n *sayNet) process(p netPkt, now time.Duration) {
	// A newer grid: its bands start afresh.
	if p.gen > n.rxGen {
		n.rxGen, n.rxRows, n.rxBandRows = p.gen, p.rows, p.bandRows
		n.hiRx = make([]*layerRx, p.bands)
		for i := range n.hiRx {
			n.hiRx[i] = newLayerRx()
		}
	}
	if p.gen == n.rxGen && p.layer < len(n.hiRx) {
		n.take(n.hiRx[p.layer], p.layer, p.gen, p.seq, p.data, p.sentAt, p.src, now)
	}
}

// take decodes a band's frame, as Say's receiver.
func (n *sayNet) take(rx *layerRx, band, gen int, seq byte, data []byte, sentAt time.Duration, src []byte, now time.Duration) {
	if rx.haveSeq && now-rx.lastArrival >= sayLayerSilence {
		rx.haveSeq = false // frames may have been lost unnoticed: this is the next
	}
	rx.lastArrival = now
	if rx.haveSeq {
		switch gap := seq - rx.lastSeq; {
		case gap == 0 || gap > 128:
			return // a duplicate or older than the last: its turn has passed
		case gap != 1:
			rx.lastLoss = now
		}
	}
	rx.haveSeq, rx.lastSeq = true, seq
	tf, err := rx.dec.Decode(data)
	if err != nil {
		rx.broken = true
		rx.lastLoss = now
		if now-rx.lastRequest >= sayKeyframeRetry {
			rx.lastRequest = now
			if id, ok := rx.dec.LastGood(); ok {
				n.recovers++
				n.tell(now, netMsg{kind: msgRecover, layer: band, gen: gen, id: id})
			} else {
				n.tell(now, netMsg{kind: msgKeyframe, layer: band, gen: gen})
			}
		}
		return
	}
	rx.broken = false
	rx.tf, rx.at = tf, sentAt
	if sentAt >= n.shownAt {
		n.shownSrc, n.shownAt = src, sentAt
	}
	n.lastShown = now
	if now-rx.lastLoss < sayAckWindow {
		if id, ok := rx.dec.LastGood(); ok {
			n.tell(now, netMsg{kind: msgAck, layer: band, gen: gen, id: id})
		}
	}
}

// tell sends the sender a message from the receiver at now.
func (n *sayNet) tell(now time.Duration, m netMsg) {
	if at, ok := n.path.back(now); ok {
		m.at = at
		n.msgs = append(n.msgs, m)
	}
}

// compose draws what the receiver shows: each band as decoded; a band that
// hung (a frame of it could not be decoded: one was lost) shows noise until
// a frame of it decodes again; a band of a new grid not here yet keeps what
// was shown there (noise before anything was).
func (n *sayNet) compose() *image.RGBA {
	if n.shownSrc == nil || n.w <= 0 || n.h <= 0 || n.rxRows == 0 {
		return nil // nothing decoded yet
	}
	if n.img == nil || n.img.Rect.Dx() != n.w || n.img.Rect.Dy() != n.h {
		n.img = image.NewRGBA(image.Rect(0, 0, n.w, n.h))
		n.drawn = false
	}
	n.noiseBands = 0
	for i, r := range bandRanges(n.rxRows, n.rxBandRows) {
		if i >= len(n.hiRx) {
			continue
		}
		y0, y1 := n.h*r[0]/n.rxRows, n.h*r[1]/n.rxRows
		switch rx := n.hiRx[i]; {
		case rx.broken:
			drawNoiseInto(n.img, y0, y1)
			n.noiseBands++
		case rx.tf != nil:
			drawCellsInto(n.img, rx.tf, y0, y1)
		case n.drawn:
			// A new grid's band not here yet: what was shown stays.
		default:
			drawNoiseInto(n.img, y0, y1)
		}
	}
	n.drawn = true
	return n.img
}

// status is the path and the call as the window shows them.
func (n *sayNet) status() string {
	now := n.path.now()
	whole := 0
	for _, rx := range n.hiRx {
		if rx.tf != nil && !rx.broken {
			whole++
		}
	}
	why := ""
	if n.rc.why != "" {
		why = " (снижение в " + n.rc.why + ")"
	}
	ladder := ""
	if sendMode == sendLadder {
		ladder = fmt.Sprintf(" · ступень %d: %d полос по %.1f к/с", n.level, len(n.hi), 30/float64(max(1, len(n.hi))))
	}
	return fmt.Sprintf("%s · пакетов %d, потеряно %d, ключевых %d, восстановлений %d · цель %.0f кбит/с%s · сетка %d×%d: целых полос %d из %d, в шуме %d%s",
		pathLine(n.path, now, n.shownSrc != nil, now-n.shownAt), n.sentPkts, n.lostPkts, n.keys, n.recovers,
		n.rc.rate, why, n.hiCols, n.hiRows, whole, len(n.hiRx), n.noiseBands, ladder)
}

// sayBaseHold is the cell hold on a clean path for a frame of the given
// size (Say's): hold up to 88x36 cells, twice it from 160x65.
func sayBaseHold(hold, cells int) int {
	switch {
	case cells <= sayHoldBaseCells:
		return hold
	case cells >= sayHoldBaseLarge:
		return 2 * hold
	}
	return hold + hold*(cells-sayHoldBaseCells)/(sayHoldBaseLarge-sayHoldBaseCells)
}

// The no-signal noise (Say's ui/term.go): cells of random glyphs among the
// first 16, nearly black and nearly white.
var noiseYCbCr = [2][3]byte{{30, 128, 128}, {235, 128, 128}}

// drawNoiseInto fills rows y0 to y1 of out with the noise, in 4x8 cells.
func drawNoiseInto(out *image.RGBA, y0, y1 int) {
	cps := say.GlyphCodepoints()
	set := min(16, len(cps))
	var rgb [2][3]byte
	for k, c := range noiseYCbCr {
		rgb[k][0], rgb[k][1], rgb[k][2] = color.YCbCrToRGB(c[0], c[1], c[2])
	}
	w := out.Rect.Dx()
	for cy := y0; cy < y1; cy += 8 {
		for cx := 0; cx < w; cx += 4 {
			v := rand.Uint32()
			pat, _ := say.GlyphPattern(cps[int(v>>8)%set])
			fg, bg := rgb[v&1], rgb[v>>1&1]
			for py := 0; py < 8 && cy+py < y1; py++ {
				for px := 0; px < 4 && cx+px < w; px++ {
					c := bg
					if pat&(1<<(31-(py*4+px))) != 0 {
						c = fg
					}
					o := (cy+py)*out.Stride + 4*(cx+px)
					out.Pix[o], out.Pix[o+1], out.Pix[o+2], out.Pix[o+3] = c[0], c[1], c[2], 255
				}
			}
		}
	}
}
