//go:build js && wasm

// Copied from BabeCam (its simulated network), the strings in English.

package main

import (
	"fmt"
	"time"
)

// rateReportEvery is how often the receiver reports what arrived.
const rateReportEvery = 100 * time.Millisecond

// rateCtl is the sender's rate (kbit/s) and budget.
type rateCtl struct {
	rate     float64
	tokens   float64 // bytes
	last     time.Duration
	lastCut  time.Duration
	feedback time.Duration // how long a report takes to come back about a frame
	perCell  float64       // bits a second a cell costs on the picture as it is (change frames, as many as go)
	perCellN int           // seconds it was measured on
	secStart time.Duration // the second being measured: since, its bits, the cells times the time they cover
	secBits  float64
	secCellS float64
	cutFrom  float64       // the rate before the last cut
	capacity float64       // kbit/s that arrived when the link was last over (0: not known)
	capAt    time.Duration // when
	demand   float64       // kbit/s the whole picture would take at the full grid, as it is now (the sender's estimate)
	why      string        // why the last cut, for the window
	sentWin  []sentAt      // what went in the last rateSentKeep
	silentAt time.Duration // the newest silent report (an outage: the path may be another)
}

type sentAt struct {
	at    time.Duration
	bytes int
}

// rateReport is the receiver's report on the last rateReportEvery.
type rateReport struct {
	bytes    int
	window   time.Duration
	loss     float64
	queue    time.Duration // the standing queue on the way: the least a frame waited in the last rateStanding
	queueNow time.Duration // what the newest frame that came waited (-1: none)
	bytes300 int           // what arrived in the last three reports' windows
	loss1s   float64       // the loss of the last second (a window holds a few frames only)
	bytes1s  int           // what arrived in the last second
	newestAt time.Duration // when the newest frame that came was sent
	none     bool          // no frame came in the window
	silent   bool          // none for rateSilent
}

const (
	rateStart     = 600.0 // kbit/s
	rateMin       = 20.0
	rateMax       = 4000.0
	rateOverQueue = 60 * time.Millisecond  // a standing queue this long ...
	rateOverShare = 0.9                    // ... while less than this share of what went arrives: the link is over
	rateStanding  = 300 * time.Millisecond // a keyframe's burst drains within it
	rateCutLoss   = 0.15
	rateHoldQ     = 50 * time.Millisecond
	rateHoldLoss  = 0.05
	rateCut       = 0.85  // of what arrived
	rateUp        = 1.06  // a clean report, up to where the last cut came from
	rateUpSlow    = 1.03  // past it
	rateFloorCap  = 100.0 // the rate may go this far above an idle stream
	rateBurst     = 200 * time.Millisecond
	rateSilent    = 500 * time.Millisecond // no frame this long (one goes every textHeartbeat at least): the path is gone
	rateSentKeep  = 15 * time.Second
	rateSeries    = 5 * time.Second // cuts this close are one series
	rateCapNear   = 0.9             // near what the link took when it was over ...
	rateUpCap     = 1.005           // ... the rate rises this slowly (some 5% a second) ...
	rateCapHold   = 5 * time.Second // ... for this long after (then it probes again)
	rateCapPast   = 1.05            // as much more going through without a queue: it was no limit
)

func newRateCtl() rateCtl {
	return rateCtl{rate: rateStart, lastCut: -time.Hour, cutFrom: rateMax, silentAt: -time.Hour}
}

// rateAfterSilent: after an outage the path may be another, longer one
// whose delay is no queue: no cut by the delay for this long (loss still
// cuts), the receiver's delay floor started anew.
var rateAfterSilent = 3 * time.Second

// rateFloorSettle: after an outage the receiver takes no delay floor (no
// queue told) for this long.
var rateFloorSettle = time.Second

// report takes a report. The link is over when a standing queue (one a
// keyframe's burst does not make) comes with less arriving than went in the
// same second: then the rate drops to below what arrived, once a feedback
// round. A path that changed to a longer one makes a queue with all that
// went arriving, so no cut; shrinking back, more arrives than went. Loss
// of rateCutLoss or a silent path cuts too; a queue or lighter loss
// (random, not the link's) holds the rate; else it rises, fast up to where
// the last cut came from, slowly past it.
func (c *rateCtl) report(now time.Duration, r rateReport) {
	if r.none && !r.silent {
		return // nothing to tell
	}
	got := float64(r.bytes1s*8) / 1000 // kbit/s
	if r.silent {
		c.silentAt = now
	}
	afterSilent := now-c.silentAt < rateAfterSilent
	over := false
	if !r.none {
		c.feedback = now - r.newestAt
		went := c.sentBetween(r.newestAt-time.Second, r.newestAt)
		over = r.queue >= c.overQueue(now) && got < rateOverShare*went && !afterSilent
	}
	switch {
	case r.silent || over || r.loss1s >= rateCutLoss:
		gap := max(2*rateReportEvery, c.feedback)
		if !r.silent && !over {
			// The loss is a second's: one cut a second, none in the second
			// after a cut (its loss counted already: a queue that overflowed).
			gap = max(gap, time.Second)
		}
		if now-c.lastCut >= gap {
			if !r.silent && now-c.lastCut >= rateSeries {
				c.cutFrom = c.rate // where a series of cuts starts: what to come back to fast
			}
			c.lastCut = now
			switch {
			case r.silent:
				c.why = "silence"
			case over:
				c.why = fmt.Sprintf("queue %d ms, %.0f kbit/s arrived", r.queue.Milliseconds(), got)
			default:
				c.why = fmt.Sprintf("losses %.0f%%", 100*r.loss1s)
			}
			c.why = fmt.Sprintf("%.0f s: %s", now.Seconds(), c.why)
			switch {
			case r.silent:
				c.rate = max(rateMin, c.rate*rateCut)
			case over:
				// To below what arrived, but at most half what went at once: a
				// path that turned longer looks the same for a moment.
				c.rate = max(rateMin, min(c.rate, max(got*rateCut, min(c.rate, c.sending(now))/2, c.rate/2)))
				c.capacity, c.capAt = got, now
			default: // loss: frames of fewer fragments lose less, gently (as WebRTC's)
				c.rate = max(rateMin, c.rate*(1-r.loss1s/2))
			}
		}
	case !afterSilent && r.queue >= rateHoldQ && got < c.sentBetween(r.newestAt-time.Second, r.newestAt) || r.loss1s >= rateHoldLoss:
	default:
		up := rateUpSlow
		if c.rate < 0.9*c.cutFrom {
			up = rateUp
		}
		if rateCapAware && c.capacity > 0 && now-c.capAt < rateCapHold {
			switch {
			case c.sending(now) >= rateCapPast*c.capacity:
				c.capacity = 0 // more went through without a queue: it was no link's limit (a path changing)
			case c.rate*up >= rateCapNear*c.capacity && c.rate < c.capacity:
				up = rateUpCap // where the link was over a moment ago: no sawtooth
			}
		}
		// Not past twice what the stream uses, or half again what the
		// picture would take at the full grid: a still picture proves
		// nothing about the path, and when it moves again it must not pour
		// into a link that narrowed meanwhile; a grid made small by a
		// narrow path must still be let grow back.
		c.rate = min(rateMax, c.rate*up, max(rateFloorCap, 2*c.sending(now), 1.5*c.demand))
	}
}

// rateCapAware: the rise slows near what the link took when it was over
// (experimental switch).
var rateCapAware = true

// queueing takes a queue growing on the way now (the newest frame waited,
// less arriving than went: got kbit/s), before the standing queue shows
// it: the rate drops to below what arrives at once, not a round trip later.
func (c *rateCtl) queueing(now time.Duration, got float64, q time.Duration) {
	if now-c.lastCut < 2*rateReportEvery {
		return
	}
	if now-c.lastCut >= rateSeries {
		c.cutFrom = c.rate
	}
	c.lastCut = now
	// At most halved a cut: what arrived in a few hundred milliseconds is
	// lumpy at a low rate (a datagram arrives whole when its last fragment
	// does), and the next report cuts again if it was not enough.
	c.rate = max(rateMin, min(c.rate, max(got*rateCut, c.rate/2)))
	c.capacity, c.capAt = got, now
	c.why = fmt.Sprintf("%.0f s: the queue grows (%d ms), %.0f kbit/s arrive", now.Seconds(), q.Milliseconds(), got)
}

// overQueue is the standing queue that tells the link over: rateOverQueue,
// or twice a datagram's time on a link at the rate (at a low rate a
// datagram alone waits that long: no queue).
func (c *rateCtl) overQueue(now time.Duration) time.Duration {
	n, b := 0, 0
	for _, s := range c.sentWin {
		if now-s.at <= time.Second {
			n, b = n+1, b+s.bytes
		}
	}
	if n == 0 || c.rate <= 0 {
		return rateOverQueue
	}
	return max(rateOverQueue, time.Duration(2*float64(b)/float64(n)*8/(c.rate*1000)*float64(time.Second)))
}

// sentBetween is what went from a to b, kbit/s over that time.
func (c *rateCtl) sentBetween(a, b time.Duration) float64 {
	n := 0
	for _, s := range c.sentWin {
		if s.at > a && s.at <= b {
			n += s.bytes
		}
	}
	return float64(n*8) / 1000 / (b - a).Seconds()
}

// sending is what went in the last second, kbit/s.
func (c *rateCtl) sending(now time.Duration) float64 {
	b := 0
	for _, s := range c.sentWin {
		if now-s.at <= time.Second {
			b += s.bytes
		}
	}
	return float64(b*8) / 1000
}

// allow says whether a frame may go at now.
func (c *rateCtl) allow(now time.Duration) bool {
	c.tokens = min(c.tokens+c.rate*1000/8*(now-c.last).Seconds(), c.rate*1000/8*rateBurst.Seconds())
	c.last = now
	return c.tokens > 0
}

// spent takes bytes sent.
func (c *rateCtl) spent(now time.Duration, bytes int) {
	c.tokens -= float64(bytes)
	c.sentWin = append(c.sentWin, sentAt{now, bytes})
	for len(c.sentWin) > 0 && now-c.sentWin[0].at > rateSentKeep {
		c.sentWin = c.sentWin[1:]
	}
}

// measure takes a band's frame sent (not a keyframe): its bytes, its
// cells, and the time it covers (since the band's frame before: longer when
// the budget held it back or nothing changed).
func (c *rateCtl) measure(bytes, cells int, covered time.Duration) {
	c.secBits += float64(bytes * 8)
	c.secCellS += float64(cells) * covered.Seconds()
}

// tick ends a second of measuring what a cell costs a second: the bits that
// went over the cells times the time they covered. Frames held back by the
// budget cover more time, unchanged bands send rarely and little: neither
// skews it.
func (c *rateCtl) tick(now time.Duration) {
	if now-c.secStart < time.Second {
		return
	}
	if c.secCellS > 0 {
		v := c.secBits / c.secCellS
		if c.perCellN == 0 {
			c.perCell = v
		} else {
			c.perCell = 0.5*c.perCell + 0.5*v
		}
		c.perCellN++
	}
	c.secStart, c.secBits, c.secCellS = now, 0, 0
}

// owdFloor is the shortest trip of the last 10 s (a path that changed is
// its new self after that), in 1 s buckets.
type owdFloor struct {
	b [10]struct {
		ok  bool
		at  time.Duration // the bucket's second
		min time.Duration
	}
}

func (f *owdFloor) note(now, owd time.Duration) {
	sec := now - now%time.Second
	k := &f.b[int(now/time.Second)%len(f.b)]
	if !k.ok || k.at != sec {
		k.ok, k.at, k.min = true, sec, owd
	} else if owd < k.min {
		k.min = owd
	}
}

func (f *owdFloor) get(now time.Duration) time.Duration {
	m := time.Duration(-1)
	for _, k := range f.b {
		if k.ok && now-k.at < 10*time.Second && (m < 0 || k.min < m) {
			m = k.min
		}
	}
	return max(0, m)
}

// rateRx is the receiver's side of the rate: what arrived (the datagrams'
// numbers, sizes, trips), reported to the sender every rateReportEvery.
type rateRx struct {
	nextReport  time.Duration
	bytes       int
	expected    int
	got         int
	queue       time.Duration // the least a datagram waited on the way since the last report (-1: none came)
	queueNow    time.Duration // what the newest sent of them waited
	newestNow   time.Duration // its sending time (this window's)
	newest      time.Duration
	lastArrival time.Duration
	haveG       bool
	lastG       int
	floor       owdFloor
	floorFrom   time.Duration // the floor taken from then on (after an outage)
	lossWin     [10][3]int
	qWin        [3]time.Duration // rateStanding
	k           int
}

func newRateRx() rateRx { return rateRx{queue: -1} }

// arrived takes datagram g of size bytes, sent at sentAt, here at at.
func (r *rateRx) arrived(g, size int, sentAt, at time.Duration) {
	owd := at - sentAt
	if r.lastArrival > 0 && at-r.lastArrival >= rateSilent {
		// After an outage: maybe another path, its own floor, taken anew
		// once it settles (its delay may still be climbing for a moment).
		r.floor, r.floorFrom = owdFloor{}, at+rateFloorSettle
	}
	q := time.Duration(0)
	if at >= r.floorFrom {
		r.floor.note(at, owd)
		q = owd - r.floor.get(at)
	}
	if r.queue < 0 || q < r.queue {
		r.queue = q
	}
	if sentAt >= r.newestNow {
		r.queueNow, r.newestNow = q, sentAt
	}
	r.bytes += size
	r.newest = max(r.newest, sentAt)
	switch { // the loss: datagrams expected (as the numbers go) against those that came, over a second
	case !r.haveG:
		r.haveG, r.lastG = true, g
		r.expected++
	case g > r.lastG:
		r.expected += g - r.lastG
		r.lastG = g
	}
	r.got++
	r.lastArrival = at
}

// reports calls send with each report due by now (at when it is made).
func (r *rateRx) reports(now time.Duration, send func(at time.Duration, rep rateReport)) {
	for now >= r.nextReport {
		r.lossWin[r.k%len(r.lossWin)] = [3]int{r.expected, r.got, r.bytes}
		r.qWin[r.k%len(r.qWin)] = r.queue
		r.k++
		e1, g1, b1 := 0, 0, 0
		for _, w := range r.lossWin {
			e1, g1, b1 = e1+w[0], g1+w[1], b1+w[2]
		}
		standing := time.Duration(-1)
		for _, q := range r.qWin {
			if q >= 0 && (standing < 0 || q < standing) {
				standing = q
			}
		}
		loss1s := 0.0
		if e1 > 0 {
			loss1s = float64(max(0, e1-g1)) / float64(e1)
		}
		rep := rateReport{loss1s: loss1s, bytes1s: b1, queue: max(0, standing), queueNow: -1,
			bytes: r.bytes, window: rateReportEvery,
			newestAt: r.newest, none: r.queue < 0, silent: r.lastArrival > 0 && r.nextReport-r.lastArrival >= rateSilent}
		if r.queue >= 0 {
			rep.queueNow = r.queueNow
		}
		for j := 1; j <= 3; j++ {
			rep.bytes300 += r.lossWin[(r.k-j+len(r.lossWin))%len(r.lossWin)][2]
		}
		if r.nextReport > 0 {
			send(r.nextReport, rep)
		}
		r.bytes, r.expected, r.got, r.queue = 0, 0, 0, -1
		r.newestNow = 0
		r.nextReport += rateReportEvery
	}
}
