//go:build js && wasm

// Copied from BabeCam (textnet.go): the receiver's messages and the calls' settings.

package main

import "time"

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

// The calls' own settings.
const (
	netReorderWait   = 80 * time.Millisecond
	netAckWindow     = 10 * time.Second
	netAckHold       = time.Second // acknowledgements this recent: the peer is after a loss
	netKeyframeRetry = 300 * time.Millisecond
	netKeyRequestGap = 250 * time.Millisecond
)

// ackEveryFrame: after a loss every frame goes against the newest frame
// acknowledged.
var ackEveryFrame = true
