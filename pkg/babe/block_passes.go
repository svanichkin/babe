package babe

import (
	"encoding/binary"
)

// Passes over a raw block payload (predicted values, glyph tiles): each
// rewrites some of the channels' streams and toggles its channel mask flag.

// payloadChannel is one channel's block count and five streams (sizes,
// types, patterns, first and second values).
type payloadChannel struct {
	blocks int
	st     [5][]byte
}

// splitPayload parses raw into its channels: the coder's own payload, or
// decompressPayloadExt's (checked, laid out whole).
func splitPayload(raw []byte) (payloadHeader, []payloadChannel) {
	h, _ := parsePayloadHeader(raw)
	chans := make([]payloadChannel, h.channels)
	r := payloadReader{data: raw, pos: payloadHeaderSize}
	for c := range chans {
		chans[c].blocks = r.u32()
		for s := range chans[c].st {
			chans[c].st[s] = r.take(r.u32())
		}
	}
	return h, chans
}

// joinPayload writes raw's header with flag toggled and the channels.
func joinPayload(raw []byte, flag byte, chans []payloadChannel) []byte {
	out := make([]byte, 0, len(raw))
	out = append(out, raw[:payloadHeaderSize]...)
	out[9] ^= flag
	for _, ch := range chans {
		out = binary.BigEndian.AppendUint32(out, uint32(ch.blocks))
		for _, b := range ch.st {
			out = binary.BigEndian.AppendUint32(out, uint32(len(b)))
			out = append(out, b...)
		}
	}
	return out
}
