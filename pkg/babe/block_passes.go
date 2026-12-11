package babe

import (
	"encoding/binary"
	"fmt"
)

// Passes over a raw block payload (predicted values, glyph tiles): each
// rewrites some of the channels' streams and toggles its channel mask flag.

// payloadChannel is one channel's block count and five streams (sizes,
// types, patterns, first and second values).
type payloadChannel struct {
	blocks int
	st     [5][]byte
}

// splitPayload parses raw into its channels, checking that flag is clear
// (forward) or set (back).
func splitPayload(raw []byte, flag byte, forward bool) (payloadHeader, []payloadChannel, error) {
	h, err := parsePayloadHeader(raw)
	if err != nil {
		return h, nil, err
	}
	if has := raw[9]&flag != 0; has == forward {
		return h, nil, fmt.Errorf("block: payload flag %d set: %v", flag, has)
	}
	chans := make([]payloadChannel, h.channels)
	r := payloadReader{data: raw, pos: payloadHeaderSize}
	for c := range chans {
		if chans[c].blocks, err = r.u32(); err != nil {
			return h, nil, err
		}
		for s := range chans[c].st {
			n, err := r.u32()
			if err != nil {
				return h, nil, err
			}
			if n < 0 || n > len(raw)-r.pos {
				return h, nil, fmt.Errorf("block: truncated stream")
			}
			chans[c].st[s] = raw[r.pos : r.pos+n]
			r.pos += n
		}
	}
	if r.pos != len(raw) {
		return h, nil, fmt.Errorf("block: trailing payload")
	}
	return h, chans, nil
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
