package classic

import (
	"encoding/binary"
	"fmt"
)

// Passes over a raw classic payload (predicted values, glyph tiles): each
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
		return h, nil, fmt.Errorf("classic: payload flag %d set: %v", flag, has)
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
				return h, nil, fmt.Errorf("classic: truncated stream")
			}
			chans[c].st[s] = raw[r.pos : r.pos+n]
			r.pos += n
		}
	}
	if r.pos != len(raw) {
		return h, nil, fmt.Errorf("classic: trailing payload")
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

// walkBlocks visits a channel's blocks in the stream's order, as the
// decoder lays them out from the size and type streams: their corner, side
// and whether two-tone.
func walkBlocks(h *payloadHeader, sizeB, typeB []byte, visit func(x, y, bs int, pat bool) error) error {
	sizeR, typeR := newBitReader(sizeB), newBitReader(typeB)
	one := func(x, y, bs int) error {
		pat, err := typeR.readBit()
		if err != nil {
			return err
		}
		return visit(x, y, bs, pat)
	}
	useMacro := h.macro > h.small
	for my := 0; my < h.fullH; my += h.macro {
		for mx := 0; mx < h.fullW; mx += h.macro {
			big, err := sizeR.readBit()
			if err != nil {
				return err
			}
			if useMacro && big {
				if err := one(mx, my, h.macro); err != nil {
					return err
				}
				continue
			}
			for by := 0; by < h.macro; by += h.small {
				for bx := 0; bx < h.macro; bx += h.small {
					if err := one(mx+bx, my+by, h.small); err != nil {
						return err
					}
				}
			}
		}
	}
	for my := 0; my < h.fullH; my += h.small {
		for mx := h.fullW; mx < h.w4; mx += h.small {
			if err := one(mx, my, h.small); err != nil {
				return err
			}
		}
	}
	for my := h.fullH; my < h.h4; my += h.small {
		for mx := 0; mx < h.w4; mx += h.small {
			if err := one(mx, my, h.small); err != nil {
				return err
			}
		}
	}
	return nil
}
