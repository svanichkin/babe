package babe

// Binary range coding with adaptive byte trees. Carry propagation follows the
// public-domain LZMA SDK (Igor Pavlov), without LZMA's dictionary or match model:
// https://github.com/ip7z/7zip/blob/main/C/LzmaEnc.c

type rangeEncoder struct {
	low     uint64
	span    uint32
	cache   byte
	pending int
	out     []byte
}

func (e *rangeEncoder) shift() {
	low, carry := uint32(e.low), byte(e.low>>32)
	e.low = uint64(low << 8)
	if low < 0xff000000 || carry != 0 {
		e.out = append(e.out, e.cache+carry)
		for e.pending > 0 {
			e.out = append(e.out, 0xff+carry)
			e.pending--
		}
		e.cache = byte(low >> 24)
	} else {
		e.pending++
	}
}

// finishShort ends the stream short: of the final interval the value with
// the most zero low bytes, flushed; then without its first byte (always 0:
// the value lies in the first interval) and its trailing zeros. A reader
// starts as if after a 0 and takes the bytes past the end as 0
// (tileDecoder).
func (e *rangeEncoder) finishShort() []byte {
	end := e.low + uint64(e.span)
	for k := 4; k >= 0; k-- {
		mask := uint64(1)<<(8*k) - 1
		if v := (e.low + mask) &^ mask; v < end {
			e.low = v
			break
		}
	}
	for i := 0; i < 5; i++ {
		e.shift()
	}
	out := e.out
	if len(out) > 0 {
		out = out[1:]
	}
	for len(out) > 0 && out[len(out)-1] == 0 {
		out = out[:len(out)-1]
	}
	return out
}

func (e *rangeEncoder) bit(p *uint16, bit uint32) {
	bound := (e.span >> 11) * uint32(*p)
	if bit == 0 {
		e.span = bound
		*p += (2048 - *p) >> 5
	} else {
		e.low += uint64(bound)
		e.span -= bound
		*p -= *p >> 5
	}
	if e.span < 1<<24 {
		e.span <<= 8
		e.shift()
	}
}
