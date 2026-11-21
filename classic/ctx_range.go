package classic

import (
	"encoding/binary"
	"fmt"
	"io"
	"math"
)

// Value streams (the first and second values, as deltas) coded a byte at a
// time with one static model per context (methodCtxRange): the magnitude
// class of the delta before (deltaCtx: 0, under 4, under 16, more) picks
// one of four models, each sent as the byte range coder's (a bitmap or a
// sparse list of symbols and their frequencies). One symbol per value, as
// the byte range coder, where the context-coded deltas (methodCtxDelta)
// take six to ten binary decisions: about as small, as fast as the plain
// stream. The packer takes it for a stream when its estimate is smaller.
//
// The stream: a byte with bit c set for each context c in use, the model
// of each (its kind, 2 bitmap or 3 sparse, then as in a byte range block),
// then the coded bytes (a leading zero, the range coder's output, two zero
// guard bytes).
const methodCtxRange = 23

// ctxRangeMin is the shortest stream worth four models.
const ctxRangeMin = 4096

// ctxRangeClass is the context each delta leaves for the next (deltaCtx of
// its magnitude), times 256: an index of a context's 256 entries.
var ctxRangeClass = func() (t [256]uint16) {
	for b := range t {
		v := int(int8(b))
		t[b] = uint16(deltaCtx(max(v, -v)) << 8)
	}
	return t
}()

// ctxRangeCounts counts each context's symbols.
func ctxRangeCounts(src []byte) *[4][256]uint32 {
	var c [4][256]uint32
	ctx := uint16(0)
	for _, b := range src {
		c[ctx>>8&3][b]++
		ctx = ctxRangeClass[b]
	}
	return &c
}

// ctxRangePlan counts src once and estimates its size by contexts
// (encodeCtxRange) and in one model (about encodeByteRangeInto's); all is
// the counts of the one model.
func ctxRangePlan(src []byte) (counts *[4][256]uint32, all *[256]uint32, ctx, flat float64) {
	counts, all = ctxRangeCounts(src), new([256]uint32)
	for c := range counts {
		for i, k := range counts[c] {
			all[i] += k
		}
	}
	return counts, all, estimateCtxCounts(counts), estimateModelCounts(all, len(src)) + 6
}

// rangeCost is the bits of a symbol of frequency f (of byteRangeTotal).
var rangeCost = func() (t [byteRangeTotal]float32) {
	for f := 1; f < byteRangeTotal; f++ {
		t[f] = float32(byteRangeBits - math.Log2(float64(f)))
	}
	return t
}()

// estimateModelCounts is about the size of the n symbols of counts in one
// byte range model, the model included.
func estimateModelCounts(counts *[256]uint32, n int) float64 {
	if n == 0 {
		return 0
	}
	model, used := ctxRangeModel(counts, n)
	total := 2 + float64(used)
	if used >= 32 {
		total = 33
	}
	bits := 0.0
	for i, f := range model.freq {
		if f == 0 {
			continue
		}
		total++
		if f >= 128 {
			total++
		}
		bits += float64(counts[i]) * float64(rangeCost[f&(byteRangeTotal-1)])
	}
	return total + bits/8
}

// ctxRangeModel is the model of counts (n symbols): the byte range coder's,
// with a second symbol of frequency 1 when there is one (a frequency of the
// whole total does not fit an interval entry).
func ctxRangeModel(counts *[256]uint32, n int) (byteRangeModel, int) {
	var c [256]uint32
	c = *counts
	used, last := 0, 0
	for i, k := range c {
		if k != 0 {
			used++
			last = i
		}
	}
	if used == 1 {
		c[(last+1)&255] = 1
		used, n = 2, n+1
	}
	remaining := uint32(byteRangeTotal - used)
	var model byteRangeModel
	var count, allocated, cum uint32
	for i, k := range c {
		if k == 0 {
			continue
		}
		count += k
		// In 64 bits: a stream of over 2^20 values (screens at q90-100)
		// overflowed 32, its model invalid and the file unreadable.
		next := uint32(uint64(count) * uint64(remaining) / uint64(n))
		freq := next - allocated + 1
		model.freq[i], model.cum[i] = uint16(freq), uint16(cum)
		cum += freq
		allocated = next
	}
	return model, used
}

// appendByteRangeModel writes model (used symbols) as a byte range block's,
// its kind first.
func appendByteRangeModel(dst []byte, model *byteRangeModel, used int) []byte {
	if used >= 32 {
		var bitmap [32]byte
		for i, freq := range model.freq {
			if freq != 0 {
				bitmap[i/8] |= 1 << uint(i%8)
			}
		}
		dst = append(dst, 2)
		dst = append(dst, bitmap[:]...)
	} else {
		dst = append(dst, 3, byte(used))
		for i, freq := range model.freq {
			if freq != 0 {
				dst = append(dst, byte(i))
			}
		}
	}
	left := used
	for _, freq := range model.freq {
		if freq == 0 {
			continue
		}
		left--
		if left == 0 {
			break // the last frequency is implied by the total
		}
		dst = binary.AppendUvarint(dst, uint64(freq))
	}
	return dst
}

// estimateCtxCounts is about the size encodeCtxRange gives a stream of
// these counts.
func estimateCtxCounts(counts *[4][256]uint32) float64 {
	total := 1.0 + 7
	for c := range counts {
		n := 0
		for _, k := range counts[c] {
			n += int(k)
		}
		total += estimateModelCounts(&counts[c], n)
	}
	return total
}

// encodeCtxRange codes src (methodCtxRange, its counts by ctxRangeCounts)
// into dst.
func encodeCtxRange(dst, src []byte, counts *[4][256]uint32) []byte {
	var intervals [4 * 256]uint32
	dst = append(dst[:0], 0)
	for c := range counts {
		n := 0
		for _, k := range counts[c] {
			n += int(k)
		}
		if n == 0 {
			continue
		}
		dst[0] |= 1 << c
		model, used := ctxRangeModel(&counts[c], n)
		dst = appendByteRangeModel(dst, &model, used)
		for i := range 256 {
			intervals[c<<8|i] = uint32(model.cum[i])<<16 | uint32(model.freq[i])
		}
	}
	span, low := ^uint32(0), uint64(0)
	cache, pending := byte(0), 0
	ctx := uint16(0)
	for _, v := range src {
		entry := intervals[int(ctx)|int(v)]
		ctx = ctxRangeClass[v]
		unit := span >> byteRangeBits
		low += uint64((entry >> 16) * unit)
		span = (entry & 65535) * unit
		for span < 1<<24 {
			span <<= 8
			lo, carry := uint32(low), byte(low>>32)
			low = uint64(lo << 8)
			if lo < 0xff000000 || carry != 0 {
				dst = append(dst, cache+carry)
				for pending > 0 {
					dst = append(dst, 0xff+carry)
					pending--
				}
				cache = byte(lo >> 24)
			} else {
				pending++
			}
		}
	}
	e := rangeEncoder{low: low, cache: cache, pending: pending, out: dst}
	for i := 0; i < 5; i++ {
		e.shift()
	}
	return append(e.out, 0, 0)
}

// decodeCtxRangeInto decodes a methodCtxRange stream into out.
func decodeCtxRangeInto(out, src []byte) error {
	if len(src) < 1 || src[0] == 0 || src[0] > 15 {
		return fmt.Errorf("invalid context range header")
	}
	inUse := src[0]
	src = src[1:]
	// One lookup yields symbol, frequency and cumulative frequency, as in
	// decodeByteRangeBlock; a context's table only when it is in use.
	var tables [4][]uint32 // by context
	for c := range tables {
		if inUse&(1<<c) == 0 {
			continue
		}
		if len(src) < 1 || src[0] != 2 && src[0] != 3 {
			return fmt.Errorf("invalid context range model")
		}
		var model byteRangeModel
		var err error
		if src, err = readByteRangeModel(src[1:], src[0], &model); err != nil {
			return err
		}
		t := make([]uint32, byteRangeTotal)
		for symbol, freq := range model.freq {
			cum := uint32(model.cum[symbol])
			f := uint32(freq)
			entry := uint32(symbol) | (f << 8) | (cum << 20)
			for slot := cum; slot < cum+f; slot++ {
				t[slot] = entry
			}
		}
		tables[c] = t
	}
	if len(src) < 7 || src[0] != 0 || src[len(src)-1] != 0 || src[len(src)-2] != 0 {
		return fmt.Errorf("invalid context range stream")
	}
	span := ^uint32(0)
	code := binary.BigEndian.Uint32(src[1:5])
	pos := 5
	ctx := uint16(0)
	for i := range out {
		t := tables[ctx>>8]
		if t == nil {
			return fmt.Errorf("context range model missing")
		}
		unit := span >> byteRangeBits
		slot := code / unit
		if slot >= byteRangeTotal {
			return fmt.Errorf("invalid range interval")
		}
		entry := t[slot]
		v := byte(entry)
		out[i] = v
		ctx = ctxRangeClass[v]
		code -= (entry >> 20) * unit
		span = ((entry >> 8) & (byteRangeTotal - 1)) * unit
		for span < 1<<24 {
			if pos >= len(src) {
				return io.ErrUnexpectedEOF
			}
			span <<= 8
			code = code<<8 | uint32(src[pos])
			pos++
		}
	}
	if pos != len(src)-2 || code != 0 {
		return fmt.Errorf("invalid context range termination")
	}
	return nil
}
