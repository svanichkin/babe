package classic

// Context-coded streams of the classic payload (Encoder.ClassicCtx,
// experimental): the bit streams (macroblock sizes, block types, masks)
// coded bit by bit with an adaptive model chosen by the stream's previous
// ctxBitsOrder bits (in a 4x4 mask the bit above is four bits back), and
// the value streams (first and second values, as deltas) by an adaptive
// zero flag, sign and magnitude in contexts of the previous magnitude.
// Each stream keeps the method that packs it smallest; the decoder only
// unpacks the streams differently.

const (
	methodCtxBits  = 20
	methodCtxDelta = 21
)

// ctxBitsOrder is the number of previous bits that choose a bit's model.
var ctxBitsOrder = 8

func encodeCtxBits(src []byte) []byte {
	if statsOn {
		return encodeCtxBitsModel(src)
	}
	// The coder's state in locals and each bit's step inline: the same
	// bytes as encodeCtxBitsModel.
	e := newCtxEncoder(make([]byte, 0, len(src)/2+16))
	k := ctxBitsOrder
	models := make([]bitModel, 1<<k)
	resetBitModels(models)
	mask := uint32(1)<<k - 1
	var h uint32
	low, rng := e.low, e.rng
	for _, b := range src {
		for i := 7; i >= 0; i-- {
			bit := uint32(b>>i) & 1
			m := &models[h]
			bound := (rng >> 16) * uint32(m.prob)
			r := bitModelRate[m.n]
			m.n = bitModelNext[m.n]
			if bit != 0 {
				rng = bound
				m.prob += uint16((uint32(0xffff-m.prob) * r) >> 16)
			} else {
				low += uint64(bound)
				rng -= bound
				m.prob -= uint16((uint32(m.prob) * r) >> 16)
			}
			for rng < 1<<24 {
				rng <<= 8
				e.low = low
				e.shift()
				low = e.low
			}
			h = (h<<1 | bit) & mask
		}
	}
	e.low, e.rng = low, rng
	return append([]byte{byte(k)}, e.finish()...)
}

// encodeCtxBitsModel is encodeCtxBits through the encoder's methods (with
// its statistics).
func encodeCtxBitsModel(src []byte) []byte {
	e := newCtxEncoder(make([]byte, 0, len(src)/2+16))
	k := ctxBitsOrder
	models := make([]bitModel, 1<<k)
	resetBitModels(models)
	mask := uint32(1)<<k - 1
	var h uint32
	for _, b := range src {
		for i := 7; i >= 0; i-- {
			bit := uint32(b>>i) & 1
			e.encode(&models[h], bit)
			h = (h<<1 | bit) & mask
		}
	}
	return append([]byte{byte(k)}, e.finish()...)
}

func decodeCtxBits(dst, src []byte) error {
	if len(src) < 1 || src[0] > 16 {
		return errCtxStream
	}
	k := int(src[0])
	d := newCtxDecoder(src[1:])
	models := make([]bitModel, 1<<k)
	resetBitModels(models)
	mask := uint32(1)<<k - 1
	var h uint32
	// The decoder's state in locals and each bit's step inline.
	rng, code := d.rng, d.code
	for j := range dst {
		var b byte
		for range 8 {
			m := &models[h]
			bound := (rng >> 16) * uint32(m.prob)
			r := bitModelRate[m.n]
			m.n = bitModelNext[m.n]
			var bit uint32
			if code < bound {
				rng, bit = bound, 1
				m.prob += uint16((uint32(0xffff-m.prob) * r) >> 16)
			} else {
				code -= bound
				rng -= bound
				m.prob -= uint16((uint32(m.prob) * r) >> 16)
			}
			for rng < 1<<24 {
				rng <<= 8
				code = code<<8 | uint32(d.next())
			}
			b = b<<1 | byte(bit)
			h = (h<<1 | bit) & mask
		}
		dst[j] = b
	}
	d.rng, d.code = rng, code
	return d.err()
}

// deltaCtx is the context of a delta: the magnitude class of the one before.
func deltaCtx(prev int) int {
	switch {
	case prev == 0:
		return 0
	case prev < 4:
		return 1
	case prev < 16:
		return 2
	}
	return 3
}

func encodeCtxDelta(src []byte) []byte {
	e := newCtxEncoder(make([]byte, 0, len(src)/2+16))
	var zero, sign [4]bitModel
	var mag [4]uintModel
	resetBitModels(zero[:])
	resetBitModels(sign[:])
	for i := range mag {
		resetBitModels(mag[i][:])
	}
	prev := 0
	for _, b := range src {
		v := int(int8(b))
		c := deltaCtx(prev)
		if v == 0 {
			e.encode(&zero[c], 1)
			prev = 0
			continue
		}
		e.encode(&zero[c], 0)
		m := v
		if v < 0 {
			e.encode(&sign[c], 1)
			m = -v
		} else {
			e.encode(&sign[c], 0)
		}
		e.encodeUint(&mag[c], uint32(m-1))
		prev = m
	}
	return e.finish()
}

func decodeCtxDelta(dst, src []byte) error {
	d := newCtxDecoder(src)
	var zero, sign [4]bitModel
	var mag [4]uintModel
	resetBitModels(zero[:])
	resetBitModels(sign[:])
	for i := range mag {
		resetBitModels(mag[i][:])
	}
	prev := 0
	for j := range dst {
		c := deltaCtx(prev)
		if d.decode(&zero[c]) != 0 {
			dst[j], prev = 0, 0
			continue
		}
		neg := d.decode(&sign[c]) != 0
		m := int(d.decodeUint(&mag[c])) + 1
		if m > 128 || m == 128 && !neg {
			return errCtxStream
		}
		v := m
		if neg {
			v = -m
		}
		dst[j], prev = byte(int8(v)), m
	}
	return d.err()
}
