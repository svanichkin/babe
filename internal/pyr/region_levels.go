package pyr

import "math/bits"

// Each plane uses a contiguous part of the existing quantizer's alphabet.
// Send its first level and the number of bits needed per symbol. The last
// quantizer level can be clipped to 255.
func levelPaint(raw []byte, p pixels, header []byte, step int) []byte {

	var low, width [3]int
	size := len(header) + 7
	for k, plane := range p.p {
		lo, hi := 255, 0
		for y := 0; y < p.h; y++ {
			for _, v := range plane[y*p.stride:][:p.w] {
				lo = min(lo, int(v))
				hi = max(hi, int(v))
			}
		}
		low[k] = (lo + step - 1) / step
		high := (hi + step - 1) / step
		width[k] = bits.Len(uint(high - low[k]))
		size += (p.w*p.h*width[k] + 7) / 8
	}
	if size >= len(raw) {
		return raw
	}
	out := make([]byte, 0, size)
	out = append(out, header...)
	out = append(out, byte(step))
	for k, plane := range p.p {
		nbits := width[k]
		out = append(out, byte(low[k]), byte(nbits))
		if nbits == 0 {
			continue
		}
		var acc uint32
		used := 0
		for y := 0; y < p.h; y++ {
			for _, v := range plane[y*p.stride:][:p.w] {
				symbol := (int(v)+step-1)/step - low[k]
				acc |= uint32(symbol) << used
				used += nbits
				if used >= 8 {
					out = append(out, byte(acc))
					acc >>= 8
					used -= 8
				}
			}
		}
		if used != 0 {
			out = append(out, byte(acc))
		}
	}
	return out
}

func readLevels(b []byte, dst pixels) ([]byte, error) {
	if len(b) < 1 || b[0] < 1 || b[0] > 24 {
		return nil, errRegion
	}
	step := int(b[0])
	top := (255 + step - 1) / step
	b = b[1:]
	for _, plane := range dst.p {
		if len(b) < 2 {
			return nil, errRegion
		}
		lo, nbits := int(b[0]), int(b[1])
		b = b[2:]
		if lo > top || nbits > bits.Len(uint(top-lo)) || (dst.w*dst.h*nbits+7)/8 > len(b) {
			return nil, errRegion
		}
		mask := uint32(1<<nbits) - 1
		var acc uint32
		used := 0
		for y := 0; y < dst.h; y++ {
			row := plane[y*dst.stride:][:dst.w]
			for x := range row {
				if used < nbits {
					acc |= uint32(b[0]) << used
					b = b[1:]
					used += 8
				}
				level := int(acc&mask) + lo
				if level > top {
					return nil, errRegion
				}
				row[x] = byte(min(255, level*step))
				acc >>= nbits
				used -= nbits
			}
		}
	}
	return b, nil
}
