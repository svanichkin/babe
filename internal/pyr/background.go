package pyr

import (
	"bytes"
	"encoding/binary"
	"image"
)

// The camera can reuse its input, or pass a subimage with row padding.
func copyFrame(dst, src *image.YCbCr) *image.YCbCr {
	w, h := src.Rect.Dx(), src.Rect.Dy()
	if dst == nil {
		dst = image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
	}
	for y := range h {
		i := y * w
		copy(dst.Y[i:i+w], src.Y[y*src.YStride:])
		copy(dst.Cb[i:i+w], src.Cb[y*src.CStride:])
		copy(dst.Cr[i:i+w], src.Cr[y*src.CStride:])
	}
	return dst
}

func solidPlane(plane []byte, w, h, stride int) bool {
	for y := range h {
		row := plane[y*stride : y*stride+w]
		if row[0] != plane[0] || !bytes.Equal(row[:w-1], row[1:]) {
			return false
		}
	}
	return true
}

// changes appends only if the frame differs. A negative count means a
// full packet is needed. Limit by the minimum cost of coding one reference
// per 8x8 tile, so a sparse packet cannot displace a cheaper block packet.
func changes(prev, src *image.YCbCr, dst []byte) ([]byte, int) {
	if prev == nil {
		return nil, -1
	}
	w, h := src.Rect.Dx(), src.Rect.Dy()
	limit := min(maxChangesBytes, 2*((w+7)/8)*((h+7)/8))
	n, next := 0, 0
	for y := range h {
		i := y * w
		a := src.Y[y*src.YStride : y*src.YStride+w]
		c := y * src.CStride
		b, r := src.Cb[c:c+w], src.Cr[c:c+w]
		pa, pb, pr := prev.Y[i:i+w], prev.Cb[i:i+w], prev.Cr[i:i+w]
		if bytes.Equal(a, pa) && bytes.Equal(b, pb) && bytes.Equal(r, pr) {
			continue
		}
		for x, v := range a {
			if v == pa[x] && b[x] == pb[x] && r[x] == pr[x] {
				continue
			}
			dst = binary.AppendUvarint(dst, uint64(i+x-next))
			dst = append(dst, v, b[x], r[x])
			n++
			next = i + x + 1
			if len(dst) > limit {
				return nil, -1
			}
		}
	}
	return dst, n
}
