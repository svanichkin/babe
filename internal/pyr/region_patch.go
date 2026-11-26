package pyr

import (
	"image"

	"github.com/klauspost/compress/zstd"
)

// regionPrediction reconstructs the shared predictor of legacy packets.
type regionPrediction struct {
	im  *image.YCbCr
	sum [3][]int16
}

func (p *regionPrediction) update(frame *image.YCbCr, reset bool) {
	src := planes(frame)
	if p.im == nil || p.im.Rect != frame.Rect {
		p.im = image.NewYCbCr(frame.Rect, image.YCbCrSubsampleRatio444)
		for k := range p.sum {
			p.sum[k] = make([]int16, src.w*src.h)
		}
		reset = true
	}
	dst := planes(p.im)
	for k, plane := range src.p {
		for i, v := range plane {
			current := int16(v) << 4
			diff := current - p.sum[k][i]
			if reset || diff < -8*16 || diff > 8*16 {
				p.sum[k][i] = current
			} else {
				p.sum[k][i] += diff / 8
			}
			dst.p[k][i] = byte((p.sum[k][i] + 8) >> 4)
		}
	}
}

func (d *RegionDecoder) zstdDecoder() (*zstd.Decoder, error) {
	if d.patchDecoder == nil {
		decoder, err := zstd.NewReader(nil, zstd.WithDecoderConcurrency(1),
			zstd.WithDecoderMaxMemory(32<<20), zstd.WithDecodeAllCapLimit(true))
		if err != nil {
			return nil, err
		}
		d.patchDecoder = decoder
	}
	return d.patchDecoder, nil
}

func (d *RegionDecoder) applyPatch(area pixels, code []byte, base pixels) error {
	decoder, err := d.zstdDecoder()
	if err != nil {
		return err
	}
	n := 3 * area.w * area.h
	diff, err := decoder.DecodeAll(code, make([]byte, 0, n))
	if err != nil || len(diff) != n {
		return errRegion
	}
	offset := 0
	for k := range area.p {
		for y := 0; y < area.h; y++ {
			row := area.p[k][y*area.stride:][:area.w]
			predictor := base.p[k][y*base.stride:][:area.w]
			for x := range row {
				row[x] = predictor[x] + diff[offset+x]
			}
			offset += area.w
		}
	}
	return nil
}
