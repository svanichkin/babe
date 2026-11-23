package babe

import (
	"encoding/binary"
	"fmt"
	"hash/crc32"
	"io"
	"runtime"
	"sync"
)

const (
	packedMagic         = "BRC1"
	compactMagic        = "BRC2" // packedMagic's streams with the sizes as uvarints (compactPayload)
	payloadHeaderSize   = 18
	maxImagePixels      = 1 << 26
	maxPayloadSize      = 1 << 30
	methodByteRange     = 16
	methodContrastRange = 17
	methodRaw           = 255
)

type payloadHeader struct {
	small, macro, w, h, channels            int
	w4, h4, fullW, fullH, groups, maxBlocks int
	merged                                  bool // channelFlagMerge: the size stream holds the merge quadtree too
	palette                                 bool // channelFlagPalette: the pattern stream holds palette indices too
	extValues                               bool // the values given apart (the chat mode: block_chat.go): the value streams may be empty
}

func checkImageSize(w, h int) error {
	if w <= 0 || h <= 0 || uint64(w) > maxImagePixels || uint64(h) > maxImagePixels || uint64(w)*uint64(h) > maxImagePixels {
		return fmt.Errorf("invalid image size %dx%d (limit %d pixels)", w, h, maxImagePixels)
	}
	return nil
}

func parsePayloadHeader(data []byte) (payloadHeader, error) {
	var h payloadHeader
	if len(data) < payloadHeaderSize || string(data[:5]) != codec {
		return h, fmt.Errorf("invalid BABE header")
	}
	h.small, h.macro = int(binary.BigEndian.Uint16(data[5:])), int(binary.BigEndian.Uint16(data[7:]))
	if h.small < 1 || h.macro > 8 || h.macro < h.small || h.macro%h.small != 0 {
		return h, fmt.Errorf("invalid block sizes %d/%d", h.small, h.macro)
	}
	mask := data[9]
	if mask&channelFlagY == 0 || mask & ^byte(channelFlagY|channelFlagCb|channelFlagCr|channelFlagLossless|channelFlagPredict|channelFlagGlyph|channelFlagMerge|channelFlagPalette) != 0 {
		return h, fmt.Errorf("invalid channel mask %d", mask)
	}
	h.merged = mask&channelFlagMerge != 0
	h.palette = mask&channelFlagPalette != 0
	if mask&channelFlagLossless != 0 {
		color := mask & (channelFlagCb | channelFlagCr)
		if h.small != 1 || h.macro != 2 || (color != 0 && color != channelFlagCb|channelFlagCr) {
			return h, fmt.Errorf("invalid lossless block sizes or channel mask")
		}
	}
	for _, flag := range []byte{channelFlagY, channelFlagCb, channelFlagCr} {
		if mask&flag != 0 {
			h.channels++
		}
	}
	h.w, h.h = int(binary.BigEndian.Uint32(data[10:])), int(binary.BigEndian.Uint32(data[14:]))
	if err := checkImageSize(h.w, h.h); err != nil {
		return h, err
	}
	h.w4, h.h4 = h.w/h.small*h.small, h.h/h.small*h.small
	if h.w4 == 0 || h.h4 == 0 {
		return h, fmt.Errorf("image smaller than block size")
	}
	h.fullW, h.fullH = h.w4/h.macro*h.macro, h.h4/h.macro*h.macro
	h.groups = (h.fullW / h.macro) * (h.fullH / h.macro)
	h.maxBlocks = (h.w4 / h.small) * (h.h4 / h.small)
	return h, nil
}

type payloadReader struct {
	data []byte
	pos  int
}

func (r *payloadReader) take(n int) ([]byte, error) {
	if n < 0 || n > len(r.data)-r.pos {
		return nil, io.ErrUnexpectedEOF
	}
	s := r.data[r.pos : r.pos+n]
	r.pos += n
	return s, nil
}
func (r *payloadReader) u32() (int, error) {
	b, err := r.take(4)
	if err != nil {
		return 0, err
	}
	v := uint64(binary.BigEndian.Uint32(b))
	if v > maxPayloadSize {
		return 0, fmt.Errorf("stream length exceeds limit")
	}
	return int(v), nil
}

func (h payloadHeader) checkLength(stream, n, blocks int) error {
	valid := false
	switch stream {
	case 0:
		valid = n == (h.groups+7)/8
		if h.merged {
			// The merged bit, the merge quadtree's flags (fewer than a third
			// a macroblock) and the bits of the macroblocks not merged.
			valid = n <= (2*h.groups+8)/8
		}
	case 1:
		valid = n == (blocks+7)/8
	case 2:
		valid = n <= (h.w4*h.h4+7)/8
		if h.palette {
			// The quality, an index a 4x4 or larger mask and the masks
			// not in the palette.
			valid = n <= 32+4*h.maxBlocks+(h.w4*h.h4+7)/8
		}
	case 3:
		valid = n == blocks || h.extValues && n == 0
	case 4:
		valid = n <= blocks
	}
	if !valid {
		return fmt.Errorf("invalid stream %d length %d", stream, n)
	}
	return nil
}

// BRC1 stores the raw header, checksum, and five streams per channel (BRC2,
// the files written, expands to it): byte-symbol range coding, contexts, or
// raw bytes if smaller.
type payloadStream struct {
	src, dst []byte
	size     int
	method   byte
	err      error
	next     *palCarryCh // the palette stream's models after it (kept when it is taken)
	meta     *metaCarry  // a sizes or types stream's models after it (likewise)
}

type payloadPacker struct {
	buffers  [15][]byte
	contrast [3][]byte
	ctx      bool      // also try the context-coded methods (Encoder.BlockCtx)
	mask     bool      // also try the context-coded masks (Encoder.BlockMask)
	compact  bool      // BRC2 (compactPayload) instead of BRC1
	carry    *palCarry // block video's palette models carried (nil: none)
}

// Limit entropy workers to avoid oversubscribing the image conversion workers.
// Small payloads stay serial, and Parallel=false disables all entropy workers.
func processStreams(count, size int, parallel bool, fn func(int)) {
	workers := 1
	if parallel && size >= 16<<10 {
		workers = min(4, runtime.GOMAXPROCS(0), count)
	}
	if workers == 1 {
		for i := 0; i < count; i++ {
			fn(i)
		}
		return
	}
	var wg sync.WaitGroup
	for worker := 0; worker < workers; worker++ {
		wg.Add(1)
		go func(start int) {
			defer wg.Done()
			for i := start; i < count; i += workers {
				fn(i)
			}
		}(worker)
	}
	wg.Wait()
}

func (p *payloadPacker) compress(raw, dst []byte, parallel bool) ([]byte, error) {
	h, err := parsePayloadHeader(raw)
	if err != nil {
		return nil, err
	}
	r := payloadReader{data: raw, pos: payloadHeaderSize}
	var streams [15]payloadStream
	var blocks [3]int
	count := h.channels * 5
	for c := 0; c < h.channels; c++ {
		blocks[c], err = r.u32()
		if err != nil {
			return nil, err
		}
		for s := 0; s < 5; s++ {
			n, err := r.u32()
			if err != nil {
				return nil, err
			}
			src, err := r.take(n)
			if err != nil {
				return nil, err
			}
			streams[c*5+s] = payloadStream{src: src, size: n}
		}
	}
	if r.pos != len(raw) {
		return nil, fmt.Errorf("trailing payload bytes")
	}
	processStreams(count, len(raw), parallel, func(i int) {
		job := &streams[i]
		job.method = methodRaw
		job.dst = job.src
		if p.carry != nil && i%5 < 2 {
			// Block video's sizes and types: by models carried from
			// picture to picture when that is smaller (methodCtxBits on
			// these streams then), else as a still picture's.
			defer func() {
				mc := p.carry.meta[i/5][i%5]
				mc.ready()
				if c := encodeRestBits(job.src, &mc.m); len(c) < len(job.dst) {
					job.dst, job.method, job.meta = c, methodCtxBits, &mc
				}
			}()
		}
		if len(job.src) <= 5 {
			return
		}
		input, method := job.src, byte(methodByteRange)
		// Keep the 1x1/2x2 path (including lossless) free of this extra pass.
		// Compare model costs instead of encoding a background stream twice.
		if i%5 == 4 && h.macro >= 4 {
			c := i / 5
			p.contrast[c] = append(p.contrast[c][:0], job.src...)
			job.err = transformBackground(p.contrast[c], streams[i-1].src, streams[i-3].src, false)
			if job.err != nil {
				return
			}
			if estimateRangeBytes(p.contrast[c])+2 < estimateRangeBytes(job.src) {
				input, method = p.contrast[c], methodContrastRange
			}
		}
		// A value stream by contexts of the delta before (methodCtxRange)
		// when that promises to be smaller: one coding either way.
		var counts *[4][256]uint32
		var all *[256]uint32
		if i%5 >= 3 && method == methodByteRange && len(input) >= ctxRangeMin {
			var ctx, flat float64
			if counts, all, ctx, flat = ctxRangePlan(input); ctx >= 0.98*flat {
				counts = nil
			}
		}
		if counts != nil {
			p.buffers[i] = encodeCtxRange(p.buffers[i], input, counts)
			if len(p.buffers[i]) < len(job.src) {
				job.dst, job.method = p.buffers[i], methodCtxRange
			}
		} else {
			if len(input) > byteRangeBlock {
				all = nil // counted again by block
			}
			p.buffers[i] = encodeByteRangeCounts(p.buffers[i], input, all)
		}
		if job.method != methodCtxRange && len(p.buffers[i]) < len(job.src) {
			job.dst, job.method = p.buffers[i], method
		}
		if h.palette && i%5 == 2 {
			// The palette's stream by its own models (block_palette.go).
			var carry *palCarryCh
			if p.carry != nil {
				carry = &p.carry.ch[i/5]
			}
			if c, next := encodePalStream(job.src, carry); c != nil && len(c) < len(job.dst) {
				job.dst, job.method, job.next = c, methodPalette, next
			}
		}
		if p.mask && i%5 == 2 && h.macro >= 4 && !h.palette {
			base := i - 2
			if c := encodeCtxMask(h, streams[base].src, streams[base+1].src, job.src, blocks[i/5]); c != nil && len(c) < len(job.dst)-len(job.dst)/cmaskGain {
				job.dst, job.method = c, methodCtxMask
			}
		}
		if p.ctx && (p.carry == nil || i%5 >= 2) {
			var c []byte
			m := byte(methodCtxBits)
			if i%5 < 3 {
				c = encodeCtxBits(job.src)
			} else {
				c, m = encodeCtxDelta(job.src), methodCtxDelta
			}
			if len(c) < len(job.dst) {
				job.dst, job.method = c, m
			}
		}
	})
	size := 26 + h.channels*4 + count*9
	for i := 0; i < count; i++ {
		if streams[i].err != nil {
			return nil, streams[i].err
		}
		size += len(streams[i].dst)
		if BlockPartStats != nil {
			BlockPartStats.Streams[i/5][i%5] += len(streams[i].dst)
			if streams[i].method == methodPalette {
				BlockPartStats.PalHead += palHeadLen(streams[i].dst, p.carry != nil)
				BlockPartStats.PalStreams++
			}
		}
		if p.carry != nil && streams[i].method == methodPalette && streams[i].next != nil {
			p.carry.ch[i/5] = *streams[i].next // the models as the decoder will have them
		}
		if p.carry != nil && streams[i].method == methodCtxBits && streams[i].meta != nil {
			p.carry.meta[i/5][i%5] = *streams[i].meta
		}
	}
	if cap(dst) < size {
		dst = make([]byte, 0, size)
	}
	if p.compact {
		return compactPayload(dst, h, raw[:payloadHeaderSize], blocks[:h.channels], streams[:count]), nil
	}
	out := append(dst[:0], packedMagic...)
	out = append(out, raw[:payloadHeaderSize]...)
	out = binary.BigEndian.AppendUint32(out, crc32.ChecksumIEEE(raw))
	for c := 0; c < h.channels; c++ {
		out = binary.BigEndian.AppendUint32(out, uint32(blocks[c]))
		for s := 0; s < 5; s++ {
			job := &streams[c*5+s]
			out = binary.BigEndian.AppendUint32(out, uint32(job.size))
			out = binary.BigEndian.AppendUint32(out, uint32(len(job.dst)))
			out = append(out, job.method)
			out = append(out, job.dst...)
		}
	}
	return out, nil
}

func decompressPayload(data, dst []byte, parallel bool) ([]byte, error) {
	return decompressPayloadExt(data, dst, parallel, false, nil)
}

// decompressPayloadExt is decompressPayload; ext: the values may be given
// apart (the chat mode), their streams empty.
// carry: block video's palette models carried (nil: none).
func decompressPayloadExt(data, dst []byte, parallel, ext bool, carry *palCarry) ([]byte, error) {
	noSum := false
	if len(data) >= 4 && string(data[:4]) == compactMagic {
		var err error
		if data, err = expandCompact(data); err != nil {
			return nil, err
		}
		noSum = true
	}
	if len(data) < 4 || string(data[:4]) != packedMagic {
		return nil, fmt.Errorf("not a Babe block stream")
	}
	r := payloadReader{data: data, pos: 4}
	header, err := r.take(payloadHeaderSize)
	if err != nil {
		return nil, err
	}
	h, err := parsePayloadHeader(header)
	if err != nil {
		return nil, err
	}
	h.extValues = ext
	checksum, err := r.take(4)
	if err != nil {
		return nil, err
	}
	var streams [15]payloadStream
	var blocks [3]int
	count := h.channels * 5
	size := payloadHeaderSize + h.channels*4 + count*4
	hasContrast, hasMask := false, false
	// Parse and bound every stream before allocating the output or launching jobs.
	for c := 0; c < h.channels; c++ {
		blocks[c], err = r.u32()
		if err != nil {
			return nil, err
		}
		if blocks[c] < 1 || blocks[c] > h.maxBlocks {
			return nil, fmt.Errorf("invalid block count %d", blocks[c])
		}
		for s := 0; s < 5; s++ {
			n, err := r.u32()
			if err != nil {
				return nil, err
			}
			if err := h.checkLength(s, n, blocks[c]); err != nil {
				return nil, err
			}
			stored, err := r.u32()
			if err != nil {
				return nil, err
			}
			method, err := r.take(1)
			if err != nil {
				return nil, err
			}
			packed, err := r.take(stored)
			if err != nil {
				return nil, err
			}
			switch method[0] {
			case methodContrastRange:
				hasContrast = true
				if s != 4 {
					return nil, fmt.Errorf("contrast coding requires a background stream")
				}
			case methodRaw:
				if stored != n {
					return nil, fmt.Errorf("incorrect raw stream length")
				}
			case methodCtxMask:
				hasMask = true
				if s != 2 {
					return nil, fmt.Errorf("context-coded masks require a mask stream")
				}
			case methodCtxRange:
				if s < 3 {
					return nil, fmt.Errorf("context range coding requires a value stream")
				}
			case methodPalette:
				if s != 2 {
					return nil, fmt.Errorf("palette coding requires a mask stream")
				}
			case methodByteRange, methodCtxBits, methodCtxDelta:
			default:
				return nil, fmt.Errorf("unsupported compression method %d", method[0])
			}
			streams[c*5+s] = payloadStream{src: packed, size: n, method: method[0]}
			size += n
		}
	}
	if r.pos != len(data) {
		return nil, fmt.Errorf("trailing compressed data")
	}
	if size > maxPayloadSize {
		return nil, fmt.Errorf("payload exceeds limit")
	}
	if cap(dst) < size {
		dst = make([]byte, size)
	} else {
		dst = dst[:size]
	}
	copy(dst, header)
	pos := payloadHeaderSize
	for c := 0; c < h.channels; c++ {
		binary.BigEndian.PutUint32(dst[pos:], uint32(blocks[c]))
		pos += 4
		for s := 0; s < 5; s++ {
			job := &streams[c*5+s]
			binary.BigEndian.PutUint32(dst[pos:], uint32(job.size))
			pos += 4
			// Full slice expressions cap the output at this stream's validated length.
			job.dst = dst[pos : pos+job.size : pos+job.size]
			pos += job.size
		}
	}
	processStreams(count, size, parallel, func(i int) {
		job := &streams[i]
		switch job.method {
		case methodCtxMask:
			// After the channel's size and type streams.
		case methodRaw:
			copy(job.dst, job.src)
		case methodByteRange, methodContrastRange:
			job.err = decodeByteRangeInto(job.dst, job.src)
		case methodCtxBits:
			if carry != nil && i%5 < 2 {
				mc := &carry.meta[i/5][i%5]
				mc.ready()
				job.err = decodeRestBits(job.dst, job.src, &mc.m)
				break
			}
			job.err = decodeCtxBits(job.dst, job.src)
		case methodCtxDelta:
			job.err = decodeCtxDelta(job.dst, job.src)
		case methodCtxRange:
			job.err = decodeCtxRangeInto(job.dst, job.src)
		case methodPalette:
			var c *palCarryCh
			if carry != nil {
				c = &carry.ch[i/5]
			}
			job.err = decodePalStream(job.dst, job.src, c)
		default:
			job.err = fmt.Errorf("unsupported compression method %d", job.method)
		}
	})
	for i := 0; i < count; i++ {
		if streams[i].err != nil {
			return nil, streams[i].err
		}
	}
	if hasMask {
		processStreams(h.channels, size, parallel, func(c int) {
			i := c*5 + 2
			if streams[i].method == methodCtxMask {
				streams[i].err = decodeCtxMask(streams[i].dst, streams[i].src, h, streams[i-2].dst, streams[i-1].dst, blocks[c])
			}
		})
		for c := 0; c < h.channels; c++ {
			if err := streams[c*5+2].err; err != nil {
				return nil, err
			}
		}
	}
	if hasContrast {
		// The inverse predictors read only their own channel's streams. Parallelize
		// substantial payloads after entropy workers have completed the dependencies.
		processStreams(h.channels, size, parallel && size >= 1<<20, func(c int) {
			i := c*5 + 4
			if streams[i].method == methodContrastRange {
				streams[i].err = transformBackground(streams[i].dst, streams[i-1].dst, streams[i-3].dst, true)
			}
		})
		for c := 0; c < h.channels; c++ {
			if err := streams[c*5+4].err; err != nil {
				return nil, err
			}
		}
	}
	if !noSum && crc32.ChecksumIEEE(dst) != binary.BigEndian.Uint32(checksum) {
		return nil, fmt.Errorf("BABE checksum mismatch")
	}
	return dst, nil
}

// Validate the complete structure before starting the decoder's unchecked hot
// paths or worker goroutines. Length checks alone cannot validate the number of
// pattern/background values implied by the block size and type bitstreams.
func validatePayload(data []byte) error { return validatePayloadExt(data, false) }

// validatePayloadExt is validatePayload; ext as decompressPayloadExt's.
func validatePayloadExt(data []byte, ext bool) error {
	h, err := parsePayloadHeader(data)
	if err != nil {
		return err
	}
	h.extValues = ext
	r := payloadReader{data: data, pos: payloadHeaderSize}
	for c := 0; c < h.channels; c++ {
		blocks, err := r.u32()
		if err != nil {
			return err
		}
		if blocks < 1 || blocks > h.maxBlocks {
			return fmt.Errorf("invalid block count")
		}
		var streams [5][]byte
		for s := range streams {
			n, err := r.u32()
			if err != nil {
				return err
			}
			if err := h.checkLength(s, n, blocks); err != nil {
				return err
			}
			streams[s], err = r.take(n)
			if err != nil {
				return err
			}
		}
		if h.small == 1 && h.macro == 2 && !h.merged {
			if err := validateQuadChannel(streams, h.groups, blocks, h.w*h.h-h.fullW*h.fullH, h.extValues); err != nil {
				return err
			}
			continue
		}
		bit := func(s, i int) bool { return streams[s][i/8]&(1<<(7-i%8)) != 0 }
		count, patterns, patternBits := 0, 0, 0
		var lead []int8
		sizeAt := 0 // the next size bit
		if h.merged {
			sizeR := newBitReader(streams[0])
			gw := h.fullW / h.macro
			var err error
			if lead, err = mergeLayout(&sizeR, gw, h.groups/max(1, gw), nil); err != nil {
				return err
			}
			sizeAt = sizeR.idx*8 + int(sizeR.bit)
		}
		visit := func(area int) error {
			if count >= blocks {
				return fmt.Errorf("too few block values")
			}
			if bit(1, count) {
				if area == 1 {
					return fmt.Errorf("single-pixel block cannot have a pattern")
				}
				patterns++
				patternBits += area
			}
			count++
			return nil
		}
		for g := 0; g < h.groups; g++ {
			if lead != nil && lead[g] != 0 {
				if lead[g] > 0 { // a merged group: one solid value
					if err := visit(h.macro * h.macro); err != nil {
						return err
					}
				}
				continue
			}
			if sizeAt >= 8*len(streams[0]) {
				return fmt.Errorf("size stream too short")
			}
			big := bit(0, sizeAt)
			sizeAt++
			if big {
				if err := visit(h.macro * h.macro); err != nil {
					return err
				}
			} else {
				for i := 0; i < (h.macro/h.small)*(h.macro/h.small); i++ {
					if err := visit(h.small * h.small); err != nil {
						return err
					}
				}
			}
		}
		stripeBlocks := (h.w4*h.h4 - h.fullW*h.fullH) / (h.small * h.small)
		for i := 0; i < stripeBlocks; i++ {
			if err := visit(h.small * h.small); err != nil {
				return err
			}
		}
		if count != blocks || !(h.extValues && len(streams[3]) == 0) && len(streams[4]) != patterns || !h.palette && len(streams[2]) != (patternBits+7)/8 {
			return fmt.Errorf("inconsistent channel streams")
		}
	}
	if r.pos != len(data) {
		return fmt.Errorf("trailing payload data")
	}
	return nil
}

func validateQuadChannel(streams [5][]byte, groups, blocks, tail int, ext bool) error {
	sizes, types := newBitReader(streams[0]), newBitReader(streams[1])
	count, patterns := 0, 0
	for g := 0; g < groups; g++ {
		if sizes.readBitFast() {
			if count >= blocks {
				return fmt.Errorf("too few quad block values")
			}
			if types.readBitFast() {
				patterns++
			}
			count++
		} else {
			if count+4 > blocks {
				return fmt.Errorf("too few pixel block values")
			}
			if types.readBitsFast(4) != 0 {
				return fmt.Errorf("single-pixel block cannot have a pattern")
			}
			count += 4
		}
	}
	if count+tail != blocks {
		return fmt.Errorf("inconsistent quad block count")
	}
	for i := 0; i < tail; i++ {
		if types.readBitFast() {
			return fmt.Errorf("edge pixel cannot have a pattern")
		}
	}
	if !(ext && len(streams[3]) == 0) && len(streams[4]) != patterns || len(streams[2]) != (patterns*4+7)/8 {
		return fmt.Errorf("inconsistent quad pattern streams")
	}
	return nil
}

// compactPayload is BRC2: the streams of BRC1 with less around them (the
// block mode's fixed cost, about 170 bytes a picture, mostly 4-byte
// sizes). compactMagic; a byte of the block sizes (small << 4 | macro);
// the channel mask; the width and height (uvarints); then each channel's
// number of blocks (uvarint) and its five streams: the size unpacked
// (uvarint), for a stream not empty the method (a byte) and, but for a
// raw one, the size packed (uvarint), then the bytes. No checksum.
func compactPayload(dst []byte, h payloadHeader, header []byte, blocks []int, streams []payloadStream) []byte {
	out := append(dst[:0], compactMagic...)
	out = append(out, byte(h.small<<4|h.macro), header[9])
	out = binary.AppendUvarint(out, uint64(h.w))
	out = binary.AppendUvarint(out, uint64(h.h))
	for c, b := range blocks {
		out = binary.AppendUvarint(out, uint64(b))
		for s := 0; s < 5; s++ {
			job := &streams[c*5+s]
			out = binary.AppendUvarint(out, uint64(job.size))
			if job.size == 0 {
				continue
			}
			out = append(out, job.method)
			if job.method != methodRaw {
				out = binary.AppendUvarint(out, uint64(len(job.dst)))
			}
			out = append(out, job.dst...)
		}
	}
	return out
}

// expandCompact is a BRC2 payload as BRC1 (its checksum 0: not checked).
func expandCompact(data []byte) ([]byte, error) {
	if len(data) < 6 {
		return nil, fmt.Errorf("invalid BRC2 header")
	}
	small, macro, mask := int(data[4]>>4), int(data[4]&15), data[5]
	pos := 6
	uv := func() (uint64, error) {
		v, n := binary.Uvarint(data[pos:])
		if n <= 0 {
			return 0, fmt.Errorf("invalid BRC2 field")
		}
		pos += n
		return v, nil
	}
	w, err := uv()
	if err != nil {
		return nil, err
	}
	hh, err := uv()
	if err != nil {
		return nil, err
	}
	if w > maxImagePixels || hh > maxImagePixels {
		return nil, fmt.Errorf("invalid BRC2 size")
	}
	out := make([]byte, 0, len(data)+200)
	out = append(out, packedMagic...)
	out = append(out, codec...)
	out = binary.BigEndian.AppendUint16(out, uint16(small))
	out = binary.BigEndian.AppendUint16(out, uint16(macro))
	out = append(out, mask)
	out = binary.BigEndian.AppendUint32(out, uint32(w))
	out = binary.BigEndian.AppendUint32(out, uint32(hh))
	out = binary.BigEndian.AppendUint32(out, 0) // the checksum, unchecked
	channels := 0
	for _, flag := range []byte{channelFlagY, channelFlagCb, channelFlagCr} {
		if mask&flag != 0 {
			channels++
		}
	}
	for c := 0; c < channels; c++ {
		b, err := uv()
		if err != nil {
			return nil, err
		}
		if b > maxPayloadSize {
			return nil, fmt.Errorf("invalid BRC2 block count")
		}
		out = binary.BigEndian.AppendUint32(out, uint32(b))
		for s := 0; s < 5; s++ {
			n, err := uv()
			if err != nil {
				return nil, err
			}
			if n > maxPayloadSize {
				return nil, fmt.Errorf("invalid BRC2 stream size")
			}
			method, stored := byte(methodRaw), n
			if n > 0 {
				if pos >= len(data) {
					return nil, fmt.Errorf("invalid BRC2 stream")
				}
				method = data[pos]
				pos++
				if method != methodRaw {
					if stored, err = uv(); err != nil {
						return nil, err
					}
				}
			}
			if stored > uint64(len(data)-pos) {
				return nil, fmt.Errorf("invalid BRC2 stream length")
			}
			out = binary.BigEndian.AppendUint32(out, uint32(n))
			out = binary.BigEndian.AppendUint32(out, uint32(stored))
			out = append(out, method)
			out = append(out, data[pos:pos+int(stored)]...)
			pos += int(stored)
		}
	}
	if pos != len(data) {
		return nil, fmt.Errorf("trailing BRC2 data")
	}
	return out, nil
}
