package babe

import (
	"encoding/binary"
	"errors"
	"fmt"
	"image"
)

// Video with the split coder (error-split BSM4, experimental). A keyframe
// is a picture alone; every other frame is coded against a frame before as
// the decoder shows it (its planes, Decoder.DecodePlanes): each block of the
// error-split tree may copy that reference instead of being coded (a bit
// before its split flag, Encoder.Ref / Decoder.Ref), so what stands still
// costs about a bit a block.
//
// A frame is its type (videoKey, videoDelta), its number (two bytes), for a
// change frame its reference's number (two bytes) and whether its image's
// header is the reference's (0: the image follows from its checksum on; 2:
// its level palettes too, the image from its checksum on less them; 1: the
// whole image), then the BSM4 image (its header the picture's). The reference is the frame before unless the
// sender is told otherwise: after a loss the receiver asks to recover from
// the newest frame it has (SplitVideoDecoder.LastGood, SplitVideoEncoder.RecoverFrom),
// and may acknowledge every frame, so that each is coded against the newest
// acknowledged (CodeAgainst) and a lost one is lost alone. Both sides keep
// the last videoKeep frames (about a second) and, for a round trip longer
// than that, the marks: every videoMarkEvery-th frame by number, the last
// videoMarks of them (about 8 s). The receiver names its newest frame and
// its newest mark (LastGood, LastMark); the sender takes the first it
// still keeps. With neither kept an acknowledgement leaves the frames going
// against the one before, a recovery takes a keyframe.
const (
	videoKey       byte = 'K'
	videoDelta     byte = 'D'
	videoKeep           = 32
	videoMarkEvery      = 8
	videoMarks          = 32
)

// ErrVideoNoRef: a change frame whose reference the decoder does not have
// (one was lost); the frame is not shown.
var ErrVideoNoRef = errors.New("video: the reference frame is missing")

type videoFrame struct {
	id     uint16
	w, h   int
	planes [3][]byte
	source [3][]byte       // encoder: camera frame corresponding to this reference
	head   [videoHead]byte // its image's header but the checksum
	pal    []byte          // its image's level palettes (after the header)
}

// videoHead is how much of a frame's image header (bsm3HeaderSize less the
// checksum) a change frame takes from its reference's when the same: a
// change frame is then its type, number, reference's number, a 0 and the
// image from the checksum on (19 bytes fewer); else a 1 and the whole
// image. On the call at q20 the headers were 20% of the bytes.
const videoHead = bsm3HeaderSize - 4

// videoPals is the length of an image's level palettes, which follow its
// header (paletteChans; at low qualities, a coarse level step). A change
// frame whose header and palettes are its reference's sends neither: on the
// call at q20 they were up to 27 bytes a frame.
func videoPals(img []byte) int {
	if len(img) < bsm3HeaderSize {
		return 0
	}
	var steps [3]int
	for k := range steps {
		steps[k] = int(img[16+k])
	}
	use := paletteChans(string(img[:4]), img[12], steps)
	n := 0
	for k := range use {
		if use[k] {
			n += paletteBytes(steps[k])
		}
	}
	return min(n, len(img)-bsm3HeaderSize)
}

// videoRing is the frames kept: the last videoKeep, and the marks.
type videoRing struct {
	f, marks []videoFrame
}

// keep puts frame id at the end of fs, at most n (a frame of the same
// number before goes).
func keep(fs []videoFrame, n int, f videoFrame) []videoFrame {
	for i := range fs {
		if fs[i].id == f.id {
			fs = append(fs[:i], fs[i+1:]...)
			break
		}
	}
	if len(fs) >= n {
		fs = fs[1:]
	}
	return append(fs, f)
}

// put keeps frame id: its planes, and its image's header and palettes.
func (r *videoRing) put(id uint16, w, h int, p [3][]byte, img []byte) {
	f := videoFrame{id: id, w: w, h: h, planes: p}
	copy(f.head[:], img[:videoHead])
	f.pal = append([]byte(nil), img[bsm3HeaderSize:bsm3HeaderSize+videoPals(img)]...)
	r.f = keep(r.f, videoKeep, f)
	if id%videoMarkEvery == 0 {
		r.marks = keep(r.marks, videoMarks, f)
	}
}

// head is frame id's image header but the checksum, and its palettes
// (false: not kept).
func (r *videoRing) head(id uint16) ([videoHead]byte, []byte, bool) {
	for _, fs := range [][]videoFrame{r.f, r.marks} {
		for i := len(fs) - 1; i >= 0; i-- {
			if fs[i].id == id {
				return fs[i].head, fs[i].pal, true
			}
		}
	}
	return [videoHead]byte{}, nil, false
}

// get is frame id as a reference for a frame of w x h (false: not kept,
// or of another size).
func (r *videoRing) get(id uint16, w, h int) ([3][]byte, bool) {
	for _, fs := range [][]videoFrame{r.f, r.marks} {
		for i := len(fs) - 1; i >= 0; i-- {
			if fs[i].id == id {
				return fs[i].planes, fs[i].w == w && fs[i].h == h
			}
		}
	}
	return [3][]byte{}, false
}

func (r *videoRing) source(id uint16, w, h int) [3][]byte {
	for _, fs := range [][]videoFrame{r.f, r.marks} {
		for i := len(fs) - 1; i >= 0; i-- {
			if f := &fs[i]; f.id == id && f.w == w && f.h == h {
				return f.source
			}
		}
	}
	return [3][]byte{}
}

func newest(fs []videoFrame) (uint16, bool) {
	if len(fs) == 0 {
		return 0, false
	}
	return fs[len(fs)-1].id, true
}

// SplitVideoEncoder codes frames of video. Enc carries the split settings (an
// error-split tree: LumaSplit; a quality under 100); Dec draws the planes
// the reference is taken from and must be set as the decoder's.
type SplitVideoEncoder struct {
	Enc *Encoder
	Dec *Decoder
	// KeyEvery is the frames between keyframes (0: the first only).
	KeyEvery int
	// SkipUnchanged returns an empty payload for camera changes below the
	// local noise threshold relative to the current source reference.
	SkipUnchanged bool
	ring          videoRing
	w, h          int
	n             int
	id            uint16   // the next frame's number
	prev          uint16   // the frame before's
	against       []uint16 // the next frame's reference when told: the first kept
	mustAg        bool     // one of against or a keyframe (a recovery), else against or the frame before
	forceKey      bool
	lastKey       bool
	lastQ         int
}

// NewSplitVideoEncoder codes with enc, the reference drawn by dec.
func NewSplitVideoEncoder(enc *Encoder, dec *Decoder) *SplitVideoEncoder {
	return &SplitVideoEncoder{Enc: enc, Dec: dec}
}

// ForceKeyframe makes the next frame a keyframe.
func (v *SplitVideoEncoder) ForceKeyframe() { v.forceKey = true }

// CodeAgainst codes the next frame against the first of frames ids kept
// (ones the receiver has: its newest, its newest mark), against the frame
// before when none is.
func (v *SplitVideoEncoder) CodeAgainst(ids ...uint16) {
	v.against, v.mustAg = append(v.against[:0], ids...), false
}

// RecoverFrom codes the next frame against the first of frames ids kept
// (as CodeAgainst; a keyframe when none is), and the frames after it on
// from there.
func (v *SplitVideoEncoder) RecoverFrom(ids ...uint16) {
	v.against, v.mustAg = append(v.against[:0], ids...), true
}

// LastID is the number of the frame Encode returned last.
func (v *SplitVideoEncoder) LastID() uint16 { return v.id - 1 }

// LastKey says whether the frame Encode returned last was a keyframe.
func (v *SplitVideoEncoder) LastKey() bool { return v.lastKey }

// Encode codes a frame at quality q (0-99) and returns it with the planes
// the decoder will show. With SkipUnchanged, nil data means the previous
// picture stays; no new video reference is created.
func (v *SplitVideoEncoder) Encode(frame *image.YCbCr, q int) (data []byte, y, cb, cr []byte, err error) {
	q = min(99, max(0, q))
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	refID := v.prev
	ref, ok := v.ring.get(refID, w, h)
	if len(v.against) > 0 {
		found := false
		for _, id := range v.against {
			if r, has := v.ring.get(id, w, h); has {
				refID, ref, ok, found = id, r, true, true
				break
			}
		}
		if !found && v.mustAg {
			ok = false
		}
	}
	recovering := v.mustAg && len(v.against) > 0
	v.against = v.against[:0]
	key := !ok || v.forceKey || v.KeyEvery > 0 && v.n%v.KeyEvery == 0
	v.forceKey = false
	if v.SkipUnchanged && !key && !recovering && refID == v.prev && q == v.lastQ && cameraFrameStill(frame, v.ring.source(refID, w, h)) {
		return nil, ref[0], ref[1], ref[2], nil
	}
	if key {
		v.Enc.Ref, v.Dec.Ref = [3][]byte{}, [3][]byte{}
	} else {
		v.Enc.Ref, v.Dec.Ref = ref, ref
	}
	b, err := v.Enc.Encode(frame, q, false)
	v.Enc.Ref = [3][]byte{}
	if err != nil {
		v.Dec.Ref = [3][]byte{}
		return nil, nil, nil, nil, err
	}
	dw, dh, y, cb, cr, err := v.Dec.DecodePlanes(b)
	v.Dec.Ref = [3][]byte{}
	if err != nil {
		return nil, nil, nil, nil, err
	}
	if dw != w || dh != h {
		return nil, nil, nil, nil, fmt.Errorf("video: decoded %dx%d of %dx%d", dw, dh, w, h)
	}
	id := v.id
	if len(b) < bsm3HeaderSize {
		return nil, nil, nil, nil, fmt.Errorf("video: a short image")
	}
	refHead, refPal, _ := v.ring.head(refID)
	// The camera frame this reference stands for (SkipUnchanged's
	// comparison): only when skipping.
	var source [3][]byte
	if v.SkipUnchanged {
		for c := range source {
			source[c] = make([]byte, w*h)
		}
		for py := 0; py < h; py++ {
			for px := 0; px < w; px++ {
				i, ci := py*w+px, frame.COffset(px, py)
				source[0][i], source[1][i], source[2][i] = frame.Y[frame.YOffset(px, py)], frame.Cb[ci], frame.Cr[ci]
			}
		}
		if !key {
			previous := v.ring.source(refID, w, h)
			for c := range source {
				ch := v.Dec.bsm3[c]
				if ch == nil || len(previous[c]) != w*h || len(ch.copied) < w*h || len(ch.copyID) < w*h {
					continue
				}
				for i, copied := range ch.copied[:w*h] {
					if copied == 0 || ch.copyID[i] == 0 {
						continue
					}
					mv := ch.sourceMV[ch.copyID[i]-1]
					x, y := i%w, i/w
					sx, sy := max(0, min(w-1, x+int(mv[0]))), max(0, min(h-1, y+int(mv[1])))
					source[c][i] = byte(max(0, min(255, int(previous[c][sy*w+sx])+int(mv[2]))))
				}
			}
		}
	}
	v.ring.put(id, w, h, [3][]byte{y, cb, cr}, b)
	// The ring and its periodic marks share the same immutable source planes.
	v.ring.f[len(v.ring.f)-1].source = source
	if id%videoMarkEvery == 0 {
		v.ring.marks[len(v.ring.marks)-1].source = source
	}
	v.w, v.h, v.prev, v.lastKey = w, h, id, key
	v.lastQ = q
	v.id++
	v.n++
	head := []byte{videoKey, 0, 0}
	binary.BigEndian.PutUint16(head[1:], id)
	if !key {
		head[0] = videoDelta
		head = binary.BigEndian.AppendUint16(head, refID)
		if string(b[:videoHead]) == string(refHead[:]) {
			if n := videoPals(b); n > 0 && string(b[bsm3HeaderSize:bsm3HeaderSize+n]) == string(refPal) {
				head = append(append(head, 2), b[videoHead:bsm3HeaderSize]...)
				return append(head, b[bsm3HeaderSize+n:]...), y, cb, cr, nil
			}
			return append(append(head, 0), b[videoHead:]...), y, cb, cr, nil
		}
		head = append(head, 1)
	}
	return append(head, b...), y, cb, cr, nil
}

// cameraFrameStill ignores small sensor noise, but checks each 8x8 region
// independently so that a local change cannot disappear in a frame average.
func cameraFrameStill(frame *image.YCbCr, source [3][]byte) bool {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	if len(source[0]) != w*h || len(source[1]) != w*h || len(source[2]) != w*h {
		return false
	}
	const meanLimit, pixelLimit = 3, 24
	for by := 0; by < h; by += 8 {
		for bx := 0; bx < w; bx += 8 {
			x1, y1 := min(w, bx+8), min(h, by+8)
			sum := 0
			for y := by; y < y1; y++ {
				for x := bx; x < x1; x++ {
					i, ci := y*w+x, frame.COffset(x, y)
					d := absInt(int(frame.Y[frame.YOffset(x, y)])-int(source[0][i])) +
						absInt(int(frame.Cb[ci])-int(source[1][i])) + absInt(int(frame.Cr[ci])-int(source[2][i]))
					if d > pixelLimit {
						return false
					}
					sum += d
				}
			}
			if sum > meanLimit*(x1-bx)*(y1-by) {
				return false
			}
		}
	}
	return true
}

// SplitVideoDecoder decodes frames of video (SplitVideoEncoder's).
type SplitVideoDecoder struct {
	Dec  *Decoder
	ring videoRing
}

// NewSplitVideoDecoder decodes with dec (its split settings as the encoder's).
func NewSplitVideoDecoder(dec *Decoder) *SplitVideoDecoder { return &SplitVideoDecoder{Dec: dec} }

// Picture is the frame Decode returned last as it is shown: through the
// split RGB stages (babe.Decoder.Picture); its planes stay the
// reference.
func (v *SplitVideoDecoder) Picture() (*image.RGBA, error) { return v.Dec.Picture() }

// LastGood is the newest frame decoded (false: none).
func (v *SplitVideoDecoder) LastGood() (uint16, bool) { return newest(v.ring.f) }

// LastMark is the newest mark decoded (false: none), for a round trip
// longer than the frames kept.
func (v *SplitVideoDecoder) LastMark() (uint16, bool) { return newest(v.ring.marks) }

// FrameID is a frame's number (false: not a frame).
func FrameID(data []byte) (uint16, bool) {
	if len(data) < 3 || data[0] != videoKey && data[0] != videoDelta {
		return 0, false
	}
	return binary.BigEndian.Uint16(data[1:]), true
}

// Decode decodes a frame into its planes (as SplitVideoEncoder.Encode returned
// them); ErrVideoNoRef when its reference is not here.
func (v *SplitVideoDecoder) Decode(data []byte) (w, h int, y, cb, cr []byte, err error) {
	id, ok := FrameID(data)
	if !ok {
		return 0, 0, nil, nil, nil, fmt.Errorf("video: not a frame")
	}
	body := data[3:]
	v.Dec.Ref = [3][]byte{}
	if data[0] == videoDelta {
		if len(body) < 2 {
			return 0, 0, nil, nil, nil, fmt.Errorf("video: a short frame")
		}
		refID, img := binary.BigEndian.Uint16(body), body[2:]
		if len(img) < 1 {
			return 0, 0, nil, nil, nil, fmt.Errorf("video: a short frame")
		}
		switch img[0] {
		case 0: // the header as the reference's
			rh, _, ok := v.ring.head(refID)
			if !ok {
				return 0, 0, nil, nil, nil, ErrVideoNoRef
			}
			img = append(append(make([]byte, 0, len(rh)+len(img)-1), rh[:]...), img[1:]...)
		case 2: // the header and the level palettes as the reference's
			rh, rp, ok := v.ring.head(refID)
			if !ok {
				return 0, 0, nil, nil, nil, ErrVideoNoRef
			}
			if len(img) < 1+4 {
				return 0, 0, nil, nil, nil, fmt.Errorf("video: a short frame")
			}
			full := make([]byte, 0, len(rh)+len(rp)+len(img)-1)
			full = append(append(full, rh[:]...), img[1:5]...)
			img = append(append(full, rp...), img[5:]...)
		case 1:
			img = img[1:]
		default:
			return 0, 0, nil, nil, nil, fmt.Errorf("video: an unknown header")
		}
		if len(img) < bsm3HeaderSize {
			return 0, 0, nil, nil, nil, fmt.Errorf("video: a short frame")
		}
		// The frame's size, from its image's header: a reference of
		// another size is none.
		fw, fh := int(binary.BigEndian.Uint32(img[4:])), int(binary.BigEndian.Uint32(img[8:]))
		ref, ok := v.ring.get(refID, fw, fh)
		if !ok {
			return 0, 0, nil, nil, nil, ErrVideoNoRef
		}
		v.Dec.Ref, body = ref, img
	}
	w, h, y, cb, cr, err = v.Dec.DecodePlanes(body)
	v.Dec.Ref = [3][]byte{}
	if err != nil {
		return 0, 0, nil, nil, nil, err
	}
	v.ring.put(id, w, h, [3][]byte{y, cb, cr}, body)
	return w, h, y, cb, cr, nil
}
