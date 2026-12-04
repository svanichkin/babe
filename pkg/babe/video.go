package babe

import (
	"bytes"
	"encoding/binary"
	"errors"
	"fmt"
	"image"
)

// Video with the split coder (error-split BSP1, experimental). A keyframe
// is a picture alone; every other frame is coded against a frame before as
// the decoder shows it (its planes, Decoder.DecodePlanes): each block of the
// error-split tree may copy that reference instead of being coded (a bit
// before its split flag, Encoder.Ref / Decoder.Ref), so what stands still
// costs about a bit a block.
//
// A keyframe is videoKey, its number (two bytes) and the BSP1 image. A change
// frame is videoDelta with its bits (how its image's header, its reference and
// its shifts are told), its number (two bytes), its reference (nothing: the
// number before; a byte back; or two bytes) and its image less what it takes
// from the reference's: videoSame, its header and checksum (two bytes of it
// sent), videoSamePals, its level palettes too, videoWhole, nothing; with
// videoNoLayers less the byte that says the image has neither block layer nor
// curves. The reference is the frame before unless the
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
	videoKey      byte = 'K'
	videoDelta    byte = 0x80 // a change frame, or'ed with:
	videoHalf     byte = 0x40 // its shifts by quarter pixels (bsp_halfpel.go)
	videoRefBack  byte = 0x08 // its reference a byte back (the numbers' difference less 2)
	videoRefID    byte = 0x10 // its reference's number, two bytes (neither: the number before)
	videoNoLayers byte = 0x04
	videoSame     byte = 0 // the image's header the reference's
	videoWhole    byte = 1
	videoSamePals byte = 2 // and its palettes
	videoImage    byte = 3 // the mask of the three

	videoKeep      = 32
	videoMarkEvery = 8
	videoMarks     = 32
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

// videoHead is how much of a frame's image header (bspHeaderSize less the
// checksum) a change frame takes from its reference's when the same: a
// change frame then sends the image after the header and two bytes of the
// checksum; else the whole image. On the call at q20 the headers were 20% of the bytes.
const videoHead = bspHeaderSize - 4

// videoPals is the length of an image's level palettes, which follow its
// header (paletteChans; at low qualities, a coarse level step). A change
// frame whose header and palettes are its reference's sends neither: on the
// call at q20 they were up to 27 bytes a frame.
func videoPals(img []byte) int {
	if len(img) < bspHeaderSize {
		return 0
	}
	var steps [3]int
	for k := range steps {
		steps[k] = int(img[16+k])
	}
	use := paletteChans(img[12], steps)
	n := 0
	for k := range use {
		if use[k] {
			n += paletteBytes(steps[k])
		}
	}
	return min(n, len(img)-bspHeaderSize)
}

// videoRing is the frames kept: the last videoKeep, and the marks.
type videoRing struct {
	f, marks []videoFrame
	spare    [][]byte // planes of frames no longer kept, for the next ones
}

// buf is a plane of n bytes: a spare one, or new.
func (r *videoRing) buf(n int) []byte {
	for k := len(r.spare) - 1; k >= 0; k-- {
		if b := r.spare[k]; cap(b) >= n {
			r.spare = append(r.spare[:k], r.spare[k+1:]...)
			return b[:n]
		}
	}
	return make([]byte, n)
}

// release makes the planes of the frames in old no longer kept spare (a
// frame in both lists counted once).
func (r *videoRing) release(old []videoFrame) {
	seen := map[uint16]bool{}
	for _, o := range old {
		if seen[o.id] {
			continue
		}
		seen[o.id] = true
		kept := false
		for _, fs := range [][]videoFrame{r.f, r.marks} {
			for _, f := range fs {
				if f.id == o.id && len(f.planes[0]) > 0 && len(o.planes[0]) > 0 && &f.planes[0][0] == &o.planes[0][0] {
					kept = true
				}
			}
		}
		if kept {
			continue
		}
		for _, p := range append(o.planes[:], o.source[:]...) {
			if cap(p) > 0 && len(r.spare) < 2*videoSpare {
				r.spare = append(r.spare, p[:cap(p)])
			}
		}
	}
}

// videoSpare is the most planes kept spare.
const videoSpare = 12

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
	f.pal = append([]byte(nil), img[bspHeaderSize:bspHeaderSize+videoPals(img)]...)
	var old []videoFrame
	if len(r.f) >= videoKeep {
		old = append(old, r.f[0])
	}
	if id%videoMarkEvery == 0 && len(r.marks) >= videoMarks {
		old = append(old, r.marks[0])
	}
	for _, fs := range [][]videoFrame{r.f, r.marks} {
		for _, g := range fs {
			if g.id == id {
				old = append(old, g) // replaced
			}
		}
	}
	r.f = keep(r.f, videoKeep, f)
	if id%videoMarkEvery == 0 {
		r.marks = keep(r.marks, videoMarks, f)
	}
	r.release(old)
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
	// NoRefresh: no refresh after a motion (a comparison).
	NoRefresh bool
	// The refresh after a motion (SplitVideoRefreshBelow): the camera's
	// luma before; each 64 x 64 tile's frames standing still, moved since
	// its last refresh; the copy-only mask of a refresh.
	camY         []byte
	still        []uint16
	run          []uint16 // the frames in a row moving
	rough        []bool
	mask         []bool
	lastRefresh  bool
	sinceRefresh int        // frames
	calm         splitStill // the still picture (video_still.go)
}

// LastRefresh says whether the frame Encode returned last was a refresh.
func (v *SplitVideoEncoder) LastRefresh() bool { return v.lastRefresh }

// SplitVideoRefreshBelow, SplitVideoRefreshBoost, SplitVideoStill: below
// this quality, once a motion stops (no tile moving), the tiles that moved
// and have stood still SplitVideoStill frames are coded again in one frame
// at the quality raised by SplitVideoRefreshBoost at q0 (falling to none at
// SplitVideoRefreshBelow), the other tiles copied whole; once, until they
// move again (as block video's refresh).
var (
	SplitVideoRefreshBelow = 50
	SplitVideoRefreshBoost = 30
	SplitVideoStill        = 3
)

// SplitVideoOldFrom: a frame against an older one than the last (a lossy path)
// is coded at this quality at least: below it the old frame's copies were
// cheaper than the change, frames of the past among the new.
var SplitVideoOldFrom = 10

// SplitVideoRefreshEvery: while something moves a refresh comes at most once in
// this many frames (the moving tiles stand a frame).
// SplitVideoRefreshFrom: a tile whose every 16 x 16 is this near the camera (a
// pixel's |dY| + |dCb| + |dCr|) or nearer is not refreshed.
var (
	SplitVideoRefreshEvery = 12
	SplitVideoRefreshFrom  = 8
)

// near reports whether the 64 x 64 tile t is shown near enough the camera's.
func (v *SplitVideoEncoder) near(frame *image.YCbCr, shown *[3][]byte, t int) bool {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	tw := (w + bspTile - 1) / bspTile
	x0, y0 := t%tw*bspTile, t/tw*bspTile
	for y := y0; y < min(h, y0+bspTile); y += splitStill16 {
		for x := x0; x < min(w, x0+bspTile); x += splitStill16 {
			x1, y1 := min(w, x+splitStill16), min(h, y+splitStill16)
			if splitDiff(frame, shown, w, x, y, x1, y1) > SplitVideoRefreshFrom*(x1-x)*(y1-y) {
				return false
			}
		}
	}
	return true
}

// SplitVideoMoveRun: a tile is refreshed after it has moved this many
// frames in a row.
var SplitVideoMoveRun = 3

// SplitVideoMoveMean: a tile moves when one of its 8 x 8s' luma differs
// from the camera's frame before by more than this a pixel on average.
var SplitVideoMoveMean = 4

// motion marks the tiles moving since the camera's frame before (their
// still count 0, rough), counts the others' frames still, keeps the frame's
// luma; whether any tile moves.
func (v *SplitVideoEncoder) motion(frame *image.YCbCr) bool {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	tw, th := (w+bspTile-1)/bspTile, (h+bspTile-1)/bspTile
	if len(v.still) != tw*th || len(v.camY) != w*h {
		v.still, v.run, v.rough, v.mask = make([]uint16, tw*th), make([]uint16, tw*th), make([]bool, tw*th), make([]bool, tw*th)
		v.camY = make([]byte, w*h)
		for y := 0; y < h; y++ {
			copy(v.camY[y*w:(y+1)*w], frame.Y[frame.YOffset(0, y):])
		}
		return true
	}
	any := false
	for t := range v.still {
		x0, y0 := t%tw*bspTile, t/tw*bspTile
		x1, y1 := min(w, x0+bspTile), min(h, y0+bspTile)
		moving := false
		for by := y0; by < y1 && !moving; by += 8 {
			for bx := x0; bx < x1 && !moving; bx += 8 {
				ex, ey := min(x1, bx+8), min(y1, by+8)
				sum := 0
				if ex-bx == 8 {
					// A whole 8 wide: the kernel (video_kernels).
					sum = sad8(frame.Y[frame.YOffset(bx, by):], v.camY[by*w+bx:], frame.YStride, w, ey-by)
				} else {
					for y := by; y < ey; y++ {
						row, prev := frame.Y[frame.YOffset(bx, y):][:ex-bx], v.camY[y*w+bx:][:ex-bx]
						for x, p := range row {
							sum += absInt(int(p) - int(prev[x]))
						}
					}
				}
				moving = sum > SplitVideoMoveMean*(ex-bx)*(ey-by)
			}
		}
		if moving {
			v.still[t], any = 0, true
			if v.run[t] < 1<<15 {
				v.run[t]++
			}
			// Rough once it has moved SplitVideoMoveRun frames in a row (a
			// small stir of a still person refreshes nothing).
			v.rough[t] = v.rough[t] || int(v.run[t]) >= SplitVideoMoveRun
		} else {
			v.run[t] = 0
			if v.still[t] < 1<<15 {
				v.still[t]++
			}
		}
	}
	for y := 0; y < h; y++ {
		copy(v.camY[y*w:(y+1)*w], frame.Y[frame.YOffset(0, y):])
	}
	return any
}

// SplitVideoHalfBelow: split video's leaves 2 x 2 at least below this
// quality.
var SplitVideoHalfBelow = 60

// SplitVideoHalfFrom: the copies are shifted by quarter pixels from this quality
// up (bsp_halfpel.go).
var SplitVideoHalfFrom = 30

// NewSplitVideoEncoder codes with enc, the reference drawn by dec.
//
// Video draws its chroma unblurred (Decoder.ChromaBlur -1, on dec here and
// on NewSplitVideoDecoder's): the blur works below q30 only, and there gave
// nothing to the eye (Johnny q10 / q15 / q20 42 -> 43, 49, 62 -> 63 B a
// frame, the luma within 0.04 dB, the chroma within 0.03; 2026-12-02).
func NewSplitVideoEncoder(enc *Encoder, dec *Decoder) *SplitVideoEncoder {
	dec.ChromaBlur = -1
	enc.splitVideo = true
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
// picture stays; no new video reference is created. The planes are the
// coder's references: valid while it keeps the frame (videoKeep frames at
// least), then their memory goes to the frames after.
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
	// A refresh once a motion stops (SplitVideoRefreshBelow): the rough
	// tiles standing still long enough coded at a raised quality, the
	// others copied whole.
	moving := v.motion(frame)
	eq, refresh := q, false
	if !key && refID != v.prev {
		eq = max(eq, SplitVideoOldFrom)
	}
	v.sinceRefresh++
	// Against an older frame (a lossy path) none: what it copies would be that
	// frame's, a frame of the past among the new.
	if !key && refID == v.prev && !v.NoRefresh && q < SplitVideoRefreshBelow && (!moving || v.sinceRefresh >= SplitVideoRefreshEvery) {
		for t, r := range v.rough {
			v.mask[t] = true
			if !r || int(v.still[t]) < SplitVideoStill {
				continue
			}
			if v.near(frame, &ref, t) {
				v.rough[t] = false // near enough as it stopped
				continue
			}
			v.mask[t], refresh = false, true
		}
		if refresh {
			eq = min(99, q+SplitVideoRefreshBoost*(SplitVideoRefreshBelow-q)/SplitVideoRefreshBelow)
		}
	}
	if key {
		for t := range v.rough {
			v.rough[t] = true // refined too, once it stands
		}
	}
	v.lastRefresh = false
	// The still picture: nothing sent, or its still tiles copied whole.
	var stands []bool
	if v.SkipUnchanged && !key && !recovering && q == v.lastQ {
		if source := v.ring.source(refID, w, h); len(source[0]) == w*h {
			changed := v.calm.look(frame, &source, &ref, q, refID != v.prev)
			if v.calm.moving {
				v.calm.quiet = 0
			} else {
				v.calm.quiet++
			}
			wait := !v.calm.moving && SplitVideoQuiet > 1 && v.calm.quiet%SplitVideoQuiet != 0
			if !refresh {
				if refID == v.prev && (!changed || wait) {
					v.calm.keep(frame)
					cb, cr := shownChroma(&v.Enc.bspChans, ref[0], ref[1], ref[2])
					return nil, ref[0], cb, cr, nil
				}
				stands = v.calm.still(w, h)
			}
		}
	}
	if v.SkipUnchanged {
		v.calm.keep(frame)
	}
	if key {
		v.Enc.Ref, v.Dec.Ref = [3][]byte{}, [3][]byte{}
	} else {
		v.Enc.Ref, v.Dec.Ref = ref, ref
	}
	if refresh {
		stands = v.mask
	}
	v.Enc.CopyOnly = stands
	half := !key && q >= SplitVideoHalfFrom
	v.Enc.refHalf, v.Dec.refHalf = half, half
	// Below SplitVideoHalfBelow the tree's leaves are 2 x 2 at least: decided
	// on the 2 x 2 cells, as on a picture of half the size.
	minSide := v.Enc.MinSide
	if eq < SplitVideoHalfBelow && minSide == 0 {
		v.Enc.MinSide = 2
	}
	b, err := v.Enc.Encode(frame, eq, false)
	v.Enc.MinSide = minSide
	v.Enc.Ref, v.Enc.CopyOnly, v.Enc.refHalf = [3][]byte{}, nil, false
	if refresh {
		v.lastRefresh, v.sinceRefresh = true, 0
		for t, m := range v.mask {
			if !m {
				v.rough[t] = false // refreshed: not again until it moves
			}
		}
	}
	if err != nil {
		v.Dec.Ref, v.Dec.refHalf = [3][]byte{}, false
		return nil, nil, nil, nil, err
	}
	// The camera frame this reference stands for (SkipUnchanged's
	// comparison): only when skipping. Built beside the drawing below (it
	// reads the coder's copies, which the drawing does not change).
	var source [3][]byte
	var sourceDone chan struct{}
	if v.SkipUnchanged {
		for c := range source {
			source[c] = v.ring.buf(w * h)
		}
		var previous [3][]byte
		if !key {
			previous = v.ring.source(refID, w, h)
		}
		sourceDone = make(chan struct{})
		go func() {
			v.buildSource(frame, &source, previous, key)
			close(sourceDone)
		}()
	}
	waitSource := func() {
		if sourceDone != nil {
			<-sourceDone
			sourceDone = nil
		}
	}
	defer waitSource()
	// The reference drawn from the coder's planes (x264's way: its own
	// stream is never decoded), the same as decoding it.
	dw, dh, y, cb, cr, err := v.Dec.drawCoded(v.Enc, b, v.ring.buf)
	v.Dec.Ref, v.Dec.refHalf = [3][]byte{}, false
	if err != nil {
		return nil, nil, nil, nil, err
	}
	if dw != w || dh != h {
		return nil, nil, nil, nil, fmt.Errorf("video: decoded %dx%d of %dx%d", dw, dh, w, h)
	}
	// Every block copied the frame before as it was: nothing to send (as
	// a skipped frame; no new reference).
	if v.SkipUnchanged && !key && !refresh && !recovering && refID == v.prev && q == v.lastQ &&
		bytes.Equal(y, ref[0]) && bytes.Equal(cb, ref[1]) && bytes.Equal(cr, ref[2]) {
		waitSource()
		v.ring.spare = append(v.ring.spare, y, cb, cr) // not kept
		if source[0] != nil {
			v.ring.spare = append(v.ring.spare, source[0], source[1], source[2])
		}
		cb, cr := shownChroma(&v.Enc.bspChans, ref[0], ref[1], ref[2])
		return nil, ref[0], cb, cr, nil
	}
	id := v.id
	if len(b) < bspHeaderSize {
		return nil, nil, nil, nil, fmt.Errorf("video: a short image")
	}
	refHead, refPal, _ := v.ring.head(refID)
	waitSource()
	if v.SkipUnchanged {
		v.calm.sent(frame, &[3][]byte{y, cb, cr}, stands)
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
	cb, cr = shownChroma(&v.Enc.bspChans, y, cb, cr)
	if key {
		head := []byte{videoKey, 0, 0}
		binary.BigEndian.PutUint16(head[1:], id)
		return append(head, b...), y, cb, cr, nil
	}
	return packDelta(id, refID, half, b, refHead, refPal), y, cb, cr, nil
}

// packDelta is the change frame id against refID whose image is b, the
// reference's header and palettes refHead and refPal.
func packDelta(id, refID uint16, half bool, b []byte, refHead [videoHead]byte, refPal []byte) []byte {
	kind := videoDelta
	if half {
		kind |= videoHalf
	}
	out := binary.BigEndian.AppendUint16(make([]byte, 1, len(b)+8), id)
	switch back := id - refID; {
	case back == 1:
	case back >= 2 && back < 2+256:
		kind |= videoRefBack
		out = append(out, byte(back-2))
	default:
		kind |= videoRefID
		out = binary.BigEndian.AppendUint16(out, refID)
	}
	if string(b[:videoHead]) != string(refHead[:]) {
		out[0] = kind | videoWhole
		return append(out, b...)
	}
	out = append(out, b[videoHead+2:bspHeaderSize]...) // the checksum's low half
	pals := videoPals(b)
	if pals > 0 && string(b[bspHeaderSize:bspHeaderSize+pals]) == string(refPal) {
		kind |= videoSamePals
	} else {
		out = append(out, b[bspHeaderSize:bspHeaderSize+pals]...)
	}
	rest := b[bspHeaderSize+pals:]
	if len(rest) > 0 && rest[0] == 0 {
		kind |= videoNoLayers
		rest = rest[1:]
	}
	out[0] = kind
	return append(out, rest...)
}

// unpackDelta is the reference's number of the change frame data and its image
// (head: a frame's header and palettes by number).
func unpackDelta(data []byte, head func(uint16) ([videoHead]byte, []byte, bool)) (refID uint16, img []byte, err error) {
	short := fmt.Errorf("video: a short frame")
	kind, id, body := data[0], binary.BigEndian.Uint16(data[1:]), data[3:]
	switch kind & (videoRefBack | videoRefID) {
	case 0:
		refID = id - 1
	case videoRefBack:
		if len(body) < 1 {
			return 0, nil, short
		}
		refID, body = id-2-uint16(body[0]), body[1:]
	case videoRefID:
		if len(body) < 2 {
			return 0, nil, short
		}
		refID, body = binary.BigEndian.Uint16(body), body[2:]
	default:
		return 0, nil, fmt.Errorf("video: an unknown reference")
	}
	if kind&videoImage == videoWhole {
		return refID, body, nil
	}
	if kind&videoImage == videoImage || kind&0x20 != 0 {
		return 0, nil, fmt.Errorf("video: an unknown header")
	}
	rh, rp, ok := head(refID)
	if !ok {
		return 0, nil, ErrVideoNoRef
	}
	if len(body) < 2 {
		return 0, nil, short
	}
	sum := binary.BigEndian.Uint16(body)
	body = body[2:]
	img = make([]byte, 0, bspHeaderSize+len(rp)+1+len(body))
	img = append(append(img, rh[:]...), 0, 0, 0, 0)
	if kind&videoImage == videoSamePals {
		img = append(img, rp...)
	} else {
		// The palettes' length is the header's.
		n := videoPals(append(append([]byte(nil), img...), make([]byte, 3*256)...))
		if len(body) < n {
			return 0, nil, short
		}
		img, body = append(img, body[:n]...), body[n:]
	}
	if kind&videoNoLayers != 0 {
		img = append(img, 0)
	}
	img = append(img, body...)
	whole := bspChecksum(img)
	if uint16(whole) != sum {
		return 0, nil, fmt.Errorf("video: checksum mismatch")
	}
	binary.BigEndian.PutUint32(img[videoHead:], whole)
	return refID, img, nil
}

// SplitVideoDecoder decodes frames of video (SplitVideoEncoder's).
type SplitVideoDecoder struct {
	Dec  *Decoder
	ring videoRing
}

// NewSplitVideoDecoder decodes with dec (its split settings as the encoder's).
// NewSplitVideoDecoder is split video's decoder (its chroma unblurred, as
// NewSplitVideoEncoder's).
func NewSplitVideoDecoder(dec *Decoder) *SplitVideoDecoder {
	dec.ChromaBlur = -1
	return &SplitVideoDecoder{Dec: dec}
}

// Picture is the frame Decode returned last as it is shown: through the
// split RGB stages (babe.Decoder.Picture); its planes stay the
// reference.
func (v *SplitVideoDecoder) Picture() (*image.RGBA, error) { return v.Dec.Picture() }

// PictureNative is Picture as Decoder.PictureNative hands it over: the
// planes (the decoder's own, valid until the next Decode) or the RGBA.
func (v *SplitVideoDecoder) PictureNative() (image.Image, error) { return v.Dec.PictureNative() }

// LastGood is the newest frame decoded (false: none).
func (v *SplitVideoDecoder) LastGood() (uint16, bool) { return newest(v.ring.f) }

// LastMark is the newest mark decoded (false: none), for a round trip
// longer than the frames kept.
func (v *SplitVideoDecoder) LastMark() (uint16, bool) { return newest(v.ring.marks) }

// FrameID is a frame's number (false: not a frame).
func FrameID(data []byte) (uint16, bool) {
	if len(data) < 3 || data[0] != videoKey && data[0]&videoDelta == 0 {
		return 0, false
	}
	return binary.BigEndian.Uint16(data[1:]), true
}

// Decode decodes a frame into its planes (as SplitVideoEncoder.Encode returned
// them, and valid as long); ErrVideoNoRef when its reference is not here.
func (v *SplitVideoDecoder) Decode(data []byte) (w, h int, y, cb, cr []byte, err error) {
	id, ok := FrameID(data)
	if !ok {
		return 0, 0, nil, nil, nil, fmt.Errorf("video: not a frame")
	}
	body := data[3:]
	v.Dec.Ref = [3][]byte{}
	if data[0] != videoKey {
		refID, img, err := unpackDelta(data, v.ring.head)
		if err != nil {
			return 0, 0, nil, nil, nil, err
		}
		if len(img) < bspHeaderSize {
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
	v.Dec.refHalf = data[0] != videoKey && data[0]&videoHalf != 0
	w, h, y, cb, cr, err = v.Dec.decodePlanes(body, v.ring.buf)
	v.Dec.Ref, v.Dec.refHalf = [3][]byte{}, false
	if err != nil {
		return 0, 0, nil, nil, nil, err
	}
	v.ring.put(id, w, h, [3][]byte{y, cb, cr}, body)
	cb, cr = shownChroma(&v.Dec.bspChans, y, cb, cr)
	return w, h, y, cb, cr, nil
}

// shownChroma is the chroma of the planes drawn last in chans as shown: the
// references' half resolution chroma (halfChromaAt) drawn up to the
// luma's (valid until they are drawn again: the decoder's, or the encoder's
// by drawCoded).
func shownChroma(chans *[4]*bspChannel, y, cb, cr []byte) ([]byte, []byte) {
	if len(cb) == len(y) {
		return cb, cr
	}
	plane := func(k int) []byte {
		if ch := chans[k]; ch.sub != 0 {
			return ch.out[:len(y)]
		}
		return chans[k].rec[:len(y)]
	}
	return plane(1), plane(2)
}

// buildSource fills source with the camera's frame as the reference stands
// for it: the frame, its copied pixels the reference's source moved as they
// were copied (the coder's channels, drawCoded) from previous, the
// reference's source.
func (v *SplitVideoEncoder) buildSource(frame *image.YCbCr, source *[3][]byte, previous [3][]byte, key bool) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	switch frame.SubsampleRatio {
	case image.YCbCrSubsampleRatio444:
		// The rows copied whole.
		for py := 0; py < h; py++ {
			yo, co := frame.YOffset(0, py), frame.COffset(0, py)
			copy((*source)[0][py*w:(py+1)*w], frame.Y[yo:yo+w])
			copy((*source)[1][py*w:(py+1)*w], frame.Cb[co:co+w])
			copy((*source)[2][py*w:(py+1)*w], frame.Cr[co:co+w])
		}
	case image.YCbCrSubsampleRatio420, image.YCbCrSubsampleRatio422:
		// The chroma a column of two pixels (and 4:2:0 a row of two).
		for py := 0; py < h; py++ {
			yo, co := frame.YOffset(0, py), frame.COffset(0, py)
			copy((*source)[0][py*w:(py+1)*w], frame.Y[yo:yo+w])
			cbr, crr := frame.Cb[co:], frame.Cr[co:]
			dcb, dcr := (*source)[1][py*w:(py+1)*w], (*source)[2][py*w:(py+1)*w]
			for px := range dcb {
				dcb[px], dcr[px] = cbr[px>>1], crr[px>>1]
			}
		}
	default:
		for py := 0; py < h; py++ {
			for px := 0; px < w; px++ {
				i, ci := py*w+px, frame.COffset(px, py)
				(*source)[0][i], (*source)[1][i], (*source)[2][i] = frame.Y[frame.YOffset(px, py)], frame.Cb[ci], frame.Cr[ci]
			}
		}
	}
	if !key {
		for c := range source {
			ch := v.Enc.bspChans[c] // the coder's (drawCoded)
			if ch == nil || len(previous[c]) != w*h || len(ch.copied) < w*h || len(ch.copyID) < w*h {
				continue
			}
			// By runs of a row copied by one block: a run moved inside the
			// plane without an offset is copied whole.
			for y := 0; y < h; y++ {
				row := y * w
				copied, ids, dst := ch.copied[row:row+w], ch.copyID[row:row+w], (*source)[c][row:row+w]
				for x := 0; x < w; {
					id := ids[x]
					if copied[x] == 0 || id == 0 {
						x++
						continue
					}
					e := x + 1
					for e < w && copied[e] != 0 && ids[e] == id {
						e++
					}
					mv := ch.sourceMV[id-1]
					sy := max(0, min(h-1, y+int(mv[1])))
					src := previous[c][sy*w : sy*w+w]
					if lo, hi := x+int(mv[0]), e+int(mv[0]); mv[2] == 0 && lo >= 0 && hi <= w {
						copy(dst[x:e], src[lo:hi])
					} else {
						for i := x; i < e; i++ {
							dst[i] = byte(max(0, min(255, int(src[max(0, min(w-1, i+int(mv[0])))])+int(mv[2]))))
						}
					}
					x = e
				}
			}
		}
	}
}
