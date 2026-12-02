package babe

import (
	"bytes"
	"encoding/binary"
	"errors"
	"fmt"
	"image"
	"io"
	"math"
	"math/bits"
	"slices"

	"github.com/klauspost/compress/flate"
)

// Video with the block mode (experimental, BabeCam's Block (видео)
// above text cells). A keyframe is a picture of the block mode alone. A
// change frame codes only the tiles (blockTile x blockTile pixels) that
// differ from the frame the decoder shows: a map of the changed tiles (one
// bit a tile, range coded, its context the tiles left and above), then
// those tiles side by side in reading order as one picture of the block
// mode (an atlas as wide as the frame, its spare slots flat grey); the
// other tiles stay as they were. A frame with no changed tile is not sent.
//
// A tile changes when the mean colour difference from the camera pixels
// saved at its last update
// (|dY| + |dCb| + |dCr| a pixel) of one of its 4x4 squares passes the hold (Encoder: the block
// quality's luma step times BlockVideoHold, in tenths; EncodeLadder uses
// BlockVideoChangeThreshold instead), or half of it
// once the tile has stood blockVideoAge frames (a slow change is sent in
// the end).
//
// A changed tile may instead be a copy: the frame shown's pixels shifted by
// up to BlockCopyReach (a moving head) from one of the last
// BlockVideoRefs frames shown, its luma perhaps moved by an offset (the
// exposure), a few bits in the map.
//
// A frame: its type (blockVideoKey or blockVideoChange); a keyframe
// the picture; a change frame the map's length (uvarint), the map (tileMap),
// the atlas (absent when no tile is coded: all copies): a byte (atlasPlain
// or atlasDeflated) and the block picture, as it is or deflated with the
// last atlas as its dictionary. The block picture goes without its magic,
// width and height (atlasStrip: the decoder knows them from the map).
//
// A resync frame (blockVideoResync, Resync): twice the frame number since
// which its tiles changed, plus one when it is anchored (uvarint), then a
// change frame's body. Anchored it is over that frame's picture, kept by both
// sides (BlockVideoHistory), as a change frame is over the one before. Else
// every tile that
// changed after that frame is coded in it, none copied, its map's and
// colours' models and the atlas's dictionary anew, the references for the
// copies after it only the picture it makes: it makes the picture shown
// from any the receiver holds of that frame or later, so a receiver that
// lost frames needs no keyframe, and frames each a resync against the
// newest one acknowledged survive losses.
const (
	blockVideoKey    byte = 'k'
	blockVideoChange byte = 'c'
	blockVideoResync byte = 'r'
	blockTile             = 16
	blockVideoAge         = 8
)

// The copies' coarse search (every other shift) compares every other row
// (call, hold 25: block q12 1.83 -> 1.58 ms a frame, 490 -> 489 B; q50
// 2.75 -> 2.47 ms, 2185 -> 2198 B).

// BlockVideoEdges: a tile beside one that changed is judged by its
// worst 4x4 square too, against the hold times BlockVideoEdges tenths
// (0: not). On the call (hold 25): 0 / 10 / 20 / 40, block q12 462 /
// 417 / 455 / 466 B a frame at 30.06 / 31.20 / 30.59 / 30.10 dB, q26 396 /
// 322 / 376 / 398 B at 30.21 / 31.35 / 30.62 / 30.16 dB; at 10 the tails
// of held tiles behind a moving head gone by eye (the tiles beside the
// motion go as copies early instead of standing until they cost a coded
// tile).
var BlockVideoEdges = 10

// BlockVideoGain: a changed tile with no copy is coded only when the
// picture shown is now further from the camera's than just after the
// tile's last sending by this many tenths (0: always).
var BlockVideoGain = 15

// BlockVideoMoving: a tile changed since the camera's frame before by over
// this many tenths of the limit is moving now, and BlockVideoGain does not
// hold it.
var BlockVideoMoving = 5

// BlockVideoRefresh, BlockVideoStill, BlockVideoRefreshGain: a frame with no
// other tile coded codes again at most BlockVideoRefresh of the rough
// tiles (a keyframe's, and those that moved, by the still floor, since their
// last refresh) standing still BlockVideoStill frames whose difference from
// the camera is over BlockVideoRefreshGain tenths of what their last refresh
// left.
var (
	BlockVideoRefresh     = 4
	BlockVideoStill       = 3
	BlockVideoRefreshGain = 18
	// BlockVideoRefreshBelow, BlockVideoRefreshBoost: EncodeLadder refreshes
	// below this video quality only (above it the quality is fine as it
	// is: call3 q50 72 -> 112 B a frame for +0.34 dB), at the block quality
	// raised by BlockVideoRefreshBoost at q0, falling to none at it (at q0
	// a refresh at the same quality gave the same coarse tile).
	BlockVideoRefreshBelow = 50
	BlockVideoRefreshBoost = 30
	// BlockVideoRefreshFrom: a tile this near the camera (a pixel's |dY| +
	// |dCb| + |dCr|) or nearer is not refreshed at a raised quality.
	BlockVideoRefreshFrom = 11
)

// BlockVideoHold is the change frames' hold in tenths of the luma step.
// On the call at block q26 (BabeCam's Block q50, a picture alone 4409
// B a frame): 10 took 3424 B a frame, 25 778 B, 40 487 B (with copies).
var BlockVideoHold = 25

// BlockVideoStats adds up the change frames' parts: tiles sent, the
// maps' bytes, the atlases' bytes.
var BlockVideoStats struct{ Frames, Tiles, Copies, Map, Atlas int }

// BlockVideoQuiet: with no tile moving, only every this many frames are
// decided (the others send nothing); 0 or 1: each.
var BlockVideoQuiet = 3

// BlockVideoMoveRun: a tile left coarse by a motion is refreshed only when
// it has moved this many frames in a row (a small stir refreshes nothing;
// as split video's SplitVideoMoveRun).
var BlockVideoMoveRun = 3

// BlockVideoLimitTest (0: off; for tests) is the change limit Encode
// takes (a tile's summed |dY| + |dCb| + |dCr|, as ladderLimit).
var BlockVideoLimitTest = 0

// BlockVideoStillFloor: the change limit (a pixel's mean |dY| + |dCb| +
// |dCr|) is at least this for a tile not moving, and motion is told
// against at least it (at q70-q80 the limit 2-4 let a still beard's noise
// through as motion and change), up to the ladder's
// BlockVideoStillFloorTo; above it BlockVideoStillFloorTop, at q100 none
// (the top exact: there 4 lost 2 dB at the same bytes, 6 lost 1-3 dB
// from q85 up).
var (
	BlockVideoStillFloor    = 6
	BlockVideoStillFloorTo  = 80
	BlockVideoStillFloorTop = 4
)

// BlockCopyLog (nil: off; for tests) is told each copy search's outcome:
// stage 0 none found, 1 the newest decoded frame, 3 the camera's frames;
// the reference and the luma offset; the newest decoded frame's best error
// (-1: not searched) and the limit.
var BlockCopyLog func(stage, ref, off, e0, limit int)

// BlockTileLog (nil: off; for tests) is told each tile a change frame
// sends: its index, a copy or coded, the frames it has stood still, moving
// now, its difference from the camera before (as the limit's), the limit,
// sent by a refresh.
var BlockTileLog func(i int, copied bool, still int, moving bool, diff, limit int, refresh bool)

// BlockPartStats (nil: off; for tests) adds up the block pictures' parts:
// each channel's five streams as packed (sizes, types, masks, first and
// second values), the chat mode's luma picture and colour part, and the
// palette method's streams' headers.
var BlockPartStats *struct {
	Streams              [3][5]int
	ChatLuma, ChatColour int
	PalHead, PalStreams  int // the palette method's streams: their headers' bytes, how many
}

// A changed tile may be the frame shown's pixels shifted by up to
// BlockCopyReach (a moving head) instead of coded. On the call at block
// q26 (reach 3): hold 25 1356 -> 778 B a frame, hold 40 910 -> 487 B (29
// and 19 tiles a frame copied).

// Tried and dropped: a copy that misses with its difference (+128) coded
// in the atlas, when the miss was less than the tile's own detail: more
// bytes (call, hold 25: block q12 759 -> 897 B a frame, q26 589 -> 823
// B), the differences no cheaper to the block mode than the tiles.

// Tried and dropped too: a copy's shift as a bit for its neighbour's (the
// copy left's or above's), with the encoder taking the neighbour's shift
// when it passes: the map 3-5 B smaller, the atlas as much larger (call,
// block q12 and q26, hold 25 and 40: 758 -> 757, 588 -> 587, 295 -> 305
// B a frame); alone (the best shift each) the neighbours' shifts differ.

// Tried and dropped: the atlas as the frame's rows (the rows with a coded
// tile, each tile across where it is, the gaps flat grey): 25-40% more
// bytes (call, hold 25: block q12 758 -> 1033 B a frame, q26 588 -> 765,
// q50 3535 -> 4439), the grey costing more than the neighbours save.

// Tiles of 8 and 32 tried (call, hold 25 and 40, block q12 and q26): 32
// fewer bytes (q12 hold 25 758 -> 616 B a frame) but as much worse, as a
// higher hold (16 gave the same quality in about 500 B); 8 more bytes for
// more quality, at equal quality about as 16 (the map four times longer).

// Tried and dropped: the camera's frames smoothed in time before the
// comparison and the atlas (a pixel within 6-16 of the smoothed one moving
// a quarter of the way): 0-3% fewer bytes for twice the coding time.

// BlockCopyReach is the farthest a copied tile's pixels come from (the
// same on both sides: a shift is coded in blockShiftBits bits).
// On the call at block q26 (hold 25 / 40, the search every other shift
// then around the best): 3 665 / 383 B a frame, 7 588 / 295 B (as all 225
// shifts: 579 / 294 B, twice the time), 10 584 / 287 B.
var BlockCopyReach = 7

// A copy's shift is in quarter pixels (shiftUnit of them a step: 4 / the
// BlockVideoSub steps a pixel); the map codes shift/shiftUnit, from
// -shiftReach() to shiftReach().
func shiftUnit() int { return 4 / BlockVideoSub }

func shiftReach() int { return 4 * BlockCopyReach / shiftUnit() }

func blockShiftBits() int { return bits.Len(uint(2 * shiftReach())) }

// BlockVideoSub is a copy's steps a pixel: 1 whole pixels, 2 half, 4
// quarter (the pixels around weighted by nearness). On the call (hold 25 /
// 40): 1 -> 2, block q12 716 / 269 -> 490 / 222 B a frame, q26 531 / 270
// -> 424 / 212, q50 3348 / 975 -> 2185 / 745, the quality 0.1-0.6 dB higher
// (the mean takes some noise); 2 -> 4 q12 and q26 within 1%, q50 2185 / 745
// -> 2040 / 735, the coding 15-25% longer.
// With BlockVideoGain a tile stands as copies longer, copied again and
// again: half pixels then blurred it more each time (the user: "muddy
// blocks, not ours"); whole pixels move the decoder's own. Half pixels again
// since 2026-11-30: muddier, but the traffic less; quarters since
// 2026-12-01 (the user's choice).
var BlockVideoSub = 4

// BlockVideoSubFrom: below this video quality a copy is searched by whole pixels
// only (as split's below SplitVideoHalfFrom): a tile copied by parts of a pixel
// again and again blurs, a breathing picture turned soft.
var BlockVideoSubFrom = 20

// subAt is plane (w wide) at x + hx/4, y + hy/4 (hx, hy in quarter pixels),
// times 16 when round is false.
func subAt(plane []byte, w, x, y, hx, hy int, round bool) int {
	ix, iy := x+hx>>2, y+hy>>2
	fx, fy := hx&3, hy&3
	i := iy*w + ix
	if fx == 0 && fy == 0 {
		if round {
			return int(plane[i])
		}
		return 16 * int(plane[i])
	}
	bx, by := min(fx, 1), min(fy, 1)
	v := (4-fx)*(4-fy)*int(plane[i]) + fx*(4-fy)*int(plane[i+bx]) +
		(4-fx)*fy*int(plane[i+by*w]) + fx*fy*int(plane[i+by*w+bx])
	if round {
		return (v + 8) >> 4
	}
	return v
}

// subRow is subAt (rounded) for len(dst) pixels of row y from x0 on.
func subRow(dst, plane []byte, w, x0, y, hx, hy int) {
	ix, iy, fx, fy := hx>>2, hy>>2, hx&3, hy&3
	r := (y+iy)*w + x0 + ix
	n := len(dst)
	if fx == 0 && fy == 0 {
		copy(dst, plane[r:r+n])
		return
	}
	bx, by := min(fx, 1), min(fy, 1)
	w00, w01, w10, w11 := (4-fx)*(4-fy), fx*(4-fy), (4-fx)*fy, fx*fy
	a, b := plane[r:][:n], plane[r+bx:][:n]
	c, e := plane[r+by*w:][:n], plane[r+by*w+bx:][:n]
	for k := range dst {
		dst[k] = byte((w00*int(a[k]) + w01*int(b[k]) + w10*int(c[k]) + w11*int(e[k]) + 8) >> 4)
	}
}

// copyInside: a copy shifted by hx, hy (quarter pixels) of the rectangle
// x0-x1, y0-y1 takes pixels of a w x h frame only.
func copyInside(x0, y0, x1, y1, hx, hy, w, h int) bool {
	return x0+hx>>2 >= 0 && y0+hy>>2 >= 0 && x1-1+hx>>2+min(hx&3, 1) < w && y1-1+hy>>2+min(hy&3, 1) < h
}

// BlockVideoDict: the atlas is deflated with the atlas before as its
// dictionary when that is smaller (the block picture's header and
// tables, much the same each frame). On the call at block q26: hold 25
// 779 -> 653 B a frame, hold 40 488 -> 374 B.
var BlockVideoDict = true

// BlockVideoEncoder codes frames as the block mode's video.
type BlockVideoEncoder struct {
	// Hold, when set, stands for BlockVideoHold; Drop codes the change
	// frames' tiles that many block qualities below the keyframe's (motion
	// hides the detail; a tile standing is sent again in the end by its
	// age). EncodeLadder sets both, but uses its own change threshold.
	Hold, Drop int
	// DisableSubtiles keeps 16x16 tiles for compatibility or comparison.
	DisableSubtiles bool
	// Chat codes the pictures (keyframes, atlases) as a shape and two
	// colours a block (block_chat.go); EncodeLadder only below
	// BlockVideoChatBelow.
	Chat        bool
	Enc         *Encoder
	dec         BlockVideoDecoder // what the receiver shows
	source      videoPlanes       // camera pixels at each tile's last update
	sourceRefs  []videoPlanes     // source pixels corresponding to decoded references
	forceKey    bool
	ladderLimit int      // per-tile difference limit, set during EncodeLadder
	age         []uint16 // frames each tile has stood
	subAge      []uint16 // ages before choosing the 16x16 tiles
	tiles       tileMap
	moved       []bool // this frame's tiles that changed
	// after: each tile's difference from the camera's just after it was
	// last sent (the shown against the frame, BlockVideoGain's).
	after []int
	// camera: the camera's frame before (keepCamera); moving: this frame's
	// tiles changed since it (BlockVideoMoving).
	camera videoPlanes
	moving []bool
	// chatModels: the chat colours' models, carried from atlas to atlas
	// (anew at each keyframe, as the receiver's).
	chatModels *chatModels
	det        *image.YCbCr // the change decisions' frame (detection)
	// best: each tile's difference from the camera (denoised) just after it
	// was last coded at the frame's full quality; rough: since then coded
	// below it or copied; still: the frames it has not moved; refreshes: a
	// scratch.
	best  []int
	rough []bool
	still []uint16
	run   []uint16 // the frames in a row it has moved (BlockVideoMoveRun)
	// stillFloor: EncodeLadder's BlockVideoStillFloor (0: none).
	stillFloor int
	refreshes  [][2]int
	// storeOn: the tile store looked in (EncodeLadder: below
	// BlockVideoStoreBelow).
	storeOn bool
	// refreshQ, refreshOff: the refresh's block quality and whether none
	// (EncodeLadder's; Encode alone: at its quality).
	refreshQ   int
	refreshOff bool
	// NoRefresh: no refresh after a motion (BabeCam's comparison).
	NoRefresh bool

	// quiet: the frames since one with a tile moving (BlockVideoQuiet).
	quiet int
	// debt: the tiles last updated by a copy that missed by more than the
	// limit (taken as better than holding). Such a tile is coded once it
	// stands still (not moved): a loose copy stands only until the exact
	// tile comes, and while the tile moves copies follow it cheaply. A copy
	// within the limit is as exact as the video goes (half the limit put the
	// camera's noise in debt: call3 q10 43 -> 100 B a frame).
	debt  []bool
	near  []bool
	atlas *image.YCbCr
	// The frames' numbers (each frame made, from 1), the last keyframe's,
	// each tile's last change's (Resync), and a resync asked for (-1:
	// none).
	frameNo, keyNo uint32
	changedAt      []uint32
	resync         int64
	sources        []numberedPlanes // the camera's pixels by frame, as the decoder's history (an anchored resync's)
	flate          videoFlate
}

// NewBlockVideoEncoder codes with enc (the block mode: its ladder off).
func NewBlockVideoEncoder(enc *Encoder) *BlockVideoEncoder {
	enc.palCarry = &palCarry{}
	v := &BlockVideoEncoder{Enc: enc, dec: BlockVideoDecoder{Dec: NewDecoder(), coder: true}, resync: -1}
	v.dec.Dec.palCarry = &palCarry{}
	return v
}

// UseAdaptivePalette codes the masks by a palette learnt from the stream
// (block_palette.go): the decoder of what is sent learns it, the coder
// takes it; the receiver's decoder (BlockVideoDecoder.UseAdaptivePalette)
// learns the same.
func (v *BlockVideoEncoder) UseAdaptivePalette() {
	p := NewAdaptivePalette()
	v.dec.Dec.Palette, v.Enc.Palette = p, p
}

// UseAdaptivePalette learns the palette the coder codes with
// (BlockVideoEncoder.UseAdaptivePalette).
func (d *BlockVideoDecoder) UseAdaptivePalette() { d.Dec.Palette = NewAdaptivePalette() }

// ForceKeyframe makes the next frame a keyframe.
func (v *BlockVideoEncoder) ForceKeyframe() { v.forceKey = true }

// Resync makes the next frame a resync from frame since (the receiver holds
// it or a later one; FrameNumber's numbers): a keyframe when it holds no
// keyframe as late as the last.
func (v *BlockVideoEncoder) Resync(since uint32) { v.resync = int64(since) }

// FrameNumber is the number of the last frame made (from 1; 0: none).
func (v *BlockVideoEncoder) FrameNumber() uint32 { return v.frameNo }

// BlockVideoResyncSince is a resync frame's frame since which it codes the
// tiles (false: not a resync frame), behind the palette's header too.
func BlockVideoResyncSince(frame []byte) (uint32, bool) {
	if len(frame) > 0 && frame[0]&palHead == palHead {
		if frame[0]&palResync == 0 {
			return 0, false
		}
		_, _, _, _, _, inner, err := syncHeader(frame, 0)
		if err != nil {
			return 0, false
		}
		frame = inner
	}
	if len(frame) < 2 || frame[0] != blockVideoResync {
		return 0, false
	}
	n, k := binary.Uvarint(frame[1:])
	return uint32(n >> 1), k > 0 && n>>1 < 1<<32
}

// Shown is the frame the receiver shows after the last frame coded.
func (v *BlockVideoEncoder) Shown() *image.RGBA { return v.dec.Picture() }

// Encode codes frame at the block mode's quality q (15-99); nil: nothing
// changed, nothing to send.
func (v *BlockVideoEncoder) Encode(frame *image.YCbCr, q int) ([]byte, error) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	d := &v.dec
	// The change decisions' camera frame: denoised (BlockVideoDenoise); the
	// coding, the copies and the cost rule keep the camera's own.
	det := v.detection(frame)
	synced := v.Enc.Palette != nil && v.Enc.Palette.sync.on
	if synced {
		// The frames the receiver acknowledged learnt from, in order
		// (block_palette_ack.go).
		v.Enc.Palette.advance()
	}
	resync := v.resync
	v.resync = -1
	if resync >= 0 && uint32(resync) < v.keyNo {
		v.forceKey = true // the receiver holds no keyframe as late as the last
	}
	if v.forceKey || d.y == nil || d.w != w || d.h != h {
		v.forceKey = false
		if v.Enc.Palette != nil && !synced {
			v.Enc.Palette.Reset()
		}
		var out []byte
		v.chatModels = nil           // a keyframe: the chat colours' models anew (the receiver's too)
		v.Enc.palCarry = &palCarry{} // and the palette streams' models
		if v.Chat {
			luma, colour, err := v.encodeChat(frame, q)
			if err != nil {
				return nil, err
			}
			out = binary.AppendUvarint([]byte{blockVideoChatKey}, uint64(len(luma)))
			out = append(append(out, luma...), colour...)
		} else {
			b, err := v.Enc.encodeOwn(frame, q, false)
			if err != nil {
				return nil, err
			}
			out = append([]byte{blockVideoKey}, b...)
		}
		if synced {
			var err error
			if out, err = v.Enc.Palette.wrap(out); err != nil {
				return nil, err
			}
		}
		if err := d.Decode(out); err != nil {
			return nil, err
		}
		v.tiles.restart() // the maps before: none after a keyframe
		v.age = make([]uint16, d.tilesW*d.tilesH)
		v.debt = make([]bool, d.tilesW*d.tilesH)
		v.after = make([]int, d.tilesW*d.tilesH)
		v.best = make([]int, d.tilesW*d.tilesH)
		v.rough = make([]bool, d.tilesW*d.tilesH)
		v.still = make([]uint16, d.tilesW*d.tilesH)
		v.run = make([]uint16, d.tilesW*d.tilesH)
		for i := range v.after {
			v.rough[i] = true // a keyframe's tiles refined too
			v.after[i] = d.tileMean(frame, i%d.tilesW, i/d.tilesW, 0, 0)
			v.best[i] = 0 // not refined yet
		}
		v.frameNo++
		v.keyNo = v.frameNo
		v.changedAt = make([]uint32, d.tilesW*d.tilesH)
		for i := range v.changedAt {
			v.changedAt[i] = v.frameNo
		}
		v.keepCamera(det)
		v.source.y = grow(v.source.y, w*h)
		v.source.cb = grow(v.source.cb, w*h)
		v.source.cr = grow(v.source.cr, w*h)
		v.saveSource(det, 0, 0, w, h)
		v.sourceRefs = v.sourceRefs[:0]
		v.pushSourceRef()
		v.keepSource()
		return out, nil
	}
	tw, th := d.tilesW, d.tilesH
	// A resync with its frame's picture kept on both sides is coded over that
	// picture, as a change frame over the one before (anchored).
	anchored := false
	if resync >= 0 {
		if a, src := d.history(uint32(resync)), v.sourceAt(uint32(resync)); a != nil && src != nil {
			anchored = true
			d.rebase(a)
			copy(v.source.y, src.y)
			copy(v.source.cb, src.cb)
			copy(v.source.cr, src.cr)
			v.sourceRefs = append(v.sourceRefs[:0], videoPlanes{append([]byte(nil), src.y...), append([]byte(nil), src.cb...), append([]byte(nil), src.cr...)})
		}
	}
	plain := resync < 0 || anchored
	v.tiles.resize(tw * th)
	hold := BlockVideoHold
	if v.Hold > 0 {
		hold = v.Hold
	}
	// A very coarse quantizer must not make motion detection equally coarse:
	// otherwise q0 tolerates a 160-level combined colour error per pixel.
	// Keep the coding quality intact and cap only the comparison threshold.
	comparisonStep := min(blockScale(q).YStep, 4)
	limit := comparisonStep * hold * 16 / 10 * (blockTile * blockTile / 16)
	if v.ladderLimit > 0 {
		limit = v.ladderLimit
	}
	if BlockVideoLimitTest > 0 {
		limit = BlockVideoLimitTest
	}
	// Over an older picture no more leave than the floor: it would show that
	// picture's.
	if anchored && BlockVideoAnchorLimit > 0 {
		limit = min(limit, BlockVideoAnchorLimit*blockTile*blockTile)
	}
	// The limit's floor for still tiles and for telling motion
	// (BlockVideoStillFloor): the camera's noise on a fine texture.
	still := v.stillFloor * blockTile * blockTile
	// Which tiles changed against the camera pixels at their last update:
	// by their mean; and beside a tile that changed (a
	// moving head's edge), also by their worst 4x4 square (an edge that
	// moved a pixel or two, which the mean hides: tails of held tiles).
	if len(v.moved) != tw*th {
		v.moved = make([]bool, tw*th)
	}
	// The tiles moving now: changed since the camera's frame before by over
	// BlockVideoMoving of the limit (BlockVideoGain spares them: a moving
	// tile is coded at once, the quality comes back fast).
	if len(v.moving) != tw*th {
		v.moving = make([]bool, tw*th)
	}
	for i := range v.moving {
		v.moving[i] = len(v.camera.y) != w*h || d.tileMeanOff(&v.camera, det, i%tw, i/tw, 0, 0, 0)*10 > max(limit, still)*BlockVideoMoving
		// The refresh's motion is told by the floor alone (the limit of a low
		// quality, 30 a pixel, saw none in a face that talks).
		stirs := v.moving[i]
		if still > 0 && len(v.camera.y) == w*h {
			stirs = d.tileMeanOff(&v.camera, det, i%tw, i/tw, 0, 0, 0)*10 > still*BlockVideoMoving
		}
		if stirs && int(v.run[i])+1 >= BlockVideoMoveRun {
			v.rough[i] = true // refreshed once it stops
		}
		if stirs {
			v.still[i] = 0
			if v.run[i] < 1<<15 {
				v.run[i]++
			}
		} else {
			v.run[i] = 0
			if v.still[i] < 1<<15 {
				v.still[i]++
			}
		}
	}
	v.keepCamera(det)
	// A quiet frame (no tile moving) decides only every BlockVideoQuiet-th:
	// the noise's small changes of still tiles gathered into one packet.
	if BlockVideoQuiet > 1 && resync < 0 {
		if slices.Contains(v.moving, true) {
			v.quiet = 0
		} else if v.quiet++; v.quiet%BlockVideoQuiet != 0 {
			return nil, nil
		}
	}
	for i := range v.moved {
		l := limit
		if !v.moving[i] {
			l = max(l, still) // a still tile: not again for its noise
		}
		if v.age[i] >= blockVideoAge {
			l /= 2
		}
		v.moved[i] = d.tileMeanOff(&v.source, det, i%tw, i/tw, 0, 0, 0) > l
	}
	if BlockVideoEdges > 0 {
		sq := limit * 16 / (blockTile * blockTile) * BlockVideoEdges / 10 // a 4x4 square's
		near := append(v.near[:0], v.moved...)
		v.near = near
		for i, m := range near {
			if m {
				continue
			}
			x, y := i%tw, i/tw
			if (x > 0 && near[i-1]) || (x+1 < tw && near[i+1]) || (y > 0 && near[i-tw]) || (y+1 < th && near[i+tw]) {
				v.moved[i] = d.worstSquare(det, &v.source, x, y) > sq
			}
		}
	}
	coded, copies := 0, 0
	// A resync's copies: from frame resync's picture when kept (both sides
	// keep it then: BlockVideoHistory), any shift within the limit.
	var anchor *videoPlanes
	if !plain {
		anchor = d.history(uint32(resync))
	}
	anchorCopy := func(tx, ty, l int) (int, int, bool) {
		dx, dy, ok := d.bestCopy(anchor, frame, tx, ty, l, false)
		return dx, dy, ok && d.tileMeanOff(anchor, frame, tx, ty, dx, dy, 0) <= l
	}
	v.subAge = append(v.subAge[:0], v.age...)
	for ty := 0; ty < th; ty++ {
		for tx := 0; tx < tw; tx++ {
			i := ty*tw + tx
			l := limit
			if v.age[i] >= blockVideoAge {
				l /= 2
			}
			v.tiles.mode[i] = tileKeep
			switch {
			case !v.moved[i] && v.debt[i]:
				// Still now, but shown as a copy that missed: the exact tile.
				v.debt[i] = false
			case !v.moved[i]:
				if v.age[i] < 1<<15 {
					v.age[i]++
				}
				continue
			default:
				// The frame shown (not itself unshifted); the older frames
				// by the camera's below (searched among the decoded ones
				// too they gave 2% of the copies for a fifth of the time).
				var dx, dy, off, ref int
				ok := false
				e0, stage := -1, 0 // BlockCopyLog's
				if len(d.refs) > 0 && plain {
					p := &d.refs[0]
					dx, dy, ok = d.bestCopy(p, frame, tx, ty, l, true)
					if BlockCopyLog != nil {
						e0 = d.tileMeanOff(p, frame, tx, ty, dx, dy, 0)
					}
					if !ok && BlockVideoOffsets {
						// The exposure changed: the best copy, or the tile
						// in place, with its luma moved.
						for _, s := range [][2]int{{dx, dy}, {0, 0}} {
							if o := d.lumaOffset(p, frame, tx, ty, s[0], s[1]); o != 0 && d.tileMeanOff(p, frame, tx, ty, s[0], s[1], o) <= l {
								dx, dy, off, ok = s[0], s[1], o, true
								break
							}
						}
					}
					if ok {
						stage = 1
					}
				}
				if !ok && plain {
					// A decoded reference can miss a match because of quantization.
					// Search camera references, then check the actual copy error.
					held := d.tileMean(frame, tx, ty, 0, 0)
					for r := range d.refs {
						if r >= len(v.sourceRefs) {
							break
						}
						sx, sy, match := d.bestCopy(&v.sourceRefs[r], frame, tx, ty, l, r == 0)
						if match && d.tileMeanOff(&d.refs[r], frame, tx, ty, sx, sy, 0)*10 <= held*9 {
							dx, dy, off, ref, ok = sx, sy, 0, r, true
							break
						}
						if BlockVideoOffsets {
							// Split also tries copies with a brightness correction.
							// Find the match on camera pixels, then compute and
							// validate the correction on the decoded reference.
							for _, s := range [2][2]int{{sx, sy}, {0, 0}} {
								so := d.lumaOffset(&v.sourceRefs[r], frame, tx, ty, s[0], s[1])
								if d.tileMeanOff(&v.sourceRefs[r], frame, tx, ty, s[0], s[1], so) > l {
									continue
								}
								o := d.lumaOffset(&d.refs[r], frame, tx, ty, s[0], s[1])
								if r == 0 && s[0] == 0 && s[1] == 0 && o == 0 {
									continue
								}
								if d.tileMeanOff(&d.refs[r], frame, tx, ty, s[0], s[1], o)*10 <= held*9 {
									dx, dy, off, ref, ok = s[0], s[1], o, r, true
									break
								}
							}
							if ok {
								break
							}
						}
					}
				}
				if anchor != nil {
					dx, dy, ok = anchorCopy(tx, ty, l)
					off, ref = 0, 0
				}
				// The neighbour's copy when hardly worse than the best found
				// (BlockVideoCopyTolerance): a moving head's tiles then copy
				// alike, the map coding each in a bit (tileMap.near).
				if ok && BlockVideoCopyTolerance > 0 && plain {
					if j, _ := v.tiles.near(i, tw); j >= 0 && int(v.tiles.ref[j]) < len(d.refs) {
						sx, sy, so, sr := int(v.tiles.shift[j][0]), int(v.tiles.shift[j][1]), int(v.tiles.off[j]), int(v.tiles.ref[j])
						x0, y0 := tx*blockTile, ty*blockTile
						if (sx != dx || sy != dy || so != off || sr != ref) && copyInside(x0, y0, min(w, x0+blockTile), min(h, y0+blockTile), sx, sy, w, h) {
							eb := d.tileMeanOff(&d.refs[ref], frame, tx, ty, dx, dy, off)
							ej := d.tileMeanOff(&d.refs[sr], frame, tx, ty, sx, sy, so)
							if ej <= l && ej*100 <= eb*(100+BlockVideoCopyTolerance) {
								dx, dy, off, ref = sx, sy, so, sr
							}
						}
					}
				}
				if BlockCopyLog != nil {
					if ok && stage == 0 {
						stage = 3 // from the camera's references
					}
					BlockCopyLog(stage, ref, off, e0, l)
				}
				if ok {
					v.tiles.mode[i], v.tiles.shift[i], v.tiles.off[i], v.tiles.ref[i] = tileCopy, [2]int8{int8(dx), int8(dy)}, int8(off), byte(ref)
					src := anchor
					if src == nil {
						src = &d.refs[ref]
					}
					v.debt[i] = d.tileMeanOff(src, frame, tx, ty, dx, dy, off) > l
					copies++
					v.age[i] = 0
					continue
				}
			}
			// Coded again it would come about as near as it came after its
			// last sending (v.after: the coding's own error for this tile
			// at this quality): only when it is now further by
			// BlockVideoGain (as a codec's mode chosen by cost: a drift that
			// crossed the limit does not buy a tile that is no nearer).
			if BlockVideoGain > 0 && !v.moving[i] && d.tileMean(frame, tx, ty, 0, 0)*10 < v.after[i]*BlockVideoGain {
				if v.age[i] < 1<<15 {
					v.age[i]++
				}
				continue
			}
			if v.storeOn && resync < 0 && len(d.store) > 0 {
				// A tile shown before, within the limit: its index.
				if j, ok := d.storeFind(frame, tx, ty, l); ok {
					v.tiles.mode[i], v.tiles.store[i] = tileStore, uint16(j)
					v.debt[i] = false
					v.age[i] = 0
					copies++
					continue
				}
			}
			v.tiles.mode[i] = tileCode
			v.debt[i] = false
			coded++
			v.age[i] = 0
		}
	}
	// A refresh (no other tile coded this frame), once after a motion: the
	// rough tiles (copied or coded below the frame's quality while moving)
	// standing still BlockVideoStill frames and further from the camera than
	// at the full quality by BlockVideoRefreshGain are coded again at the
	// full quality, at most BlockVideoRefresh a frame, the worst first; one
	// near enough is let be. Either way not again until it moves (refreshed
	// over and over, the still call3 went 26 -> 59 B a frame at q30).
	refresh := false
	boost := v.refreshQ > q // a refresh above the quality: not refined by the frame's own
	if coded == 0 && resync < 0 && BlockVideoRefresh > 0 && !v.refreshOff && !v.NoRefresh {
		v.refreshes = v.refreshes[:0]
		for i, m := range v.tiles.mode {
			if m != tileKeep || !v.rough[i] || int(v.still[i]) < BlockVideoStill {
				continue
			}
			e := d.tileMean(det, i%tw, i/tw, 0, 0)
			if e*10 > v.best[i]*BlockVideoRefreshGain && (!boost || e > BlockVideoRefreshFrom*blockTile*blockTile) {
				v.refreshes = append(v.refreshes, [2]int{i, e})
			} else {
				v.rough[i] = false // near enough as it stopped: not refreshed, not looked at again
			}
		}
		slices.SortFunc(v.refreshes, func(a, b [2]int) int { return b[1] - a[1] })
		for _, r := range v.refreshes[:min(len(v.refreshes), BlockVideoRefresh)] {
			v.tiles.mode[r[0]] = tileCode
			v.debt[r[0]] = false
			v.age[r[0]] = 0
			coded++
			refresh = true
		}
	}
	if !plain {
		// Every tile changed since that frame coded (the receiver may hold
		// any frame from it on), none copied.
		for i, at := range v.changedAt {
			if at > uint32(resync) && v.tiles.mode[i] == tileKeep {
				if anchor != nil {
					if dx, dy, ok := anchorCopy(i%tw, i/tw, limit); ok {
						v.tiles.mode[i], v.tiles.shift[i], v.tiles.off[i], v.tiles.ref[i] = tileCopy, [2]int8{int8(dx), int8(dy)}, 0, 0
						v.debt[i] = false
						v.age[i] = 0
						copies++
						continue
					}
				}
				v.tiles.mode[i] = tileCode
				v.debt[i] = false
				v.age[i] = 0
				coded++
			}
		}
	}
	if BlockTileLog != nil {
		for i, mode := range v.tiles.mode {
			if mode != tileKeep {
				BlockTileLog(i, mode == tileCopy, int(v.still[i]), v.moving[i], d.tileMean(det, i%tw, i/tw, 0, 0), limit, refresh)
			}
		}
	}
	if coded+copies == 0 && resync < 0 {
		return nil, nil
	}
	out := []byte{blockVideoChange}
	if resync >= 0 {
		// Anew: the map's and the colours' models, the atlas's dictionary
		// (the receiver's may be another's).
		out = binary.AppendUvarint([]byte{blockVideoResync}, uint64(resync)<<1|uint64(b2u(anchored)))
		v.tiles.restart()
		v.chatModels = nil
		v.Enc.palCarry = &palCarry{}
	}
	var subtiles map[int]videoSubtiles
	if !v.DisableSubtiles && resync < 0 {
		subtiles = v.refineSubtiles(frame, limit, v.subAge)
	}
	if len(subtiles) > 0 {
		out[0] = blockVideoSubtiles
	}
	lastAtlas := d.lastAtlas
	if resync >= 0 {
		lastAtlas = nil
	}
	m := v.tiles.encode(tw)
	out = binary.AppendUvarint(out, uint64(len(m)))
	out = append(out, m...)
	if len(subtiles) > 0 {
		sub := encodeSubtiles(subtiles, v.tiles.mode)
		out = binary.AppendUvarint(out, uint64(len(sub)))
		out = append(out, sub...)
	}
	var b []byte
	hasAtlas := coded > 0 && (len(subtiles) == 0 || countSubtileCodes(v.tiles.mode, subtiles) > 0)
	if hasAtlas {
		if len(subtiles) > 0 {
			v.atlas = makeSubtileAtlas(v.atlas, frame, v.tiles.mode, subtiles, tw, w, h)
		} else {
			v.atlas = makeAtlas(v.atlas, frame, v.tiles.mode, tw, w, h)
		}
		var err error
		var colour []byte
		aq := max(0, q-v.Drop) // the atlas' quality: the frame's on a refresh, or the ladder's raised one
		if refresh {
			aq = max(q, v.refreshQ)
		}
		if v.Chat {
			if b, colour, err = v.encodeChat(v.atlas, aq); err != nil {
				return nil, err
			}
		} else if b, err = v.Enc.encodeOwn(v.atlas, aq, false); err != nil {
			return nil, err
		}
		aw, ah := atlasDims(v.tiles.mode, subtiles, tw)
		if b, err = atlasStrip(b, aw, ah); err != nil {
			return nil, err
		}
		plain, deflated := atlasPlain, atlasDeflated
		if v.Chat {
			plain, deflated = atlasChatPlain, atlasChatDeflated
		}
		code, part := plain, b
		if z := v.flate.deflateDict(b, lastAtlas); BlockVideoDict && len(lastAtlas) > 0 && len(z) < len(b) {
			code, part = deflated, z
		}
		out = append(out, code)
		if v.Chat {
			// The luma's length, then after it the colour part.
			out = binary.AppendUvarint(out, uint64(len(part)))
		}
		out = append(out, part...)
		out = append(out, colour...)
		b = append(part, colour...)
	}
	st := &BlockVideoStats
	st.Frames, st.Tiles, st.Copies, st.Map, st.Atlas = st.Frames+1, st.Tiles+coded, st.Copies+copies, st.Map+len(m), st.Atlas+len(b)
	if synced {
		var err error
		if out, err = v.Enc.Palette.wrap(out); err != nil {
			return nil, err
		}
	}
	if err := d.Decode(out); err != nil {
		return nil, err
	}
	v.frameNo++
	if anchored {
		// What changed since that frame is as it was then, or coded now.
		for i, at := range v.changedAt {
			if at > uint32(resync) {
				v.changedAt[i] = v.frameNo
			}
		}
	}
	if resync >= 0 {
		v.sourceRefs = v.sourceRefs[:0] // as the receiver's references: the picture alone
	}
	for i, mode := range v.tiles.mode {
		if mode != tileKeep {
			v.changedAt[i] = v.frameNo
			v.after[i] = d.tileMean(frame, i%tw, i/tw, 0, 0)
			if mode == tileCode && (refresh || v.Drop == 0 && !boost) {
				v.best[i], v.rough[i] = d.tileMean(det, i%tw, i/tw, 0, 0), false
			}
			x, y := (i%tw)*blockTile, (i/tw)*blockTile
			if s, ok := subtiles[i]; ok {
				for j := range 4 {
					if s[j].mode != tileKeep {
						sx, sy := x+(j%2)*8, y+(j/2)*8
						v.saveSource(det, sx, sy, sx+8, sy+8)
					}
				}
			} else {
				v.saveSource(det, x, y, min(w, x+blockTile), min(h, y+blockTile))
			}
		}
	}
	v.pushSourceRef()
	v.keepSource()
	return out, nil
}

// keepSource keeps the camera's pixels of the frame just made, as the decoder
// its picture (keepHistory).
func (v *BlockVideoEncoder) keepSource() {
	if BlockVideoHistory <= 0 {
		return
	}
	var e numberedPlanes
	if len(v.sources) >= BlockVideoHistory {
		e = v.sources[0] // its buffers again
		v.sources = append(v.sources[:0], v.sources[1:]...)
	}
	e.num = v.frameNo
	e.p.y, e.p.cb, e.p.cr = append(e.p.y[:0], v.source.y...), append(e.p.cb[:0], v.source.cb...), append(e.p.cr[:0], v.source.cr...)
	v.sources = append(v.sources, e)
}

// sourceAt is the camera's pixels of frame num (nil: not kept, or of another
// size).
func (v *BlockVideoEncoder) sourceAt(num uint32) *videoPlanes {
	for i := range v.sources {
		if e := &v.sources[i]; e.num == num && len(e.p.y) == len(v.source.y) {
			return &e.p
		}
	}
	return nil
}

// rebase makes the picture shown p, copies from it alone.
func (d *BlockVideoDecoder) rebase(p *videoPlanes) {
	copy(d.y, p.y)
	copy(d.cb, p.cb)
	copy(d.cr, p.cr)
	d.dirty, d.dispOK = true, false
	d.refs = []videoPlanes{{append([]byte(nil), p.y...), append([]byte(nil), p.cb...), append([]byte(nil), p.cr...)}}
}

func (v *BlockVideoEncoder) pushSourceRef() {
	n := max(1, BlockVideoRefs)
	var p videoPlanes
	if len(v.sourceRefs) >= n {
		p = v.sourceRefs[n-1]
		v.sourceRefs = v.sourceRefs[:n-1]
	}
	p.y = append(p.y[:0], v.source.y...)
	p.cb = append(p.cb[:0], v.source.cb...)
	p.cr = append(p.cr[:0], v.source.cr...)
	v.sourceRefs = append([]videoPlanes{p}, v.sourceRefs...)
}

// saveSource remembers the camera pixels corresponding to updated tiles.
// BlockVideoDenoise: the camera's frame the change decisions see (a tile
// changed, moving, its edges) is denoised in time: a sample within this
// many levels of the one held keeps that one, one further is taken (as
// x264's --nr, holding, not creeping). The coding, the copies and the cost
// rule keep the camera's frame. 0: none.
var BlockVideoDenoise = 2

// holdRow takes each sample of s that is over t from d's into d, eight at
// a time: the bytes in 16-bit lanes (even, odd), each lane s-d+256, its
// guard bit telling 256-t <= lane and lane <= 256+t, those within kept.
func holdRow(d, s []byte, t int) {
	const lo = 0x00FF00FF00FF00FF
	const g = 0x8000800080008000
	k1 := uint64(256-t) * 0x0001000100010001
	k2 := uint64(256+t) * 0x0001000100010001
	keep := func(a, b uint64) uint64 { // a, b: 16-bit lanes of bytes
		z := (a | 0x0100010001000100) - b // s - d + 256, 1..511
		within := ((z | g) - k1) & ((k2 | g) - z) & g
		return (within >> 15) * 0xFF
	}
	x := 0
	for ; x+8 <= len(s); x += 8 {
		a, b := binary.LittleEndian.Uint64(s[x:]), binary.LittleEndian.Uint64(d[x:])
		m := keep(a&lo, b&lo) | keep(a>>8&lo, b>>8&lo)<<8
		binary.LittleEndian.PutUint64(d[x:], b&m|a&^m)
	}
	for ; x < len(s); x++ {
		if diff := int(s[x]) - int(d[x]); diff < -t || diff > t {
			d[x] = s[x]
		}
	}
}

// detection is the camera's frame for the change decisions (4:4:4 and
// 4:2:0 denoised, BlockVideoDenoise; any other as it is): v.det, owned.
func (v *BlockVideoEncoder) detection(f *image.YCbCr) *image.YCbCr {
	r, t := f.SubsampleRatio, BlockVideoDenoise
	if t <= 0 || r != image.YCbCrSubsampleRatio444 && r != image.YCbCrSubsampleRatio420 {
		return f
	}
	w, h := f.Rect.Dx(), f.Rect.Dy()
	cw, ch := w, h
	if r == image.YCbCrSubsampleRatio420 {
		cw, ch = (w+1)/2, (h+1)/2
	}
	fresh := v.det == nil || v.det.Rect.Dx() != w || v.det.Rect.Dy() != h || v.det.SubsampleRatio != r
	if fresh {
		v.det = image.NewYCbCr(image.Rect(0, 0, w, h), r)
	}
	plane := func(dst []byte, dstStride int, src []byte, srcStride, srcOff, pw, ph int) {
		for y := 0; y < ph; y++ {
			d, s := dst[y*dstStride:y*dstStride+pw], src[srcOff+y*srcStride:srcOff+y*srcStride+pw]
			if fresh {
				copy(d, s)
				continue
			}
			holdRow(d, s, t)
		}
	}
	plane(v.det.Y, v.det.YStride, f.Y, f.YStride, f.YOffset(f.Rect.Min.X, f.Rect.Min.Y), w, h)
	co := f.COffset(f.Rect.Min.X, f.Rect.Min.Y)
	plane(v.det.Cb, v.det.CStride, f.Cb, f.CStride, co, cw, ch)
	plane(v.det.Cr, v.det.CStride, f.Cr, f.CStride, co, cw, ch)
	return v.det
}

// frameRow is a frame's row: its luma and chroma from x = Rect.Min.X, the
// chroma's horizontal shift (0: 4:4:4, 1: 4:2:2 and 4:2:0). at reads a
// pixel as frame.YOffset and frame.COffset do, without their switch a pixel.
type frameRow struct {
	y, cb, cr []byte
	x0, c0    int
	sh        uint
}

// rowAt is frame's row y (false: another subsampling).
func rowAt(f *image.YCbCr, y int) (r frameRow, ok bool) {
	switch f.SubsampleRatio {
	case image.YCbCrSubsampleRatio444:
	case image.YCbCrSubsampleRatio420, image.YCbCrSubsampleRatio422:
		r.sh = 1
	default:
		return r, false
	}
	r.x0, r.c0 = f.Rect.Min.X, f.Rect.Min.X>>r.sh
	r.y = f.Y[f.YOffset(f.Rect.Min.X, y):]
	co := f.COffset(f.Rect.Min.X, y)
	r.cb, r.cr = f.Cb[co:], f.Cr[co:]
	return r, true
}

func (r *frameRow) at(x int) (y, cb, cr byte) {
	c := x>>r.sh - r.c0
	return r.y[x-r.x0], r.cb[c], r.cr[c]
}

// keepCamera keeps the camera's frame as the frame before for the next.
func (v *BlockVideoEncoder) keepCamera(frame *image.YCbCr) {
	w, h := frame.Rect.Dx(), frame.Rect.Dy()
	v.camera.y, v.camera.cb, v.camera.cr = grow(v.camera.y, w*h), grow(v.camera.cb, w*h), grow(v.camera.cr, w*h)
	for y := 0; y < h; y++ {
		if r, ok := rowAt(frame, frame.Rect.Min.Y+y); ok {
			for x := 0; x < w; x++ {
				i := y*w + x
				v.camera.y[i], v.camera.cb[i], v.camera.cr[i] = r.at(frame.Rect.Min.X + x)
			}
			continue
		}
		for x := 0; x < w; x++ {
			i, ci := y*w+x, frame.COffset(frame.Rect.Min.X+x, frame.Rect.Min.Y+y)
			v.camera.y[i], v.camera.cb[i], v.camera.cr[i] = frame.Y[frame.YOffset(frame.Rect.Min.X+x, frame.Rect.Min.Y+y)], frame.Cb[ci], frame.Cr[ci]
		}
	}
}

func (v *BlockVideoEncoder) saveSource(frame *image.YCbCr, x0, y0, x1, y1 int) {
	w := frame.Rect.Dx()
	for y := y0; y < y1; y++ {
		if r, ok := rowAt(frame, y); ok {
			for x := x0; x < x1; x++ {
				i := y*w + x
				v.source.y[i], v.source.cb[i], v.source.cr[i] = r.at(x)
			}
			continue
		}
		for x := x0; x < x1; x++ {
			i, ci := y*w+x, frame.COffset(x, y)
			v.source.y[i], v.source.cb[i], v.source.cr[i] = frame.Y[frame.YOffset(x, y)], frame.Cb[ci], frame.Cr[ci]
		}
	}
}

// videoPlanes is a frame shown in Y Cb Cr.
type videoPlanes struct{ y, cb, cr []byte }

// BlockVideoRefs is how many frames shown copies may come from (the
// newest first; the same on both sides; at most 4). On the call (hold 25 /
// 40): 1 -> 4 frames, block q12 738 / 273 -> 716 / 269 B a frame, q26
// 559 / 283 -> 531 / 270, q50 3443 / 1030 -> 3348 / 975, the coding up to
// 1.9 times as long (each frame searched). One since 2026-12-01 (the user's
// choice; with half pixels call1 / call3 q40 1.85 -> 1.46 / 0.83 -> 0.78 ms,
// 467 -> 495 / 94 -> 101 B a frame).
var BlockVideoRefs = 1

// BlockVideoAnchorLimit is the change limit's most, a pixel, in an anchored
// resync (0: the quality's).
var BlockVideoAnchorLimit = 6

// BlockVideoHistory is how many frames shown both sides keep by their
// number (the acknowledged palette's, the coder's frame number): a resync
// from frame N copies tiles from N's picture when the coder still keeps it
// (the receiver then does too: it decoded N and no more frames since than
// were coded). 0: a resync codes every tile changed.
var BlockVideoHistory = 64

// numberedPlanes is a frame shown and its number.
type numberedPlanes struct {
	num   uint32
	p     videoPlanes
	kinds []byte // the block sizes by 4 x 4 (BlockVideoSmooth; the decoder's)
}

// blockVideoLadder is the video's quality in steps of 5 (0-100): the
// block quality, the change limit (a tile is changed past this mean
// |dY| + |dCb| + |dCr| a pixel) and the change tiles' quality drop. From
// the calls (2026-11-23, call1 and call2, block q 0-99 x limit 2-30 x drop
// 0 / 15, the chat mode up to block q70, the refresh off): the best luma
// for its bytes, the steps even in bytes (each about 1.36 times the one
// before), 63 B a frame (24.3 dB) to 28 KB (51.2 dB).
// q5-q25 again (2026-11-30, with block_levels.go's low qualities; call1 and
// call2, 200 frames): 46 B a frame (27.1 dB) at q0.
var blockVideoLadder = [21][3]int{{0, 30, 0}, {2, 25, 0}, {2, 20, 0}, {30, 20, 15}, {30, 16, 15}, {30, 13, 15}, {30, 10, 15},
	{40, 10, 15}, {35, 8, 15}, {50, 8, 15}, {40, 6, 15}, {40, 4, 15}, {65, 6, 15}, {55, 4, 15}, {50, 3, 0}, {65, 2, 0},
	{70, 3, 0}, {90, 2, 15}, {85, 2, 0}, {90, 2, 0}, {95, 2, 0}}

// BlockVideoLadder is the block quality, change limit (a pixel's mean
// |dY| + |dCb| + |dCr|) and drop of the video's quality q (0-100, the
// nearest step of 5).
func BlockVideoLadder(q int) (blockQ, limit, drop int) {
	l := blockVideoLadder[(max(0, min(100, q))+2)/5]
	return l[0], l[1], l[2]
}

// BlockVideoChangeThreshold is the mean combined Y, Cb and Cr difference
// per pixel at which a tile is updated at the video's quality q.
func BlockVideoChangeThreshold(q int) float64 {
	_, l, _ := BlockVideoLadder(q)
	return float64(l)
}

// EncodeLadder is Encode at the video's quality q (BlockVideoLadder: the
// block quality, the change limit, the drop).
// BlockVideoPredictFrom is the ladder's quality from which the block
// pictures' values are predicted from their decoded neighbours
// (Encoder.BlockPredict: no merged macroblocks, no palette), the plain
// mode's top where the values are 60-90% of a frame: call1 q85 / q90 / q95
// 8790 / 12872 / 16311 -> 8125 / 10033 / 12662 B a frame (-8% / -22% /
// -22%), the pixels the same (2026-11-24; at q80 before the chat mode only
// -2.7%). Above 100: never.
var BlockVideoPredictFrom = 85

func (v *BlockVideoEncoder) EncodeLadder(frame *image.YCbCr, q int) ([]byte, error) {
	cq, limit, drop := BlockVideoLadder(q)
	v.Drop = drop
	v.dec.wholeOnly = q < BlockVideoSubFrom
	switch {
	case q <= BlockVideoStillFloorTo:
		v.stillFloor = BlockVideoStillFloor
	case q < 100:
		v.stillFloor = BlockVideoStillFloorTop
	default:
		v.stillFloor = 0
	}
	v.ladderLimit = limit * blockTile * blockTile
	keep, chat := v.DisableSubtiles, v.Chat
	keepPred := v.Enc.BlockPredict
	v.storeOn = q < BlockVideoStoreBelow
	v.Chat = chat && cq < BlockVideoChatBelow
	// The values predicted from the decoded neighbours (block_predict.go)
	// from BlockVideoPredictFrom up, the plain mode only (the chat mode's
	// luma carries no values).
	v.Enc.BlockPredict = keepPred || q >= BlockVideoPredictFrom && !v.Chat
	// Subtiles below BlockVideoSubtilesBelow, not with the chat mode (on
	// the call it is 6% smaller and RGB +0.4 dB at q0 and q10 without them).
	v.DisableSubtiles = keep || q >= BlockVideoSubtilesBelow || v.Chat
	// The refresh after a motion: none from BlockVideoRefreshBelow up; below
	// it at the block quality raised by BlockVideoRefreshBoost at q0, the
	// raise falling to none at BlockVideoRefreshBelow (the lower the
	// quality, the more a still picture gains by it).
	v.refreshOff, v.refreshQ = q >= BlockVideoRefreshBelow, cq
	if !v.refreshOff {
		v.refreshQ = min(99, cq+BlockVideoRefreshBoost*(BlockVideoRefreshBelow-q)/BlockVideoRefreshBelow)
	}
	defer func() {
		v.ladderLimit, v.DisableSubtiles, v.Chat, v.stillFloor = 0, keep, chat, 0
		v.Enc.BlockPredict = keepPred
		v.storeOn = false
		v.dec.wholeOnly = false
		v.refreshOff, v.refreshQ = false, 0
	}()
	return v.Encode(frame, cq)
}

// BlockVideoDecoder decodes the block mode's video.
type BlockVideoDecoder struct {
	Dec        *Decoder
	LastBlock  []byte // the block picture the last Decode decoded (nil: none, all copies or kept); for tests
	lastChange bool   // the last Decode decoded a change frame (LastCopies)
	// The frame shown is its planes y, cb, cr (the reference, the encoder's
	// too: what changed); shown its RGBA, made when asked (Picture) and
	// redrawn while dirty.
	shown          *image.RGBA
	dirty          bool
	y, cb, cr      []byte
	atlasBuf       [3][]byte   // an RGBA atlas's planes (decodeAtlas)
	store          []storeTile // tiles shown before, the most recent first (BlockVideoStore)
	storeKinds     [][16]byte  // their block sizes by 4x4 cell (BlockVideoSmooth)
	storeNext      []storeTile // storeUpdate's lists, kept (no fresh memory a frame)
	storeNextK     [][16]byte
	storeTaken     []bool
	w, h           int
	tilesW, tilesH int
	tiles          tileMap
	refs           []videoPlanes    // the frames shown copies come from, the newest first
	wholeOnly      bool             // the coder's copies by whole pixels (BlockVideoSubFrom)
	borrowed       bool             // refs holds a history's picture (not pushRef's to reuse)
	hist           []numberedPlanes // the frames shown by number, the oldest first (BlockVideoHistory)
	lastAtlas      []byte           // the last atlas (the block picture), the next one's dictionary
	flate          videoFlate
	// The picture shown smoothed (BlockVideoSmooth): the luma's block
	// sizes by 4x4 cell (kinds, kw a row; kindsPrev: the frame's before,
	// for its copies), the planes shown (disp, up to date while dispOK).
	coder            bool // the coder's own: never shown
	track            bool
	kinds, kindsPrev []byte
	kw               int
	disp             [3][]byte
	dispOK           bool
}

// BlockVideoSmooth: the picture shown (Picture, PictureNative) drawn as
// the block mode's still is: the rhombi at the blocks' corners
// (block_rhomb.go) and the chroma blurred (block_chroma_blur.go). The
// frames decoded, the references, stay as coded (the coder's too).
var BlockVideoSmooth = true

// NewBlockVideoDecoder decodes with dec.
func NewBlockVideoDecoder(dec *Decoder) *BlockVideoDecoder {
	dec.palCarry = &palCarry{}
	return &BlockVideoDecoder{Dec: dec}
}

// Picture is the frame shown as RGBA (kept: the next frame draws over it;
// nil before a keyframe).
func (d *BlockVideoDecoder) Picture() *image.RGBA {
	if d.y == nil {
		return nil
	}
	if d.shown == nil || d.shown.Rect.Dx() != d.w || d.shown.Rect.Dy() != d.h {
		d.shown, d.dirty = image.NewRGBA(image.Rect(0, 0, d.w, d.h)), true
	}
	if d.dirty {
		py, pcb, pcr := d.display()
		parallelRows(d.Dec.Parallel, d.w, d.h, func(y0, y1 int) {
			for y := y0; y < y1; y++ {
				ycc2rgba(py[y*d.w:(y+1)*d.w], pcb[y*d.w:(y+1)*d.w], pcr[y*d.w:(y+1)*d.w], d.shown.Pix[y*d.shown.Stride:])
			}
		})
		d.dirty = false
	}
	return d.shown
}

// PictureNative is the frame shown as its planes (4:4:4, full range as
// JFIF: converted by the decoder's formula they give Picture), the
// decoder's own, valid until its next Decode; nil before a keyframe.
func (d *BlockVideoDecoder) PictureNative() image.Image {
	if d.y == nil {
		return nil
	}
	py, pcb, pcr := d.display()
	return &image.YCbCr{Y: py, Cb: pcb, Cr: pcr, YStride: d.w, CStride: d.w,
		SubsampleRatio: image.YCbCrSubsampleRatio444, Rect: image.Rect(0, 0, d.w, d.h)}
}

// display is the planes shown: the frame's, smoothed (BlockVideoSmooth)
// when its block sizes are known.
func (d *BlockVideoDecoder) display() (y, cb, cr []byte) {
	if !d.track || d.kw == 0 || len(d.kinds) != d.kw*((d.h+3)/4) {
		return d.y, d.cb, d.cr
	}
	if !d.dispOK {
		for k, p := range [3][]byte{d.y, d.cb, d.cr} {
			d.disp[k] = append(d.disp[k][:0], p...)
		}
		runParallel(3, d.Dec.Parallel, func(c int) {
			if c == 0 {
				d.Dec.blockRhombi(d.disp[0], d.kinds, d.w, d.h)
			} else {
				boxBlurPlane(d.disp[c], d.w, d.h, blockChromaBlurDefault, false)
			}
		})
		d.dispOK = true
	}
	return d.disp[0], d.disp[1], d.disp[2]
}

// pasteKinds gives the frame's cells in (x0, y0, x1, y1) the atlas's
// block sizes at (sx, sy) (none known: 0, not smoothed).
func (d *BlockVideoDecoder) pasteKinds(a *atlasPlanes, sx, sy, x0, y0, x1, y1 int) {
	for cy := y0 / 4; cy < (y1+3)/4; cy++ {
		for cx := x0 / 4; cx < (x1+3)/4; cx++ {
			v := byte(0)
			if a.kinds != nil {
				ax, ay := (sx+cx*4-x0)/4, (sy+cy*4-y0)/4
				if k := ay*a.kw + ax; ax < a.kw && k < len(a.kinds) {
					v = a.kinds[k]
				}
			}
			d.kinds[cy*d.kw+cx] = v
		}
	}
}

// copyKinds gives the cells of a copy (x0, y0, x1, y1 shifted dx, dy
// quarter pixels) the block sizes the frame before had where it came from.
func (d *BlockVideoDecoder) copyKinds(x0, y0, x1, y1, dx, dy int) {
	for cy := y0 / 4; cy < (y1+3)/4; cy++ {
		py := min(d.h-1, max(0, cy*4+2+dy>>2))
		for cx := x0 / 4; cx < (x1+3)/4; cx++ {
			px := min(d.w-1, max(0, cx*4+2+dx>>2))
			d.kinds[cy*d.kw+cx] = d.kindsPrev[(py/4)*d.kw+px/4]
		}
	}
}

// atlasPlanes is a decoded atlas's planes (4:4:4; stride a row).
type atlasPlanes struct {
	y, cb, cr    []byte
	stride, w, h int
	kinds        []byte // the luma's block sizes by 4x4 cell (kw a row; nil: unknown)
	kw           int
}

// decodeAtlas decodes an atlas (the chat mode's: its luma and colour part)
// to its planes: as the decoder draws them (DecodeNative), or from its
// RGBA (lossless) by the decoder's formula. They are the decoder's own
// until its next Decode.
func (d *BlockVideoDecoder) decodeAtlas(pic, colour []byte, chat bool) (atlasPlanes, error) {
	dec := d.Dec
	dec.yccWanted, dec.yccReady = true, false
	dec.videoKinds, dec.kindsOK = d.track, false
	defer func() { dec.videoKinds = false }()
	var im *image.RGBA
	var err error
	if chat {
		im, err = dec.decodeChat(pic, colour)
	} else {
		im, err = dec.Decode(pic, false)
	}
	dec.yccWanted = false
	if err != nil {
		return atlasPlanes{}, err
	}
	if p := &dec.ycc; dec.yccReady && p.YStride == p.CStride {
		a := atlasPlanes{y: p.Y, cb: p.Cb, cr: p.Cr, stride: p.YStride, w: p.Rect.Dx(), h: p.Rect.Dy()}
		if d.track && dec.kindsOK {
			a.kinds, a.kw = dec.blockKinds, (a.w+3)/4
		}
		return a, nil
	}
	w, h := im.Rect.Dx(), im.Rect.Dy()
	for k := range d.atlasBuf {
		d.atlasBuf[k] = grow(d.atlasBuf[k], w*h)
	}
	for y := range h {
		r := y * w
		rgba2ycc(im.Pix[y*im.Stride:], d.atlasBuf[0][r:r+w], d.atlasBuf[1][r:r+w], d.atlasBuf[2][r:r+w])
	}
	return atlasPlanes{y: d.atlasBuf[0], cb: d.atlasBuf[1], cr: d.atlasBuf[2], stride: w, w: w, h: h}, nil
}

// paste puts the atlas's block at (sx, sy) into the frame's rectangle.
func (d *BlockVideoDecoder) paste(a *atlasPlanes, sx, sy, x0, y0, x1, y1 int) {
	n := x1 - x0
	for y := y0; y < y1; y++ {
		i, o := y*d.w+x0, (sy+y-y0)*a.stride+sx
		copy(d.y[i:i+n], a.y[o:o+n])
		copy(d.cb[i:i+n], a.cb[o:o+n])
		copy(d.cr[i:i+n], a.cr[o:o+n])
	}
	if d.track {
		d.pasteKinds(a, sx, sy, x0, y0, x1, y1)
	}
	d.dirty, d.dispOK = true, false
}

// errBlockVideoNoAnchor: an anchored resync's picture is not kept.
var errBlockVideoNoAnchor = errors.New("block video: a resync's picture is not kept")

// errBlockVideoNoKey: a change frame before any keyframe.
var errBlockVideoNoKey = errors.New("block video: a change frame without a keyframe before")

// Decode decodes a frame over the one shown.
func (d *BlockVideoDecoder) Decode(data []byte) error {
	if len(data) < 1 {
		return io.ErrUnexpectedEOF
	}
	if data[0]&palHead == palHead {
		// The palette learnt from acknowledged frames (block_palette_ack.go).
		if d.Dec.Palette == nil || !d.Dec.Palette.sync.on {
			return fmt.Errorf("block video: a palette frame without UseAcknowledgedPalette")
		}
		inner, err := d.Dec.Palette.receive(data)
		if err != nil {
			return err
		}
		if err := d.Decode(inner); err != nil {
			return err
		}
		d.keepHistory(d.Dec.Palette.sync.cur)
		return nil
	}
	// The frames are references and the atlases unrelated tiles side by
	// side: the chroma as decoded (block_chroma_blur.go).
	d.LastBlock = nil
	d.lastChange = data[0] == blockVideoChange || data[0] == blockVideoSubtiles
	keep := d.Dec.BlockChromaBlur
	d.Dec.BlockChromaBlur, d.Dec.blockVideo = -1, true
	defer func() { d.Dec.BlockChromaBlur, d.Dec.blockVideo = keep, false }()
	d.track = BlockVideoSmooth && !d.coder
	switch data[0] {
	case blockVideoResync:
		// A change frame after its frame number, everything it carries
		// from frame to frame anew; the copies after it from its picture
		// alone.
		if d.y == nil {
			return errBlockVideoNoKey
		}
		since, k := binary.Uvarint(data[1:])
		if k <= 0 {
			return fmt.Errorf("block video: a bad resync frame")
		}
		d.tiles.restart()
		d.Dec.chatModels = nil
		d.Dec.palCarry = &palCarry{}
		d.lastAtlas = d.lastAtlas[:0]
		d.store, d.storeKinds = d.store[:0], d.storeKinds[:0] // the receiver's may be another's
		// The copies from frame since's picture alone (none without it);
		// anchored, the frame over that picture.
		d.refs = d.refs[:0:0]
		a := d.history(uint32(since >> 1))
		if since&1 != 0 {
			if a == nil {
				return errBlockVideoNoAnchor
			}
			d.rebase(a)
			d.kinds = append(d.kinds[:0], d.kindsAt(uint32(since>>1))...)
		} else if a != nil {
			d.refs, d.borrowed = []videoPlanes{*a}, true
		}
		err := d.Decode(append([]byte{blockVideoChange}, data[1+k:]...))
		d.borrowed = false
		if err != nil {
			d.refs = d.refs[:0:0] // not the history's picture to reuse
			return err
		}
		d.refs = d.refs[:1] // the picture (pushRef's own buffers)
		return nil
	case blockVideoKey, blockVideoChatKey:
		if d.Dec.Palette != nil && !d.Dec.Palette.sync.on {
			d.Dec.Palette.Reset()
		}
		d.Dec.chatModels = nil       // a keyframe: the chat colours' models anew
		d.Dec.palCarry = &palCarry{} // and the palette streams' models
		pic := data[1:]
		var colour []byte
		var err error
		chat := data[0] == blockVideoChatKey
		if chat {
			// The chat mode (block_chat.go): the luma, its colour part.
			if pic, colour, err = chatParts(data[1:]); err != nil {
				return err
			}
		}
		a, err := d.decodeAtlas(pic, colour, chat)
		if err != nil {
			return err
		}
		d.w, d.h = a.w, a.h
		d.tilesW, d.tilesH = (d.w+blockTile-1)/blockTile, (d.h+blockTile-1)/blockTile
		d.y, d.cb, d.cr = make([]byte, d.w*d.h), make([]byte, d.w*d.h), make([]byte, d.w*d.h)
		d.kw, d.kinds = (d.w+3)/4, make([]byte, ((d.w+3)/4)*((d.h+3)/4))
		d.paste(&a, 0, 0, 0, 0, d.w, d.h)
		d.lastAtlas = append(d.lastAtlas[:0], pic...)
		d.LastBlock = d.lastAtlas
		d.refs = d.refs[:0]
		d.pushRef()
		d.tiles.restart() // the maps before: none after a keyframe
		d.store, d.storeKinds = d.store[:0], d.storeKinds[:0]
		return nil
	case blockVideoChange, blockVideoSubtiles:
		if d.y == nil {
			return errBlockVideoNoKey
		}
		if d.track {
			d.kindsPrev = append(d.kindsPrev[:0], d.kinds...) // the copies' block sizes as before
		}
		n, k := binary.Uvarint(data[1:])
		if k <= 0 || uint64(len(data)-1-k) < n {
			return fmt.Errorf("block video: a bad tile map")
		}
		m := data[1+k : 1+k+int(n)]
		tw, th := d.tilesW, d.tilesH
		d.tiles.resize(tw * th)
		if err := d.tiles.decode(m, tw); err != nil {
			return err
		}
		rest := data[1+k+int(n):]
		var subtiles map[int]videoSubtiles
		if data[0] == blockVideoSubtiles {
			size, nk := binary.Uvarint(rest)
			if nk <= 0 || size > uint64(len(rest)-nk) {
				return fmt.Errorf("block video: bad subtile data")
			}
			var err error
			subtiles, err = decodeSubtiles(rest[nk:nk+int(size)], d.tiles.mode, d.w, d.h, tw)
			if err != nil {
				return err
			}
			rest = rest[nk+int(size):]
		}
		var im *atlasPlanes
		if len(rest) > 0 {
			pic := rest[1:]
			var colour []byte
			chat := rest[0] == atlasChatPlain || rest[0] == atlasChatDeflated
			if chat {
				// The chat mode (block_chat.go): the luma, its colour part.
				var err error
				if pic, colour, err = chatParts(pic); err != nil {
					return err
				}
			}
			switch rest[0] {
			case atlasPlain, atlasChatPlain:
			case atlasDeflated, atlasChatDeflated:
				var err error
				if pic, err = d.flate.inflateDict(pic, d.lastAtlas); err != nil {
					return err
				}
			default:
				return fmt.Errorf("block video: unknown atlas coding %d", rest[0])
			}
			aw, ah := atlasDims(d.tiles.mode, subtiles, tw)
			full, err := atlasRestore(pic, aw, ah)
			if err != nil {
				return err
			}
			a, err := d.decodeAtlas(full, colour, chat)
			if err != nil {
				return err
			}
			im = &a
			d.lastAtlas = append(d.lastAtlas[:0], pic...)
			d.LastBlock = full
		}
		if data[0] == blockVideoSubtiles {
			if err := d.applySubtiles(subtiles, im, tw); err != nil {
				return err
			}
			d.storeUpdate()
			d.pushRef()
			return nil
		}
		// Copies take the frames as they were before this one's tiles.
		slot := 0
		for i, mode := range d.tiles.mode {
			if mode == tileKeep {
				continue
			}
			x0, y0 := (i%tw)*blockTile, (i/tw)*blockTile
			x1, y1 := min(d.w, x0+blockTile), min(d.h, y0+blockTile)
			if mode == tileStore {
				if err := d.storePaste(int(d.tiles.store[i]), x0, y0, x1, y1); err != nil {
					return err
				}
				continue
			}
			if mode == tileCopy {
				dx, dy := int(d.tiles.shift[i][0]), int(d.tiles.shift[i][1])
				if !copyInside(x0, y0, x1, y1, dx, dy, d.w, d.h) {
					return fmt.Errorf("block video: a copy from outside the frame")
				}
				off, ref := int(d.tiles.off[i]), int(d.tiles.ref[i])
				if dx == 0 && dy == 0 && off == 0 && ref == 0 && !d.borrowed { // (a resync's from frame since's picture may)
					return fmt.Errorf("block video: a copy of itself")
				}
				if ref >= len(d.refs) {
					return fmt.Errorf("block video: a copy from a frame not kept")
				}
				d.copyFrom(&d.refs[ref], x0, y0, x1, y1, dx, dy, off)
				continue
			} else {
				if im == nil {
					return fmt.Errorf("block video: coded tiles without an atlas")
				}
				sx, sy := (slot%tw)*blockTile, (slot/tw)*blockTile
				if sx+blockTile > im.w || sy+blockTile > im.h {
					return fmt.Errorf("block video: the atlas is too small")
				}
				d.paste(im, sx, sy, x0, y0, x1, y1)
				slot++
			}
		}
		_ = th
		d.storeUpdate()
		d.pushRef()
		return nil
	}
	return fmt.Errorf("block video: unknown frame type %q", data[0])
}

// pushRef keeps the frame shown as the newest frame copies come from.
func (d *BlockVideoDecoder) pushRef() {
	n := max(1, BlockVideoRefs)
	var p videoPlanes
	if len(d.refs) == n && !d.borrowed {
		p = d.refs[n-1] // its buffers again
		d.refs = d.refs[:n-1]
	}
	p.y, p.cb, p.cr = append(p.y[:0], d.y...), append(p.cb[:0], d.cb...), append(p.cr[:0], d.cr...)
	d.refs = append([]videoPlanes{p}, d.refs...)
}

// shownPlanes is the frame shown now.
func (d *BlockVideoDecoder) shownPlanes() *videoPlanes {
	return &videoPlanes{d.y, d.cb, d.cr}
}

// copyFrom draws a copy from a kept frame's planes shifted by dx, dy
// quarter pixels, its luma plus off.
func (d *BlockVideoDecoder) copyFrom(p *videoPlanes, x0, y0, x1, y1, dx, dy, off int) {
	n := x1 - x0
	d.dirty, d.dispOK = true, false
	if d.track {
		d.copyKinds(x0, y0, x1, y1, dx, dy)
	}
	for y := y0; y < y1; y++ {
		i0 := y*d.w + x0
		ry, rcb, rcr := d.y[i0:i0+n], d.cb[i0:i0+n], d.cr[i0:i0+n]
		subRow(ry, p.y, d.w, x0, y, dx, dy)
		subRow(rcb, p.cb, d.w, x0, y, dx, dy)
		subRow(rcr, p.cr, d.w, x0, y, dx, dy)
		if off != 0 {
			for k, v := range ry {
				ry[k] = videoClamp(int(v) + off)
			}
		}
	}
}

// Tried and dropped: a tile judged changed by its worst 4x4 square instead
// of its mean (to catch an edge that moved a pixel or two, which leaves
// tails of held tiles behind a moving head): more tiles sent, more bytes.

// The atlas's coding in a change frame (a byte before it).
const (
	atlasPlain        byte = 0 // the block picture
	atlasDeflated     byte = 1 // deflated with the atlas before as dictionary
	atlasChatPlain    byte = 2 // the chat mode's (block_chat.go): the luma's length, the luma, the colour part
	atlasChatDeflated byte = 3 // the same, the luma deflated as atlasDeflated
)

// blockVideoChatKey is a keyframe of the chat mode (block_chat.go): the
// luma's length, the luma, the colour part.
const blockVideoChatKey byte = 'j'

// videoFlate is a deflater and an inflater kept from frame to frame (their
// dictionary set anew each time: no allocation a frame).
type videoFlate struct {
	w    *flate.Writer
	r    io.ReadCloser
	z    bytes.Buffer
	in   bytes.Reader
	out  bytes.Buffer
	dict []byte
}

// deflateDict is b deflated with dict as its dictionary (valid until the
// next call).
func (f *videoFlate) deflateDict(b, dict []byte) []byte {
	f.z.Reset()
	if f.w == nil {
		f.w, _ = flate.NewWriterDict(&f.z, flate.BestCompression, dict)
	} else {
		f.w.ResetDict(&f.z, dict)
	}
	f.w.Write(b)
	f.w.Close()
	return f.z.Bytes()
}

// inflateDict is z inflated with dict as its dictionary (valid until the
// next call).
func (f *videoFlate) inflateDict(z, dict []byte) ([]byte, error) {
	f.in.Reset(z)
	// The dictionary copied: the reader keeps it while it reads.
	f.dict = append(f.dict[:0], dict...)
	if f.r == nil {
		f.r = flate.NewReaderDict(&f.in, f.dict)
	} else if err := f.r.(flate.Resetter).Reset(&f.in, f.dict); err != nil {
		return nil, err
	}
	f.out.Reset()
	if _, err := f.out.ReadFrom(io.LimitReader(f.r, maxPayloadSize)); err != nil {
		return nil, err
	}
	return f.out.Bytes(), nil
}

// Tried and dropped: whether a tile changed judged by every other row of
// it (no faster, 0.15-0.35 dB worse).

// worstSquare is the largest summed |dY| + |dCb| + |dCr| of a whole 4x4
// square of a tile of frame against the camera pixels at its last update.
func (d *BlockVideoDecoder) worstSquare(frame *image.YCbCr, ref *videoPlanes, tx, ty int) int {
	x0, y0 := tx*blockTile, ty*blockTile
	x1, y1 := min(d.w, x0+blockTile), min(d.h, y0+blockTile)
	worst := 0
	for sy := y0; sy+4 <= y1; sy += 4 {
		for sx := x0; sx+4 <= x1; sx += 4 {
			s := 0
			for y := sy; y < sy+4; y++ {
				if r, ok := rowAt(frame, y); ok {
					for x := sx; x < sx+4; x++ {
						i := y*d.w + x
						fy, fb, fr := r.at(x)
						s += absInt(int(fy)-int(ref.y[i])) + absInt(int(fb)-int(ref.cb[i])) + absInt(int(fr)-int(ref.cr[i]))
					}
					continue
				}
				for x := sx; x < sx+4; x++ {
					i, ci := y*d.w+x, frame.COffset(x, y)
					s += absInt(int(frame.Y[frame.YOffset(x, y)])-int(ref.y[i])) + absInt(int(frame.Cb[ci])-int(ref.cb[i])) +
						absInt(int(frame.Cr[ci])-int(ref.cr[i]))
				}
			}
			worst = max(worst, s)
		}
	}
	return worst
}

// tileMean is the summed |dY| + |dCb| + |dCr| of a tile of frame against
// the frame shown (a part tile scaled up to a whole one).
func (d *BlockVideoDecoder) tileMean(frame *image.YCbCr, tx, ty, dx, dy int) int {
	return d.tileMeanOff(d.shownPlanes(), frame, tx, ty, dx, dy, 0)
}

// tileMeanOff is tileMean against p shifted by dx, dy quarter pixels, its luma
// plus off (clamped).
func (d *BlockVideoDecoder) tileMeanOff(p *videoPlanes, frame *image.YCbCr, tx, ty, dx, dy, off int) int {
	if dx&3 == 0 && dy&3 == 0 && frame.SubsampleRatio == image.YCbCrSubsampleRatio444 && frame.YStride == d.w && frame.CStride == d.w && frame.Rect.Min == (image.Point{}) {
		return d.tileMeanWhole(p, frame, tx, ty, dx>>2, dy>>2, off)
	}
	x0, y0 := tx*blockTile, ty*blockTile
	x1, y1 := min(d.w, x0+blockTile), min(d.h, y0+blockTile)
	n := x1 - x0
	var by, bcb, bcr [64]byte // a row of p shifted (tiles are at most 64 across)
	ry, rcb, rcr := by[:n], bcb[:n], bcr[:n]
	s := 0
	for y := y0; y < y1; y++ {
		subRow(ry, p.y, d.w, x0, y, dx, dy)
		subRow(rcb, p.cb, d.w, x0, y, dx, dy)
		subRow(rcr, p.cr, d.w, x0, y, dx, dy)
		if r, ok := rowAt(frame, y); ok {
			for k := range ry {
				fy, fb, fr := r.at(x0 + k)
				s += absInt(int(fy) - int(videoClamp(int(ry[k])+off)))
				s += absInt(int(fb) - int(rcb[k]))
				s += absInt(int(fr) - int(rcr[k]))
			}
			continue
		}
		for k := range ry {
			x := x0 + k
			s += absInt(int(frame.Y[frame.YOffset(x, y)]) - int(videoClamp(int(ry[k])+off)))
			ci := frame.COffset(x, y)
			s += absInt(int(frame.Cb[ci]) - int(rcb[k]))
			s += absInt(int(frame.Cr[ci]) - int(rcr[k]))
		}
	}
	return s * blockTile * blockTile / ((x1 - x0) * (y1 - y0))
}

// tileMeanWhole is tileMeanOff for a whole-pixel shift (dx, dy pixels) of a
// 4:4:4 frame as wide as the planes, on the slices directly.
func (d *BlockVideoDecoder) tileMeanWhole(p *videoPlanes, frame *image.YCbCr, tx, ty, dx, dy, off int) int {
	x0, y0 := tx*blockTile, ty*blockTile
	x1, y1 := min(d.w, x0+blockTile), min(d.h, y0+blockTile)
	n, s := x1-x0, 0
	if n%16 == 0 && n <= 64 {
		// Whole rows of 16: the SIMD sums (sadRows; the luma moved by off
		// sadOffRows).
		o, r := y0*d.w+x0, (y0+dy)*d.w+x0+dx
		if off == 0 {
			s = sadRows(frame.Y[o:], p.y[r:], d.w, n, y1-y0)
		} else {
			s = sadOffRows(frame.Y[o:], p.y[r:], d.w, n, y1-y0, off)
		}
		s += sadRows(frame.Cb[o:], p.cb[r:], d.w, n, y1-y0) + sadRows(frame.Cr[o:], p.cr[r:], d.w, n, y1-y0)
		return s * blockTile * blockTile / ((x1 - x0) * (y1 - y0))
	}
	for y := y0; y < y1; y++ {
		o, r := y*d.w+x0, (y+dy)*d.w+x0+dx
		fy, fcb, fcr := frame.Y[o:o+n], frame.Cb[o:o+n], frame.Cr[o:o+n]
		py, pcb, pcr := p.y[r:r+n], p.cb[r:r+n], p.cr[r:r+n]
		if off == 0 {
			for x := range fy {
				s += absInt(int(fy[x])-int(py[x])) + absInt(int(fcb[x])-int(pcb[x])) + absInt(int(fcr[x])-int(pcr[x]))
			}
			continue
		}
		for x := range fy {
			s += absInt(int(fy[x])-int(videoClamp(int(py[x])+off))) + absInt(int(fcb[x])-int(pcb[x])) + absInt(int(fcr[x])-int(pcr[x]))
		}
	}
	return s * blockTile * blockTile / ((x1 - x0) * (y1 - y0))
}

// lumaOffset is the mean luma of a tile of frame less the frame shown's
// shifted, rounded to an even number within the offsets a copy codes.
func (d *BlockVideoDecoder) lumaOffset(p *videoPlanes, frame *image.YCbCr, tx, ty, dx, dy int) int {
	x0, y0 := tx*blockTile, ty*blockTile
	x1, y1 := min(d.w, x0+blockTile), min(d.h, y0+blockTile)
	s, end := 0, y1
	if n := x1 - x0; dx&3 == 0 && dy&3 == 0 && n%16 == 0 && n <= 64 && frame.YStride == d.w && frame.Rect.Min == (image.Point{}) {
		// A whole-pixel shift, whole rows of 16: the SIMD sums.
		s = sumRows(frame.Y[y0*d.w+x0:], d.w, n, y1-y0) - sumRows(p.y[(y0+dy>>2)*d.w+x0+dx>>2:], d.w, n, y1-y0)
		end = y0 // the rows done
	}
	for y := y0; y < end; y++ {
		if dx&3 == 0 && dy&3 == 0 {
			// A whole-pixel shift: the rows directly.
			fy := frame.Y[frame.YOffset(x0, y):][:x1-x0]
			py := p.y[(y+dy>>2)*d.w+x0+dx>>2:][:x1-x0]
			for x := range fy {
				s += int(fy[x]) - int(py[x])
			}
			continue
		}
		for x := x0; x < x1; x++ {
			s += int(frame.Y[frame.YOffset(x, y)]) - subAt(p.y, d.w, x, y, dx, dy, true)
		}
	}
	n := (x1 - x0) * (y1 - y0)
	o := int(math.Round(float64(s)/float64(n)/2)) * 2
	return max(-copyOffsetMax, min(copyOffsetMax-2, o))
}

// videoClamp is v within 0-255.
func videoClamp(v int) byte { return byte(max(0, min(255, v))) }

// makeAtlas lays the changed tiles of frame side by side in reading order,
// tw slots a row (the frame's tiles across), a part tile's missing pixels
// its edge's, the spare slots flat grey.
func makeAtlas(a *image.YCbCr, frame *image.YCbCr, modes []byte, tw, w, h int) *image.YCbCr {
	n := 0
	for _, m := range modes {
		if m == tileCode {
			n++
		}
	}
	aw, ah := min(n, tw)*blockTile, (n+tw-1)/tw*blockTile
	// The planes kept from atlas to atlas (their size changes each frame).
	if a == nil || cap(a.Y) < aw*ah {
		a = image.NewYCbCr(image.Rect(0, 0, aw, ah), image.YCbCrSubsampleRatio444)
	}
	a.Y, a.Cb, a.Cr = a.Y[:aw*ah], a.Cb[:aw*ah], a.Cr[:aw*ah]
	a.YStride, a.CStride, a.Rect = aw, aw, image.Rect(0, 0, aw, ah)
	for i := range a.Y {
		a.Y[i], a.Cb[i], a.Cr[i] = 128, 128, 128
	}
	slot := 0
	for i, m := range modes {
		if m != tileCode {
			continue
		}
		sx, sy := (slot%tw)*blockTile, (slot/tw)*blockTile
		x0, y0 := (i%tw)*blockTile, (i/tw)*blockTile
		for y := 0; y < blockTile; y++ {
			fy := min(h-1, y0+y)
			for x := 0; x < blockTile; x++ {
				fx := min(w-1, x0+x)
				o := (sy+y)*aw + sx + x
				ci := frame.COffset(fx, fy)
				a.Y[o], a.Cb[o], a.Cr[o] = frame.Y[frame.YOffset(fx, fy)], frame.Cb[ci], frame.Cr[ci]
			}
		}
		slot++
	}
	return a
}

// bestCopy is the shift (within BlockCopyReach, not 0, the source
// inside the frame) whose pixels of the frame shown match the tile of
// frame best by luma (every other shift, then the eight around the best
// one, then the half and quarter pixels around that: in quarter pixels), if its
// colour difference (as the hold's) is within limit.
func (d *BlockVideoDecoder) bestCopy(p *videoPlanes, frame *image.YCbCr, tx, ty, limit int, self bool) (int, int, bool) {
	x0, y0 := tx*blockTile, ty*blockTile
	x1, y1 := min(d.w, x0+blockTile), min(d.h, y0+blockTile)
	n := x1 - x0
	whole := n%16 == 0 && n <= 64 && frame.SubsampleRatio == image.YCbCrSubsampleRatio444 && frame.YStride == d.w && frame.Rect.Min == (image.Point{})
	best, bx, by := -1, 0, 0
	// rows: every rows-th row (the coarse step every other one).
	rows := 1
	try := func(dx, dy int) {
		if self && dx == 0 && dy == 0 || dx < -BlockCopyReach || dx > BlockCopyReach || dy < -BlockCopyReach || dy > BlockCopyReach ||
			x0+dx < 0 || x1+dx > d.w || y0+dy < 0 || y1+dy > d.h {
			return
		}
		s := 0
		if whole {
			// The SIMD sums (sadRows): the same sum, no early stop.
			s = sadRows(frame.Y[y0*d.w+x0:], p.y[(y0+dy)*d.w+x0+dx:], rows*d.w, n, (y1-y0+rows-1)/rows)
		} else {
			for y := y0; y < y1 && (best < 0 || s < best); y += rows {
				src := frame.Y[frame.YOffset(x0, y):][:n]
				ref := p.y[(y+dy)*d.w+x0+dx:][:n]
				for x, v := range src {
					s += absInt(int(v) - int(ref[x]))
				}
			}
		}
		if best < 0 || s < best {
			best, bx, by = s, dx, dy
		}
	}
	// Every other shift first (by every other row), then the eight around
	// the best (by all).
	step := 2
	if BlockCopyReach <= 2 {
		step = 1
	}
	if step > 1 {
		rows = 2
	}
	for dy := -BlockCopyReach; dy <= BlockCopyReach; dy += step {
		for dx := -BlockCopyReach; dx <= BlockCopyReach; dx += step {
			try(dx, dy)
		}
	}
	if best < 0 {
		return 0, 0, false
	}
	if step > 1 {
		cx, cy := bx, by
		if rows > 1 {
			// The coarse best again by all rows, to compare with.
			rows, best = 1, -1
			try(cx, cy)
			if best < 0 {
				return 0, 0, false
			}
		}
		for dy := -1; dy <= 1; dy++ {
			for dx := -1; dx <= 1; dx++ {
				try(cx+dx, cy+dy)
			}
		}
	}
	// Then the eight half pixels around the best whole one, the eight
	// quarter pixels around the best half (as BlockVideoSub allows).
	hx, hy := 4*bx, 4*by
	best16 := 16 * best
	for step := 2; step >= 4/BlockVideoSub && step >= 1 && !d.wholeOnly; step /= 2 {
		cx, cy := hx, hy
		for sy := -step; sy <= step; sy += step {
			for sx := -step; sx <= step; sx += step {
				ax, ay := cx+sx, cy+sy
				if sx == 0 && sy == 0 || self && ax == 0 && ay == 0 || absInt(ax) > 4*BlockCopyReach || absInt(ay) > 4*BlockCopyReach ||
					!copyInside(x0, y0, x1, y1, ax, ay, d.w, d.h) {
					continue
				}
				s := d.subSAD(p, frame, x0, y0, x1, y1, ax, ay, best16)
				if s < best16 {
					best16, hx, hy = s, ax, ay
				}
			}
		}
	}
	return hx, hy, d.tileMeanOff(p, frame, tx, ty, hx, hy, 0) <= limit
}

// subSAD is 16 times the luma error of the rectangle of frame against p
// shifted by ax, ay quarter pixels (weighted as subAt, unrounded), stopped
// once past stop: row by row on the slices.
func (d *BlockVideoDecoder) subSAD(p *videoPlanes, frame *image.YCbCr, x0, y0, x1, y1, ax, ay, stop int) int {
	ix, iy, fx, fy := ax>>2, ay>>2, ax&3, ay&3
	bx, by := min(fx, 1), min(fy, 1)
	if fx|fy != 0 && fx|fy == fx&2|fy&2 && x1-x0 == 16 && frame.SubsampleRatio == image.YCbCrSubsampleRatio444 &&
		frame.YStride == d.w && frame.Rect.Min == (image.Point{}) {
		// Half pixels by NEON: 16|2s - a - b| = 8 |...|, 4 |4s - ...|.
		r := (y0+iy)*d.w + x0 + ix
		if v, ok := halfSAD16(frame.Y[y0*d.w+x0:], p.y[r:], d.w, y1-y0, bx, by); ok {
			if bx == 1 && by == 1 {
				return 4 * v
			}
			return 8 * v
		}
	}
	w00, w01, w10, w11 := (4-fx)*(4-fy), fx*(4-fy), (4-fx)*fy, fx*fy
	n, s := x1-x0, 0
	for y := y0; y < y1 && s < stop; y++ {
		src := frame.Y[frame.YOffset(x0, y):][:n]
		r := (y+iy)*d.w + x0 + ix
		a, b := p.y[r:][:n], p.y[r+bx:][:n]
		c, e := p.y[r+by*d.w:][:n], p.y[r+by*d.w+bx:][:n]
		for x, v := range src {
			s += absInt(16*int(v) - (w00*int(a[x]) + w01*int(b[x]) + w10*int(c[x]) + w11*int(e[x])))
		}
	}
	return s
}

// A tile of a change frame: kept, coded in the atlas, or copied from the
// frame shown shifted.
const (
	tileKeep byte = iota
	tileCode
	tileCopy
	tileStore // from the tile store (BlockVideoStore): a tile shown before, by its index
)

// BlockVideoStore is how many tiles shown before both sides keep (whole
// 16x16 tiles, each coded one put first after its frame, each one taken
// moved first; emptied on keyframes and resyncs): a tile the coder would
// code anew goes as one of them within the change limit instead, by its
// index (storeBits). The coder looks only from the ladder below
// BlockVideoStoreBelow (where tiles come back: call1 q0 43% of those coded
// anew had been shown before, q40 under 1%).
const (
	BlockVideoStore = 256
	storeBits       = 8
)

var BlockVideoStoreBelow = 40

// storeTile is a tile of the store: Y, Cb, Cr, 16x16 each.
type storeTile [3][blockTile * blockTile]byte

// tileMap is a change frame's tiles: each one's mode, a copy's shift and
// luma offset. Range coded, the models carried from the map before (both
// sides alike; a keyframe starts them anew): whether it changed (its
// context the tiles left and above and the tile in the map before), then whether a copy (its context the tile left), then a
// copy's shift across and down (each in shiftUnit quarter pixels, a value of 0
// to 2 shiftReach in
// blockShiftBits bits; first, with BlockVideoRefs above 1, the kept
// frame it comes from in 2 bits), whether it has an offset, the offset (5
// bits, by twos from -copyOffsetMax; a copy in place has one). The stream
// ends short (rangeEncoder.finishShort: on the call 4.5 bytes a map fewer).
type tileMap struct {
	mode  []byte
	shift [][2]int8
	off   []int8   // a copy's luma offset (even, -copyOffsetMax to copyOffsetMax-2)
	ref   []byte   // the kept frame a copy comes from (0 the newest)
	store []uint16 // a tile from the store: its index
	// prev is the modes of the map before (the last change frame's, both
	// sides alike: a frame not sent codes none; a keyframe clears it).
	prev []byte
	// m is the map's models as the map before left them (alike: nil after
	// a keyframe, then new).
	m *tileModels
}

// models is the map's models, learnt from the maps since the keyframe.
func (t *tileMap) models() *tileModels {
	if t.m == nil {
		t.m = newTileModels()
	}
	return t.m
}

// restart forgets the maps before (a keyframe).
func (t *tileMap) restart() {
	clear(t.prev)
	t.m = nil
}

// atlasDims is the size of a change frame's atlas, as makeAtlas and
// makeSubtileAtlas make it: from its tiles (or subtiles) coded.
func atlasDims(modes []byte, sub map[int]videoSubtiles, tw int) (int, int) {
	if len(sub) > 0 {
		count := countSubtileCodes(modes, sub)
		cols := min(count, tw*2)
		if cols == 0 {
			return 0, 0
		}
		return cols * 8, (count + cols - 1) / cols * 8
	}
	n := 0
	for _, m := range modes {
		if m == tileCode {
			n++
		}
	}
	return min(n, tw) * blockTile, (n + tw - 1) / tw * blockTile
}

// atlasStrip is an atlas's BBL1 picture without what the decoder knows or
// can tell: no magic, width and height (aw x ah, the decoder's atlasDims);
// its block sizes and channel mask; each channel's block count (uvarint) and
// which of its five streams are not empty (5 bits) with each one's method
// (3 bits, atlasMethods), in whole bytes; then the streams' sizes (uvarints:
// the size unpacked, and for a packed stream the size stored), but the
// last stream's size stored, which is what is left; then the streams.
func atlasStrip(b []byte, aw, ah int) ([]byte, error) {
	if len(b) < 6 || string(b[:4]) != blockMagic {
		return nil, fmt.Errorf("block video: an atlas not BBL1")
	}
	pos := 6
	uv := func() (int, error) {
		v, k := binary.Uvarint(b[pos:])
		if k <= 0 || v > maxPayloadSize {
			return 0, fmt.Errorf("block video: a bad atlas")
		}
		pos += k
		return int(v), nil
	}
	w, err := uv()
	if err != nil {
		return nil, err
	}
	h, err := uv()
	if err != nil {
		return nil, err
	}
	if w != aw || h != ah {
		return nil, fmt.Errorf("block video: an atlas of %dx%d, not %dx%d", w, h, aw, ah)
	}
	nc := atlasChannels(b[5])
	blocks := make([]int, nc)
	streams := make([][5]atlasStream, nc)
	for c := range nc {
		if blocks[c], err = uv(); err != nil {
			return nil, err
		}
		for k := range 5 {
			st := &streams[c][k]
			if st.size, err = uv(); err != nil {
				return nil, err
			}
			if st.size == 0 {
				continue
			}
			if pos >= len(b) {
				return nil, fmt.Errorf("block video: a bad atlas")
			}
			st.method, st.stored = b[pos], st.size
			pos++
			if st.method != methodRaw {
				if st.stored, err = uv(); err != nil {
					return nil, err
				}
			}
			if st.stored > len(b)-pos {
				return nil, fmt.Errorf("block video: a bad atlas")
			}
			st.data = b[pos : pos+st.stored]
			pos += st.stored
		}
	}
	if pos != len(b) {
		return nil, fmt.Errorf("block video: a bad atlas")
	}
	lastC, lastK := atlasLast(streams)
	out := []byte{b[4], b[5]}
	for c := range nc {
		out = binary.AppendUvarint(out, uint64(blocks[c]))
		var v uint32
		nb := 5
		for k := range 5 {
			if streams[c][k].size > 0 {
				v |= 1 << k
			}
		}
		for k := range 5 {
			if st := &streams[c][k]; st.size > 0 {
				i := atlasMethodIndex(st.method)
				if i < 0 {
					return nil, fmt.Errorf("block video: an atlas stream's method %d not in atlasMethods", st.method)
				}
				v |= uint32(i) << nb
				nb += 3
			}
		}
		for i := 0; i < (nb+7)/8; i++ {
			out = append(out, byte(v>>(8*i)))
		}
	}
	for c := range nc {
		for k := range 5 {
			st := &streams[c][k]
			if st.size == 0 {
				continue
			}
			last := c == lastC && k == lastK
			if st.method != methodRaw || !last {
				out = binary.AppendUvarint(out, uint64(st.size))
			}
			if st.method != methodRaw && !last {
				out = binary.AppendUvarint(out, uint64(st.stored))
			}
		}
	}
	for c := range nc {
		for k := range 5 {
			out = append(out, streams[c][k].data...)
		}
	}
	return out, nil
}

// atlasRestore is atlasStrip undone: the BBL1 picture.
func atlasRestore(p []byte, aw, ah int) ([]byte, error) {
	if len(p) < 2 || aw <= 0 || ah <= 0 {
		return nil, fmt.Errorf("block video: a bad atlas")
	}
	bad := fmt.Errorf("block video: a bad atlas")
	pos := 2
	uv := func() (int, error) {
		v, k := binary.Uvarint(p[pos:])
		if k <= 0 || v > maxPayloadSize {
			return 0, bad
		}
		pos += k
		return int(v), nil
	}
	nc := atlasChannels(p[1])
	blocks := make([]int, nc)
	streams := make([][5]atlasStream, nc)
	var err error
	for c := range nc {
		if blocks[c], err = uv(); err != nil {
			return nil, err
		}
		if pos >= len(p) {
			return nil, bad
		}
		present := int(p[pos] & 31)
		nbytes := (5 + 3*bits.OnesCount(uint(present)) + 7) / 8
		if pos+nbytes > len(p) {
			return nil, bad
		}
		var v uint32
		for i := range nbytes {
			v |= uint32(p[pos+i]) << (8 * i)
		}
		pos += nbytes
		nb := 5
		for k := range 5 {
			if present>>k&1 == 1 {
				streams[c][k].on = true
				streams[c][k].method = atlasMethods[v>>nb&7]
				nb += 3
			}
		}
	}
	lastC, lastK := atlasLast(streams)
	sum := 0
	for c := range nc {
		for k := range 5 {
			st := &streams[c][k]
			if !st.on {
				continue
			}
			last := c == lastC && k == lastK
			if st.method != methodRaw || !last {
				if st.size, err = uv(); err != nil {
					return nil, err
				}
				if st.size == 0 {
					return nil, bad
				}
			}
			st.stored = st.size
			if st.method != methodRaw && !last {
				if st.stored, err = uv(); err != nil {
					return nil, err
				}
			}
			if !last {
				sum += st.stored
			}
		}
	}
	if lastC >= 0 {
		st := &streams[lastC][lastK]
		st.stored = len(p) - pos - sum
		if st.stored <= 0 {
			return nil, bad
		}
		if st.method == methodRaw {
			st.size = st.stored
		}
	} else if pos != len(p) {
		return nil, bad
	}
	out := append([]byte(blockMagic), p[0], p[1])
	out = binary.AppendUvarint(out, uint64(aw))
	out = binary.AppendUvarint(out, uint64(ah))
	for c := range nc {
		out = binary.AppendUvarint(out, uint64(blocks[c]))
		for k := range 5 {
			st := &streams[c][k]
			if !st.on {
				out = append(out, 0)
				continue
			}
			if st.stored > len(p)-pos {
				return nil, bad
			}
			out = binary.AppendUvarint(out, uint64(st.size))
			out = append(out, st.method)
			if st.method != methodRaw {
				out = binary.AppendUvarint(out, uint64(st.stored))
			}
			out = append(out, p[pos:pos+st.stored]...)
			pos += st.stored
		}
	}
	return out, nil
}

// atlasStream is a stream of an atlas's picture.
type atlasStream struct {
	on           bool
	size, stored int
	method       byte
	data         []byte
}

// atlasMethods are the block streams' methods, an atlas's description
// naming each in 3 bits.
var atlasMethods = [8]byte{methodRaw, methodByteRange, methodContrastRange, methodCtxBits, methodCtxDelta, methodCtxMask, methodCtxRange, methodPalette}

func atlasMethodIndex(m byte) int {
	for i, x := range atlasMethods {
		if x == m {
			return i
		}
	}
	return -1
}

// atlasChannels is how many channels a BBL1 channel mask names.
func atlasChannels(mask byte) int {
	n := 0
	for _, f := range []byte{channelFlagY, channelFlagCb, channelFlagCr} {
		if mask&f != 0 {
			n++
		}
	}
	return n
}

// atlasLast is the last stream not empty (-1, -1: none).
func atlasLast(streams [][5]atlasStream) (int, int) {
	lc, lk := -1, -1
	for c := range streams {
		for k := range 5 {
			if streams[c][k].size > 0 || streams[c][k].on {
				lc, lk = c, k
			}
		}
	}
	return lc, lk
}

func (t *tileMap) resize(n int) {
	if len(t.mode) != n {
		t.mode, t.shift, t.off, t.ref = make([]byte, n), make([][2]int8, n), make([]int8, n), make([]byte, n)
		t.store = make([]uint16, n)
		t.prev = make([]byte, n)
		t.m = nil
	}
}

// copyOffsetMax bounds a copy's luma offset (coded in 5 bits, by twos).
const copyOffsetMax = 32

// BlockVideoCopyTolerance: a copy takes its neighbour's shift when that
// errs at most this many percent more than the best found (0: not).
var BlockVideoCopyTolerance = 5

// BlockVideoChatBelow: with Chat, the block qualities below this go as the
// chat mode (EncodeLadder). Chat against the plain (2026-11-23, 300
// frames, the ladder before): call1 video q50 -26%, q60 -21%, q70 -6%, q80
// (block q70) +0.6%; call3 -21%, -30%, -22%, -12%; its colour's PSNR above
// the plain's at each; above smaller for a worse picture (its colour in 5
// bits).
var BlockVideoChatBelow = 71

// BlockVideoSubtilesBelow: the video's qualities below this split changed
// tiles into 8x8 subtiles (EncodeLadder). Above, the subtiles' map costs
// more than they save: on the call without them q20 290 B a frame at
// 30.10 dB against 269 B at 29.68, q40 469 B 31.85 dB against 414 B
// 31.30, q60 998 B 33.49 dB against 835 B 32.99 (+0.2 to +0.35 dB at the
// same size); at q0 they win (226 B 26.70 dB against 256 B 26.66).
var BlockVideoSubtilesBelow = 20

// BlockVideoOffsets: a copy may add a luma offset (the camera's exposure
// changing), and copy in place with one. On the call (hold 25 / 40):
// block q12 759 / 288 -> 737 / 274 B a frame, q26 589 / 296 -> 556 / 281,
// q50 3536 / 1103 -> 3443 / 1026.
var BlockVideoOffsets = true

// tileModels are the map's probabilities.
type tileModels struct {
	changed [8]uint16 // by the tiles left and above, and the one before
	copy    [2]uint16
	shift   [2][]uint16
	hasOff  uint16
	off     [32]uint16
	ref     [4]uint16
	same    [2]uint16 // a copy as its neighbour's (left, above)
	stored  uint16    // a tile not copied from the store
	index   [1 << storeBits]uint16
}

func newTileModels() *tileModels {
	m := new(tileModels)
	for i := range m.changed {
		m.changed[i] = 1024
	}
	// A tile with nothing changed around it nor before it: about 2% of them
	// change (call3), not half.
	m.changed[0] = 2007
	for i := range m.copy {
		m.copy[i] = 1024
	}
	m.hasOff = 1024
	m.ref = [4]uint16{1024, 1024, 1024, 1024}
	m.same = [2]uint16{1024, 1024}
	m.stored = 1900 // rare
	for i := range m.index {
		m.index[i] = 1024
	}
	for i := range m.off {
		m.off[i] = 1024
	}
	for k := range m.shift {
		m.shift[k] = make([]uint16, 1<<blockShiftBits())
		for i := range m.shift[k] {
			m.shift[k][i] = 1024
		}
	}
	return m
}

func (t *tileMap) ctx(i, tw int) (changed, copied int) {
	if i%tw > 0 && t.mode[i-1] != tileKeep {
		changed = 1
	}
	if i >= tw && t.mode[i-tw] != tileKeep {
		changed += 2
	}
	if t.prev[i] != tileKeep {
		changed += 4
	}
	if i%tw > 0 && t.mode[i-1] == tileCopy {
		copied = 1
	}
	return changed, copied
}

// near is the copy a copy is predicted by: the tile left of i if a copy,
// else the one above (which: 0, 1), or -1.
func (t *tileMap) near(i, tw int) (int, int) {
	if i%tw > 0 && t.mode[i-1] == tileCopy {
		return i - 1, 0
	}
	if i >= tw && t.mode[i-tw] == tileCopy {
		return i - tw, 1
	}
	return -1, 0
}

func (t *tileMap) encode(tw int) []byte {
	e := rangeEncoder{span: ^uint32(0)}
	m := t.models()
	for i, mode := range t.mode {
		c, k := t.ctx(i, tw)
		e.bit(&m.changed[c], b2u(mode != tileKeep))
		if mode == tileKeep {
			continue
		}
		e.bit(&m.copy[k], b2u(mode == tileCopy))
		if mode != tileCopy {
			e.bit(&m.stored, b2u(mode == tileStore))
			if mode == tileStore {
				v, node := int(t.store[i]), 1
				for bit := storeBits - 1; bit >= 0; bit-- {
					b := uint32(v>>bit) & 1
					e.bit(&m.index[node], b)
					node = node*2 + int(b)
				}
			}
			continue
		}
		// A copy as its neighbour's (its frame, shift, offset) in a bit.
		if j, s := t.near(i, tw); j >= 0 {
			same := t.ref[i] == t.ref[j] && t.shift[i] == t.shift[j] && t.off[i] == t.off[j]
			e.bit(&m.same[s], b2u(same))
			if same {
				continue
			}
		}
		if BlockVideoRefs > 1 {
			v, node := int(t.ref[i]), 1
			for bit := 1; bit >= 0; bit-- {
				b := uint32(v>>bit) & 1
				e.bit(&m.ref[node], b)
				node = node*2 + int(b)
			}
		}
		for a := 0; a < 2; a++ {
			v, node := int(t.shift[i][a])/shiftUnit()+shiftReach(), 1
			for bit := blockShiftBits() - 1; bit >= 0; bit-- {
				b := uint32(v>>bit) & 1
				e.bit(&m.shift[a][node], b)
				node = node*2 + int(b)
			}
		}
		e.bit(&m.hasOff, b2u(t.off[i] != 0))
		if t.off[i] != 0 {
			v, node := (int(t.off[i])+copyOffsetMax)/2, 1
			for bit := 4; bit >= 0; bit-- {
				b := uint32(v>>bit) & 1
				e.bit(&m.off[node], b)
				node = node*2 + int(b)
			}
		}
	}
	copy(t.prev, t.mode)
	return e.finishShort()
}

// tileDecoder reads a rangeEncoder's bits.
type tileDecoder struct {
	span, code uint32
	src        []byte
	pos        int
	err        error
}

func (r *tileDecoder) bit(p *uint16) uint32 {
	bound := (r.span >> 11) * uint32(*p)
	var b uint32
	if r.code < bound {
		r.span = bound
		*p += (2048 - *p) >> 5
	} else {
		b = 1
		r.code -= bound
		r.span -= bound
		*p -= *p >> 5
	}
	if r.span < 1<<24 {
		r.span <<= 8
		r.code = r.code<<8 | uint32(r.next())
	}
	return b
}

// next is the next byte, 0 past the end (rangeEncoder.finishShort).
func (r *tileDecoder) next() byte {
	if r.pos == len(r.src) {
		return 0
	}
	r.pos++
	return r.src[r.pos-1]
}

func (t *tileMap) decode(src []byte, tw int) error {
	// The stream's first byte (always 0) is not sent: four bytes start it.
	r := tileDecoder{span: ^uint32(0), src: src}
	for range 4 {
		r.code = r.code<<8 | uint32(r.next())
	}
	m := t.models()
	for i := range t.mode {
		c, k := t.ctx(i, tw)
		t.mode[i] = tileKeep
		if r.bit(&m.changed[c]) == 0 {
			continue
		}
		t.mode[i] = tileCode
		if r.bit(&m.copy[k]) == 0 {
			if r.bit(&m.stored) == 1 {
				t.mode[i] = tileStore
				node := 1
				for range storeBits {
					node = node*2 + int(r.bit(&m.index[node]))
				}
				t.store[i] = uint16(node - 1<<storeBits)
			}
			continue
		}
		t.mode[i] = tileCopy
		if j, s := t.near(i, tw); j >= 0 && r.bit(&m.same[s]) == 1 {
			t.ref[i], t.shift[i], t.off[i] = t.ref[j], t.shift[j], t.off[j]
			if r.err != nil {
				return r.err
			}
			continue
		}
		t.ref[i] = 0
		if BlockVideoRefs > 1 {
			node := 1
			for bit := 0; bit < 2; bit++ {
				node = node*2 + int(r.bit(&m.ref[node]))
			}
			t.ref[i] = byte(node - 4)
		}
		for a := 0; a < 2; a++ {
			node, nb := 1, blockShiftBits()
			for bit := 0; bit < nb; bit++ {
				node = node*2 + int(r.bit(&m.shift[a][node]))
			}
			v := node - 1<<nb - shiftReach()
			if v < -shiftReach() || v > shiftReach() {
				return fmt.Errorf("block video: a bad copy shift")
			}
			t.shift[i][a] = int8(v * shiftUnit())
		}
		t.off[i] = 0
		if r.bit(&m.hasOff) == 1 {
			node := 1
			for bit := 0; bit < 5; bit++ {
				node = node*2 + int(r.bit(&m.off[node]))
			}
			t.off[i] = int8((node-32)*2 - copyOffsetMax)
		}
		if r.err != nil {
			return r.err
		}
	}
	if r.err != nil {
		return r.err
	}
	copy(t.prev, t.mode)
	return nil
}

// VideoCopy is a change frame's copied tile: its place, shift (quarter
// pixels), luma offset and the kept frame it comes from.
type VideoCopy struct {
	X, Y, DX, DY, Off, Ref int
}

// LastCopies are the copied tiles of the change frame the last Decode
// decoded (nil for a keyframe): for tests (tests/tmp/vcopies).
func (d *BlockVideoDecoder) LastCopies() []VideoCopy {
	var out []VideoCopy
	if !d.lastChange {
		return nil
	}
	for i, m := range d.tiles.mode {
		if m == tileCopy {
			out = append(out, VideoCopy{i % d.tilesW, i / d.tilesW, int(d.tiles.shift[i][0]), int(d.tiles.shift[i][1]), int(d.tiles.off[i]), int(d.tiles.ref[i])})
		}
	}
	return out
}

// keepHistory keeps the frame shown as frame num (BlockVideoHistory).
func (d *BlockVideoDecoder) keepHistory(num uint32) {
	if BlockVideoHistory <= 0 || d.y == nil {
		return
	}
	var e numberedPlanes
	if len(d.hist) >= BlockVideoHistory {
		e = d.hist[0] // its buffers again
		d.hist = append(d.hist[:0], d.hist[1:]...)
	}
	e.num = num
	e.p.y, e.p.cb, e.p.cr = append(e.p.y[:0], d.y...), append(e.p.cb[:0], d.cb...), append(e.p.cr[:0], d.cr...)
	e.kinds = append(e.kinds[:0], d.kinds...)
	d.hist = append(d.hist, e)
}

// kindsAt is frame num's block sizes (the shown ones when not kept).
func (d *BlockVideoDecoder) kindsAt(num uint32) []byte {
	for i := range d.hist {
		if e := &d.hist[i]; e.num == num && len(e.kinds) == len(d.kinds) {
			return e.kinds
		}
	}
	return d.kinds
}

// history is frame num's picture kept (nil: not kept, or of another size).
func (d *BlockVideoDecoder) history(num uint32) *videoPlanes {
	for i := range d.hist {
		if e := &d.hist[i]; e.num == num && len(e.p.y) == d.w*d.h {
			return &e.p
		}
	}
	return nil
}

// storeFind is the store's tile nearest the camera's tile (tx, ty) of frame
// (as tileMeanOff measures: |dY| + |dCb| + |dCr| over the tile) within l,
// a whole tile only.
func (d *BlockVideoDecoder) storeFind(frame *image.YCbCr, tx, ty, l int) (int, bool) {
	x0, y0 := tx*blockTile, ty*blockTile
	if x0+blockTile > d.w || y0+blockTile > d.h {
		return 0, false
	}
	best, bi := l+1, -1
	for i := range d.store {
		e := &d.store[i]
		s := 0
		for y := 0; y < blockTile && s < best; y++ {
			fy := frame.Y[frame.YOffset(x0, y0+y):]
			c := frame.COffset(x0, y0+y)
			fb, fr := frame.Cb[c:], frame.Cr[c:]
			r := y * blockTile
			for x := 0; x < blockTile; x++ {
				s += absInt(int(fy[x])-int(e[0][r+x])) + absInt(int(fb[x])-int(e[1][r+x])) + absInt(int(fr[x])-int(e[2][r+x]))
			}
		}
		if s < best {
			best, bi = s, i
		}
	}
	return bi, bi >= 0
}

// storePaste draws the store's tile i over the frame shown's (x0, y0, x1,
// y1): the store as it was at the frame's start (storeUpdate reorders it
// after).
func (d *BlockVideoDecoder) storePaste(i, x0, y0, x1, y1 int) error {
	if i >= len(d.store) || x1-x0 != blockTile || y1-y0 != blockTile {
		return fmt.Errorf("block video: a tile from the store not there")
	}
	e := &d.store[i]
	for y := 0; y < blockTile; y++ {
		o, r := (y0+y)*d.w+x0, y*blockTile
		copy(d.y[o:o+blockTile], e[0][r:r+blockTile])
		copy(d.cb[o:o+blockTile], e[1][r:r+blockTile])
		copy(d.cr[o:o+blockTile], e[2][r:r+blockTile])
	}
	if d.track {
		k := &d.storeKinds[i]
		for cy := range 4 {
			copy(d.kinds[(y0/4+cy)*d.kw+x0/4:][:4], k[cy*4:cy*4+4])
		}
	}
	d.dirty, d.dispOK = true, false
	return nil
}

// storeUpdate reorders the store after a frame: the whole tiles coded in it
// first (in the tiles' order, as shown now), then those it took from the
// store, then the rest as they were; at most BlockVideoStore.
func (d *BlockVideoDecoder) storeUpdate() {
	next, nextK := d.storeNext[:0], d.storeNextK[:0]
	taken := d.storeTaken[:0]
	for range d.store {
		taken = append(taken, false)
	}
	tw := d.tilesW
	for i, mode := range d.tiles.mode {
		x0, y0 := (i%tw)*blockTile, (i/tw)*blockTile
		if mode != tileCode || x0+blockTile > d.w || y0+blockTile > d.h {
			continue
		}
		var e storeTile
		for y := 0; y < blockTile; y++ {
			o, r := (y0+y)*d.w+x0, y*blockTile
			copy(e[0][r:r+blockTile], d.y[o:o+blockTile])
			copy(e[1][r:r+blockTile], d.cb[o:o+blockTile])
			copy(e[2][r:r+blockTile], d.cr[o:o+blockTile])
		}
		next = append(next, e)
		var k [16]byte
		if d.track {
			for cy := range 4 {
				copy(k[cy*4:cy*4+4], d.kinds[(y0/4+cy)*d.kw+x0/4:])
			}
		}
		nextK = append(nextK, k)
	}
	for i, mode := range d.tiles.mode {
		if j := int(d.tiles.store[i]); mode == tileStore && j < len(d.store) && !taken[j] {
			taken[j] = true
			next, nextK = append(next, d.store[j]), append(nextK, d.storeKinds[j])
		}
	}
	for j := range d.store {
		if !taken[j] && len(next) < BlockVideoStore {
			next, nextK = append(next, d.store[j]), append(nextK, d.storeKinds[j])
		}
	}
	n := min(len(next), BlockVideoStore)
	d.store, d.storeKinds = append(d.store[:0], next[:n]...), append(d.storeKinds[:0], nextK[:n]...)
	d.storeNext, d.storeNextK, d.storeTaken = next, nextK, taken
}
