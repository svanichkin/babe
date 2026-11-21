package classic

import (
	"encoding/binary"
	"fmt"
	"image"
	"image/color"
	"math"

	say "github.com/svanichkin/Babe/third_party/saycodec"
)

// Say's cells below the classic mode's lowest qualities (Encoder.ClassicSay,
// -csay=s, experimental): the picture as one frame of Say's terminal codec
// (third_party/saycodec), cells of about 4s x 8s pixels, each a glyph and
// two colours of the frame's palette (Y 6 bits, Cb and Cr 5), the fields
// coded as the cell to the left or above, the colours' numbers against the
// cell above's (the palette sorted by brightness). At the bottom it beats
// the classic mode's three channels of blocks: one structure for colour, a
// richer palette, cheaper contexts.
//
// The picture is first resampled by area to exactly the cells' pixels
// (cols·4 x rows·8: Say samples single pixels and crops to its aspect),
// the decoder draws the cells and brings them back to the picture's size,
// repeating pixels. Cells are never finer than the picture: at most w/4 x
// h/8 of them (s below 1 is s 1), more would only be averaged back to the
// same pixels, slower and, past s 0.7, worse than the classic mode at the
// same size.
//
// Say codes a frame in one thread, its time following its cells: a picture
// of many cells is cut across into stripes (sayStripes, at most 4, by the
// number of cells alone, so a file is the same on any machine), each a
// frame of its own with its own palette, coded and decoded at once. The
// file: classicSayMagic, the width and height (uint32 big-endian), the
// number of stripes (a byte), the length of each stripe but the last
// (uint32 big-endian), the stripes' frames, top to bottom.
const classicSayMagic = "BSAY"

// SayGrid is the cells across and down of a w x h picture as Say's cells
// at scale s (Encoder.ClassicSay): no more than the picture's 4x8 blocks
// (rounded down) and Say's limits.
func SayGrid(w, h int, s float64) (cols, rows int) { return sayGrid(w, h, s) }

// sayGrid is SayGrid.
func sayGrid(w, h int, s float64) (cols, rows int) {
	cols = max(1, min(say.MaxFrameCols, w/4, int(math.Round(float64(w)/(4*s)))))
	rows = max(1, min(say.MaxFrameRows, h/8, int(math.Round(float64(h)/(8*s)))))
	return cols, rows
}

// areaTaps are the source pixels each target pixel of one axis averages: k
// of them for every target (the most any takes), the i-th target's from
// k*i in idx (source pixels) and wt (weights, summing to 256: each the
// share of the target's span the source pixel covers; a target taking
// fewer has the rest at weight 0 on its last).
type areaTaps struct {
	src, dst, k int
	idx         []int32
	wt          []uint32
}

// sayScratch keeps the buffers of Say's pictures between them (an Encoder
// or Decoder on a camera's frames): a frame's megabytes made anew each time
// cost as much in the collector as the work.
type sayScratch struct {
	yp, cbp, crp, out, glyphs []byte
	vacc                      [sayBands][3][]uint16 // a band's rows summed down, per plane
	rows                      [sayBands][]uint32    // a band's row of cell pixels (RGBA)
	vrows                     [sayBands][][]byte    // a band's source rows of one target row
	vwts                      [sayBands][]uint16    // and their weights
	rgb                       [][2]uint32           // a cell's background and foreground, RGBA
	ycw                       [][2]uint32           // the same as Y | Cb<<8 | Cr<<16 (DecodeNative)
	tx, ty                    areaTaps
	encs                      [4]*say.Encoder // per stripe, restarted for each picture
}

// set makes t the taps from src to dst pixels (kept when they are).
func (t *areaTaps) set(src, dst int) {
	if t.src == src && t.dst == dst {
		return
	}
	t.src, t.dst = src, dst
	f := float64(src) / float64(dst)
	span := func(d int) (x0, x1 float64, a, b int) {
		x0, x1 = float64(d)*f, float64(d+1)*f
		return x0, x1, int(x0), min(src, int(math.Ceil(x1)))
	}
	t.k = 1
	for d := range dst {
		_, _, a, b := span(d)
		t.k = max(t.k, b-a)
	}
	t.idx, t.wt = grow(t.idx, dst*t.k), grow(t.wt, dst*t.k)
	for d := range dst {
		x0, x1, a, b := span(d)
		// The weights from the rounded running share: whole 256 in all.
		prev := 0
		for j := range t.k {
			s := min(a+j, b-1)
			cum := 256
			if a+j < b-1 {
				cum = int(math.Round((min(x1, float64(s+1)) - x0) / f * 256))
			}
			t.idx[d*t.k+j], t.wt[d*t.k+j] = int32(s), uint32(cum-prev)
			prev = cum
		}
	}
}

// sayStripeCells is about the most cells a stripe takes: Say's time
// follows its cells (0.12 us a cell to encode, 0.06 to decode), and below
// it a stripe's own palette and broken context cost more than they save.
const sayStripeCells = 2600

// sayStripes is the number of stripes of a grid: by the cells alone.
func sayStripes(cols, rows int) int {
	return max(1, min(4, rows/8, (cols*rows+sayStripeCells/2)/sayStripeCells))
}

// sayBands is the number of row bands the resampling and the drawing are
// split into (results the same for any number).
const sayBands = 4

// band is the rows [lo, hi) of band b of n over rows.
func band(b, n, rows int) (lo, hi int) {
	return b * rows / n, (b + 1) * rows / n
}

// resample averages the planes of a sw x sh picture into dw x dh pixels of
// Say's three bytes (each the mean of the source area it covers): down the
// columns first, each target row the weighted sum of its source rows (8.8
// fixed point, whole rows at once: vsum), then along the row (in integers,
// both exact, so the order changes nothing), in row bands at once. The
// result is z.out.
func (z *sayScratch) resample(planes [3][]byte, sw, sh, dw, dh int) []byte {
	z.tx.set(sw, dw)
	z.ty.set(sh, dh)
	z.out = grow(z.out, 3*dw*dh)
	for b := range sayBands {
		for c := range 3 {
			z.vacc[b][c] = grow(z.vacc[b][c], sw)
		}
		z.vrows[b] = grow(z.vrows[b], z.ty.k)
		z.vwts[b] = grow(z.vwts[b], z.ty.k)
	}
	runParallel(sayBands, true, func(b int) {
		lo, hi := band(b, sayBands, dh)
		ty, rows, wts, acc := &z.ty, z.vrows[b], z.vwts[b], &z.vacc[b]
		for d := lo; d < hi; d++ {
			// Taps of weight 0 (a target taking fewer source rows) left out.
			k := 0
			for j := d * ty.k; j < (d+1)*ty.k; j++ {
				if ty.wt[j] != 0 {
					wts[k] = uint16(ty.wt[j])
					k++
				}
			}
			for c, pl := range planes {
				k = 0
				for j := d * ty.k; j < (d+1)*ty.k; j++ {
					if ty.wt[j] != 0 {
						y := int(ty.idx[j])
						rows[k] = pl[y*sw : (y+1)*sw]
						k++
					}
				}
				vsum(rows[:k], wts[:k], acc[c])
			}
			z.tx.hsum3(acc, z.out[3*dw*d:3*dw*(d+1)])
		}
	})
	return z.out
}

// hsum3 averages three rows of 8.8 fixed point values along t into o, Say's
// three bytes a pixel (rounded: the sums of both passes over 2^16).
func (t *areaTaps) hsum3(acc *[3][]uint16, o []byte) {
	a, b, c := acc[0][:t.src], acc[1][:t.src], acc[2][:t.src]
	idx, wt := t.idx[:t.dst*t.k], t.wt[:t.dst*t.k]
	const half = 1 << 15
	switch t.k {
	case 2:
		for d := range t.dst {
			i, j := idx[2*d], idx[2*d+1]
			w0, w1 := wt[2*d], wt[2*d+1]
			p := o[3*d : 3*d+3 : 3*d+3]
			p[0] = byte((w0*uint32(a[i]) + w1*uint32(a[j]) + half) >> 16)
			p[1] = byte((w0*uint32(b[i]) + w1*uint32(b[j]) + half) >> 16)
			p[2] = byte((w0*uint32(c[i]) + w1*uint32(c[j]) + half) >> 16)
		}
	case 3:
		for d := range t.dst {
			i, j, l := idx[3*d], idx[3*d+1], idx[3*d+2]
			w0, w1, w2 := wt[3*d], wt[3*d+1], wt[3*d+2]
			p := o[3*d : 3*d+3 : 3*d+3]
			p[0] = byte((w0*uint32(a[i]) + w1*uint32(a[j]) + w2*uint32(a[l]) + half) >> 16)
			p[1] = byte((w0*uint32(b[i]) + w1*uint32(b[j]) + w2*uint32(b[l]) + half) >> 16)
			p[2] = byte((w0*uint32(c[i]) + w1*uint32(c[j]) + w2*uint32(c[l]) + half) >> 16)
		}
	default:
		k := t.k
		for d := range t.dst {
			var s0, s1, s2 uint32 = half, half, half
			for j := d * k; j < (d+1)*k; j++ {
				i, w := idx[j], wt[j]
				s0, s1, s2 = s0+w*uint32(a[i]), s1+w*uint32(b[i]), s2+w*uint32(c[i])
			}
			p := o[3*d : 3*d+3 : 3*d+3]
			p[0], p[1], p[2] = byte(s0>>16), byte(s1>>16), byte(s2>>16)
		}
	}
}

// encode codes img as Say's cells of about 4s x 8s.
//
// direct (Encoder.ClassicSayDirect, -csaydirect, experimental): nothing
// resampled, each cell pixel the picture's pixel under its centre.
func (z *sayScratch) encode(img image.Image, s float64, direct bool) ([]byte, error) {
	b := img.Bounds()
	w, h := b.Dx(), b.Dy()
	// The picture as planes of Y, Cb, Cr, brought to the cells' pixels as
	// Say's packed three bytes: the averaging is linear, the same in RGB.
	z.yp, z.cbp, z.crp = grow(z.yp, w*h), grow(z.cbp, w*h), grow(z.crp, w*h)
	yp, cbp, crp := z.yp, z.cbp, z.crp
	extractYCbCrPlanesIntoSerial(img, yp, cbp, crp)
	cols, rows := sayGrid(w, h, s)
	cw, ch := 4*cols, 8*rows
	var data []byte
	switch {
	case cw == w && ch == h:
		z.out = grow(z.out, 3*w*h)
		runParallel(sayBands, true, func(b int) {
			lo, hi := band(b, sayBands, h)
			interleave3(z.out[3*lo*w:3*hi*w], yp[lo*w:hi*w], cbp[lo*w:hi*w], crp[lo*w:hi*w])
		})
		data = z.out
	case direct:
		// Each cell pixel the picture's pixel under its centre.
		z.out = grow(z.out, 3*cw*ch)
		xs := make([]int, cw)
		for x := range xs {
			xs[x] = min(w-1, (2*x+1)*w/(2*cw))
		}
		runParallel(sayBands, true, func(b int) {
			lo, hi := band(b, sayBands, ch)
			for y := lo; y < hi; y++ {
				r := min(h-1, (2*y+1)*h/(2*ch)) * w
				o := z.out[3*y*cw : 3*(y+1)*cw]
				for x, sx := range xs {
					i, p := r+sx, o[3*x:3*x+3:3*x+3]
					p[0], p[1], p[2] = yp[i], cbp[i], crp[i]
				}
			}
		})
		data = z.out
	default:
		data = z.resample([3][]byte{yp, cbp, crp}, w, h, cw, ch)
	}
	n := sayStripes(cols, rows)
	frames := make([][]byte, n)
	errs := make([]error, n)
	runParallel(n, true, func(k int) {
		r0, r1 := band(k, n, rows)
		if z.encs[k] == nil {
			z.encs[k] = say.NewEncoder(false, 0, 0, false)
		}
		e := z.encs[k]
		e.Restart() // each picture a keyframe of its own
		frames[k], errs[k] = e.Encode(say.Frame{Data: data[3*cw*8*r0 : 3*cw*8*r1], Width: cw, Height: 8 * (r1 - r0)}, cols, r1-r0)
	})
	size := 13 + 4*(n-1)
	for k, f := range frames {
		if errs[k] != nil {
			return nil, errs[k]
		}
		size += len(f)
	}
	out := make([]byte, 0, size)
	out = append(out, classicSayMagic...)
	out = binary.BigEndian.AppendUint32(out, uint32(w))
	out = binary.BigEndian.AppendUint32(out, uint32(h))
	out = append(out, byte(n))
	for _, f := range frames[:n-1] {
		out = binary.BigEndian.AppendUint32(out, uint32(len(f)))
	}
	for _, f := range frames {
		out = append(out, f...)
	}
	return out, nil
}

// sayPatterns are Say's glyph shapes by their number in a frame.
var sayPatterns = func() (p [256]uint32) {
	for i, cp := range say.GlyphCodepoints() {
		p[i], _ = say.GlyphPattern(cp)
	}
	return p
}()

// decode draws Say's cells and brings them to the picture's size, each
// pixel the cell pixel at its corner (a file with cells finer than the
// picture, which the encoder no longer makes, is drawn the same way).
//
// nearest (Decoder.SayNearest, -saynearest, experimental): the cell pixel
// under each pixel's centre.
// decode draws Say's cells of data into RGBA, or into d's planes when d
// asks for them (DecodeNative; the RGBA returned then is empty).
func (z *sayScratch) decode(data []byte, nearest bool, d *Decoder) (*image.RGBA, error) {
	if len(data) < 13 {
		return nil, fmt.Errorf("classic: truncated %s", classicSayMagic)
	}
	w, h := int(binary.BigEndian.Uint32(data[4:])), int(binary.BigEndian.Uint32(data[8:]))
	if err := checkImageSize(w, h); err != nil {
		return nil, err
	}
	n := int(data[12])
	if n < 1 || n > 4 || len(data) < 13+4*(n-1) {
		return nil, fmt.Errorf("classic: bad %s stripes", classicSayMagic)
	}
	parts := make([][]byte, n)
	rest := data[13+4*(n-1):]
	for k := range n - 1 {
		l := int(binary.BigEndian.Uint32(data[13+4*k:]))
		if l > len(rest) {
			return nil, fmt.Errorf("classic: truncated %s stripe", classicSayMagic)
		}
		parts[k], rest = rest[:l], rest[l:]
	}
	parts[n-1] = rest
	frames := make([]*say.TextFrame, n)
	errs := make([]error, n)
	runParallel(n, true, func(k int) {
		frames[k], errs[k] = say.NewDecoder().Decode(parts[k])
	})
	cols, rows := 0, 0
	for k, f := range frames {
		if errs[k] != nil {
			return nil, errs[k]
		}
		if k > 0 && f.Cols != cols {
			return nil, fmt.Errorf("classic: %s stripes of %d and %d cells across", classicSayMagic, cols, f.Cols)
		}
		cols, rows = f.Cols, rows+f.Rows
	}
	// Each cell's glyph and two colours as RGBA words, once, the stripes
	// one after another.
	z.glyphs = grow(z.glyphs, cols*rows)
	z.rgb = grow(z.rgb, cols*rows)
	at := make([]int, n)
	for k := 1; k < n; k++ {
		at[k] = at[k-1] + frames[k-1].Cols*frames[k-1].Rows
	}
	rgba := func(c []byte) uint32 {
		r, g, b := color.YCbCrToRGB(c[0], c[1], c[2])
		return uint32(r) | uint32(g)<<8 | uint32(b)<<16 | 255<<24
	}
	ycc := d != nil && d.yccWanted
	if ycc {
		z.ycw = grow(z.ycw, cols*rows)
	}
	runParallel(n, true, func(k int) {
		tf := frames[k]
		copy(z.glyphs[at[k]:], tf.Glyphs[:tf.Cols*tf.Rows])
		for i := range tf.Cols * tf.Rows {
			bg, fg := tf.BgYCbCr[3*i:3*i+3], tf.FgYCbCr[3*i:3*i+3]
			if ycc {
				z.ycw[at[k]+i] = [2]uint32{uint32(bg[0]) | uint32(bg[1])<<8 | uint32(bg[2])<<16, uint32(fg[0]) | uint32(fg[1])<<8 | uint32(fg[2])<<16}
				continue
			}
			z.rgb[at[k]+i] = [2]uint32{rgba(bg), rgba(fg)}
		}
	})
	if ycc {
		z.sayYCC(d, cols, rows, w, h, nearest)
		return &image.RGBA{Rect: image.Rect(0, 0, w, h)}, nil
	}
	cw, ch := cols*4, rows*8
	// cellRow draws row y of the cells' pixels into buf.
	cellRow := func(y int, buf []uint32) {
		cy, py := y/8, y%8
		glyphs, two := z.glyphs[cy*cols:(cy+1)*cols], z.rgb[cy*cols:(cy+1)*cols]
		for cx, g := range glyphs {
			nib := sayPatterns[g] >> (28 - 4*py) & 15
			c := &two[cx]
			o := buf[4*cx : 4*cx+4 : 4*cx+4]
			o[0], o[1], o[2], o[3] = c[nib>>3], c[nib>>2&1], c[nib>>1&1], c[nib&1]
		}
	}
	out := image.NewRGBA(image.Rect(0, 0, w, h))
	// Each pixel repeated (the cells' look): a row of cells' pixels drawn
	// once, a picture row that repeats the one above copied.
	xs := make([]int, w)
	for x := range w {
		xs[x] = x * cw / w
		if nearest {
			xs[x] = (2*x + 1) * cw / (2 * w)
		}
	}
	same := cw == w && !nearest // the cells' pixels are the picture's
	for b := range z.rows {
		z.rows[b] = grow(z.rows[b], cw)
	}
	runParallel(sayBands, true, func(b int) {
		lo, hi := band(b, sayBands, h)
		row, last := z.rows[b], -1
		for y := lo; y < hi; y++ {
			sy := y * ch / h
			if nearest {
				sy = (2*y + 1) * ch / (2 * h)
			}
			o := out.Pix[y*out.Stride : y*out.Stride+4*w]
			if sy == last {
				copy(o, out.Pix[(y-1)*out.Stride:])
				continue
			}
			cellRow(sy, row)
			last = sy
			if same {
				for x, c := range row[:w] {
					binary.LittleEndian.PutUint32(o[4*x:], c)
				}
				continue
			}
			for x, sx := range xs {
				binary.LittleEndian.PutUint32(o[4*x:], row[sx])
			}
		}
	})
	return out, nil
}
