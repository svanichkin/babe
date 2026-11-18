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
// the decoder draws the cells and brings them back to the picture's size:
// repeating pixels when the cells are coarser than the picture, averaging
// when finer (s below 1: cells under 4x8 of the picture's pixels, up to
// Say's 160 x 80 cells).
//
// Say codes a frame in one thread, its time following its cells: a picture
// of many cells is cut across into stripes (sayStripes, at most 4, by the
// number of cells alone, so a file is the same on any machine), each a
// frame of its own with its own palette, coded and decoded at once. The
// file: classicSayMagic, the width and height (uint32 big-endian), the
// number of stripes (a byte), the length of each stripe but the last
// (uint32 big-endian), the stripes' frames, top to bottom.
const classicSayMagic = "BSAY"

// sayGrid is the cells of a w x h picture at scale s (Say's limits kept).
func sayGrid(w, h int, s float64) (cols, rows int) {
	cols = max(1, min(say.MaxFrameCols, int(math.Round(float64(w)/(4*s)))))
	rows = max(1, min(say.MaxFrameRows, int(math.Round(float64(h)/(8*s)))))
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
	tmp                       []uint16
	rows                      [sayBands][]byte   // a row buffer per band
	accs                      [sayBands][]uint32 // vpass's sums per band
	rgb                       [][2][3]byte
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

// hpass averages one packed three-channel row along t into o (3·t.dst
// values, 8.8 fixed point).
func (t *areaTaps) hpass(row []byte, o []uint16) {
	idx, wt := t.idx, t.wt
	switch t.k {
	case 1:
		for d := range t.dst {
			i := 3 * int(idx[d])
			p, c := row[i:i+3:i+3], o[3*d:3*d+3:3*d+3]
			c[0], c[1], c[2] = uint16(p[0])<<8, uint16(p[1])<<8, uint16(p[2])<<8
		}
	case 2:
		for d := range t.dst {
			i, j := 3*int(idx[2*d]), 3*int(idx[2*d+1])
			w0, w1 := wt[2*d], wt[2*d+1]
			p, q, c := row[i:i+3:i+3], row[j:j+3:j+3], o[3*d:3*d+3:3*d+3]
			c[0] = uint16(w0*uint32(p[0]) + w1*uint32(q[0]))
			c[1] = uint16(w0*uint32(p[1]) + w1*uint32(q[1]))
			c[2] = uint16(w0*uint32(p[2]) + w1*uint32(q[2]))
		}
	case 3:
		for d := range t.dst {
			i, j, l := 3*int(idx[3*d]), 3*int(idx[3*d+1]), 3*int(idx[3*d+2])
			w0, w1, w2 := wt[3*d], wt[3*d+1], wt[3*d+2]
			p, q, r, c := row[i:i+3:i+3], row[j:j+3:j+3], row[l:l+3:l+3], o[3*d:3*d+3:3*d+3]
			c[0] = uint16(w0*uint32(p[0]) + w1*uint32(q[0]) + w2*uint32(r[0]))
			c[1] = uint16(w0*uint32(p[1]) + w1*uint32(q[1]) + w2*uint32(r[1]))
			c[2] = uint16(w0*uint32(p[2]) + w1*uint32(q[2]) + w2*uint32(r[2]))
		}
	default:
		k := t.k
		for d := range t.dst {
			var a0, a1, a2 uint32
			for j := d * k; j < (d+1)*k; j++ {
				i, w := 3*int(idx[j]), wt[j]
				p := row[i : i+3 : i+3]
				a0, a1, a2 = a0+w*uint32(p[0]), a1+w*uint32(p[1]), a2+w*uint32(p[2])
			}
			c := o[3*d : 3*d+3 : 3*d+3]
			c[0], c[1], c[2] = uint16(a0), uint16(a1), uint16(a2)
		}
	}
}

// vpass averages the rows of tmp (t.src rows of n values) along t into out
// (t.dst rows of n bytes).
func (t *areaTaps) vpass(tmp []uint16, n int, out []byte, acc []uint32) {
	row := func(y int32) []uint16 { return tmp[int(y)*n : int(y+1)*n] }
	idx, wt := t.idx, t.wt
	for d := range t.dst {
		o := out[d*n : (d+1)*n]
		switch t.k {
		case 1:
			r := row(idx[d])[:len(o)]
			for i := range o {
				o[i] = byte((uint32(r[i]) + 1<<7) >> 8)
			}
		case 2:
			lerp2(row(idx[2*d]), row(idx[2*d+1]), o, wt[2*d], wt[2*d+1])
		case 3:
			lerp3(row(idx[3*d]), row(idx[3*d+1]), row(idx[3*d+2]), o, wt[3*d], wt[3*d+1], wt[3*d+2])
		default:
			acc = acc[:len(o)]
			clear(acc)
			for j := d * t.k; j < (d+1)*t.k; j++ {
				r, w := row(idx[j])[:len(acc)], wt[j]
				for i, v := range r {
					acc[i] += w * uint32(v)
				}
			}
			for i, a := range acc {
				o[i] = byte((a + 1<<15) >> 16)
			}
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

// resample averages a packed three-channel picture of sw x sh into dw x dh
// pixels (each the mean of the source area it covers), its rows given by
// srcRow (y, a buffer of 3·sw bytes to fill or ignore): rows first into 8.8
// fixed point, then columns, in integers, both in row bands at once. The
// result is z.out.
func (z *sayScratch) resample(sw, sh, dw, dh int, srcRow func(y int, buf []byte) []byte) []byte {
	z.tx.set(sw, dw)
	z.ty.set(sh, dh)
	z.tmp = grow(z.tmp, 3*dw*sh)
	n := 3 * dw
	for b := range z.rows {
		z.rows[b] = grow(z.rows[b], 3*sw)
		z.accs[b] = grow(z.accs[b], n)
	}
	runParallel(sayBands, true, func(b int) {
		lo, hi := band(b, sayBands, sh)
		for y := lo; y < hi; y++ {
			z.tx.hpass(srcRow(y, z.rows[b]), z.tmp[y*n:(y+1)*n])
		}
	})
	z.out = grow(z.out, n*dh)
	runParallel(sayBands, true, func(b int) {
		lo, hi := band(b, sayBands, dh)
		t := z.ty
		t.idx, t.wt = t.idx[lo*t.k:hi*t.k], t.wt[lo*t.k:hi*t.k]
		t.dst = hi - lo
		t.vpass(z.tmp, n, z.out[lo*n:hi*n], z.accs[b])
	})
	return z.out
}

// encode codes img as Say's cells of about 4s x 8s.
//
// direct (Encoder.ClassicSayDirect, -csaydirect, experimental): nothing
// resampled, each cell pixel the picture's pixel under its centre.
func (z *sayScratch) encode(img image.Image, s float64, direct bool) ([]byte, error) {
	b := img.Bounds()
	w, h := b.Dx(), b.Dy()
	// The picture as packed Y, Cb, Cr (Say's input), then brought to the
	// cells' pixels: the averaging is linear, the same in RGB.
	z.yp, z.cbp, z.crp = grow(z.yp, w*h), grow(z.cbp, w*h), grow(z.crp, w*h)
	yp, cbp, crp := z.yp, z.cbp, z.crp
	extractYCbCrPlanesIntoSerial(img, yp, cbp, crp)
	pack := func(y int, buf []byte) []byte {
		for x := range w {
			i, p := y*w+x, buf[3*x:3*x+3:3*x+3]
			p[0], p[1], p[2] = yp[i], cbp[i], crp[i]
		}
		return buf
	}
	cols, rows := sayGrid(w, h, s)
	cw, ch := 4*cols, 8*rows
	var data []byte
	switch {
	case cw == w && ch == h:
		z.out = grow(z.out, 3*w*h)
		runParallel(sayBands, true, func(b int) {
			lo, hi := band(b, sayBands, h)
			for y := lo; y < hi; y++ {
				pack(y, z.out[3*y*w:3*(y+1)*w])
			}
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
		data = z.resample(w, h, cw, ch, pack)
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

// decode draws Say's cells and brings them to the picture's size.
//
// nearest (Decoder.SayNearest, -saynearest, experimental): every picture
// pixel takes the cell pixel under its centre, finer cells too (no
// averaging).
func (z *sayScratch) decode(data []byte, nearest bool) (*image.RGBA, error) {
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
	// Each cell's glyph and two colours in RGB, once, the stripes one
	// after another.
	z.glyphs = grow(z.glyphs, cols*rows)
	z.rgb = grow(z.rgb, cols*rows)
	at := make([]int, n)
	for k := 1; k < n; k++ {
		at[k] = at[k-1] + frames[k-1].Cols*frames[k-1].Rows
	}
	runParallel(n, true, func(k int) {
		tf := frames[k]
		copy(z.glyphs[at[k]:], tf.Glyphs[:tf.Cols*tf.Rows])
		for i := range tf.Cols * tf.Rows {
			c := &z.rgb[at[k]+i]
			f, b := tf.FgYCbCr[3*i:3*i+3:3*i+3], tf.BgYCbCr[3*i:3*i+3:3*i+3]
			c[0][0], c[0][1], c[0][2] = color.YCbCrToRGB(b[0], b[1], b[2])
			c[1][0], c[1][1], c[1][2] = color.YCbCrToRGB(f[0], f[1], f[2])
		}
	})
	cw, ch := cols*4, rows*8
	// cellRow draws row y of the cells' pixels (packed RGB) into buf.
	cellRow := func(y int, buf []byte) []byte {
		cy, py := y/8, y%8
		for cx := range cols {
			i := cy*cols + cx
			nib := sayPatterns[z.glyphs[i]] >> (28 - 4*py) & 15
			two := &z.rgb[i]
			o := buf[12*cx : 12*cx+12 : 12*cx+12]
			for px := range 4 {
				c := &two[nib>>(3-px)&1]
				o[3*px], o[3*px+1], o[3*px+2] = c[0], c[1], c[2]
			}
		}
		return buf
	}
	out := image.NewRGBA(image.Rect(0, 0, w, h))
	if nearest || cw <= w && ch <= h {
		// Cells as large as the picture's pixels or larger: each pixel
		// repeated (the cells' look), a row of cells' pixels drawn once.
		xs := make([]int, w)
		for x := range w {
			xs[x] = 3 * (x * cw / w)
			if nearest {
				xs[x] = 3 * ((2*x + 1) * cw / (2 * w))
			}
		}
		for b := range z.rows {
			z.rows[b] = grow(z.rows[b], 3*cw)
		}
		runParallel(sayBands, true, func(b int) {
			lo, hi := band(b, sayBands, h)
			row, last := z.rows[b], -1
			for y := lo; y < hi; y++ {
				sy := y * ch / h
				if nearest {
					sy = (2*y + 1) * ch / (2 * h)
				}
				if sy != last {
					cellRow(sy, row)
					last = sy
				}
				o := out.Pix[y*out.Stride : y*out.Stride+4*w]
				for x, sx := range xs {
					p, q := row[sx:sx+3:sx+3], o[4*x:4*x+4:4*x+4]
					q[0], q[1], q[2], q[3] = p[0], p[1], p[2], 255
				}
			}
		})
		return out, nil
	}
	// Cells finer than the picture's pixels: each pixel the mean of the
	// cells' pixels it covers.
	pix := z.resample(cw, ch, w, h, cellRow)
	runParallel(sayBands, true, func(b int) {
		lo, hi := band(b, sayBands, h)
		for i := lo * w; i < hi*w; i++ {
			o := out.Pix[4*i : 4*i+4 : 4*i+4]
			p := pix[3*i : 3*i+3 : 3*i+3]
			o[0], o[1], o[2], o[3] = p[0], p[1], p[2], 255
		}
	})
	return out, nil
}
