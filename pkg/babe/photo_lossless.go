package babe

import (
	"bytes"
	"encoding/binary"
	"fmt"
	"image"
	"image/draw"
	"math/bits"

	"github.com/klauspost/compress/fse"
)

// A lossless photo (split at q100, a photograph): G, R-G and B-G, each
// pixel predicted from its neighbours (GAP, as CALIC's), the residual
// corrected by its context's mean and grouped by context (the neighbours'
// activity; R-G's and B-G's also by G's residual there), each group
// compressed by FSE. Some 19 times as fast as the block cells' exact coder
// on photos (Kodak +7.2% bytes, GB82 +0.4%); screenshots (most pixels
// equal to the one before) and pictures with transparency keep that coder.
//
// The file: see encodePhotoLossless.
const photoLosslessMagic = "BPL1"

// photoLosslessFlat: a picture with this share of its pixels or more equal
// to the one on their left is a screenshot (Kodak and GB82 photos 0 to
// 0.55, GB82's screenshots 0.84 to 0.97).
const photoLosslessFlat = 0.7

const (
	plLevels = 8 // activity levels
	plSide   = 8 // the side residual's classes (R-G, B-G)
)

// photoLosslessRGBA is img as RGBA when it suits the lossless photo coder:
// opaque and a photograph; nil otherwise.
func photoLosslessRGBA(img image.Image) *image.RGBA {
	b := img.Bounds()
	w, h := b.Dx(), b.Dy()
	if w <= 0 || h <= 0 || checkImageSize(w, h) != nil {
		return nil
	}
	im, ok := img.(*image.RGBA)
	if !ok || im.Rect.Min != (image.Point{}) {
		im = image.NewRGBA(image.Rect(0, 0, w, h))
		draw.Draw(im, im.Rect, img, b.Min, draw.Src)
	}
	eq := 0
	for y := 0; y < h; y++ {
		r := im.Pix[y*im.Stride : y*im.Stride+4*w]
		for x := 0; x < w; x++ {
			if r[4*x+3] != 255 {
				return nil
			}
			if x > 0 && r[4*x] == r[4*x-4] && r[4*x+1] == r[4*x-3] && r[4*x+2] == r[4*x-2] {
				eq++
			}
		}
	}
	if float64(eq) >= photoLosslessFlat*float64(w*h) {
		return nil
	}
	return im
}

// plPlane codes or decodes one plane of a w x h picture: v its values
// (the decoder fills them), side G's residuals (nil for G itself).
type plPlane struct {
	w, h       int
	v          []int32
	resid      []int32 // the residuals (G's: the others' side context)
	bsum, bcnt [plLevels * plSide]int32
}

// at is the plane's value at (x, y) as the predictor sees it: 0 above the
// picture, left of it the first of the row above, right of it the row's
// last.
func (p *plPlane) at(x, y int) int {
	switch {
	case y < 0:
		return 0
	case x < 0:
		if y > 0 {
			return int(p.v[(y-1)*p.w])
		}
		return 0
	case x >= p.w:
		return int(p.v[y*p.w+p.w-1])
	}
	return int(p.v[y*p.w+x])
}

// predict returns the prediction (with its context's bias) and the
// context of pixel (x, y).
func (p *plPlane) predict(x, y int, side []int32) (int, int) {
	var l, t, d, tr, ll, tt, ttr int
	w := p.w
	if x >= 2 && y >= 2 && x+1 < w {
		i := y*w + x
		v := p.v
		l, t, d, tr = int(v[i-1]), int(v[i-w]), int(v[i-w-1]), int(v[i-w+1])
		ll, tt, ttr = int(v[i-2]), int(v[i-2*w]), int(v[i-2*w+1])
	} else {
		l, t, d, tr = p.at(x-1, y), p.at(x, y-1), p.at(x-1, y-1), p.at(x+1, y-1)
		ll, tt, ttr = p.at(x-2, y), p.at(x, y-2), p.at(x+1, y-2)
	}
	dh := absInt(l-ll) + absInt(t-d) + absInt(t-tr)
	dv := absInt(l-d) + absInt(t-tt) + absInt(tr-ttr)
	var pr int
	switch {
	case dv-dh > 80:
		pr = l
	case dh-dv > 80:
		pr = t
	default:
		pr = (l+t)/2 + (tr-d)/4
		switch {
		case dv-dh > 32:
			pr = (pr + l) / 2
		case dv-dh > 8:
			pr = (3*pr + l) / 4
		case dh-dv > 32:
			pr = (pr + t) / 2
		case dh-dv > 8:
			pr = (3*pr + t) / 4
		}
	}
	a := absInt(l-d) + absInt(t-d) + absInt(t-tr) + absInt(l-ll)/2 + absInt(t-tt)/2
	k := min(plLevels-1, bits.Len(uint(a)))
	if side != nil {
		dr := int(side[y*w+x])
		g := min(3, bits.Len(uint(absInt(dr)))/2)
		if dr < 0 {
			g += 4
		}
		k = k*plSide + g
	}
	if p.bcnt[k] > 0 {
		pr += int(p.bsum[k] / p.bcnt[k])
	}
	return pr, k
}

// learn updates context k's bias with the residual e.
func (p *plPlane) learn(k, e int) {
	p.bsum[k] += int32(e)
	if p.bcnt[k]++; p.bcnt[k] == 64 {
		p.bsum[k] /= 2
		p.bcnt[k] /= 2
	}
}

// groups returns the plane's residuals grouped by context.
func (p *plPlane) groups(side []int32) [][]byte {
	n := plLevels
	if side != nil {
		n *= plSide
	}
	groups := make([][]byte, n)
	p.resid = make([]int32, p.w*p.h)
	for y := 0; y < p.h; y++ {
		for x := 0; x < p.w; x++ {
			pr, k := p.predict(x, y, side)
			e := int(p.v[y*p.w+x]) - pr
			p.resid[y*p.w+x] = int32(e)
			p.learn(k, e)
			groups[k] = append(groups[k], byte(e))
		}
	}
	return groups
}

// plBands is the number of bands of rows of an h rows picture, coded
// apart (each as a picture of its own, its first row without the rows
// above): 128 rows a band at least, 16 at most.
func plBands(h int) int { return max(1, min(16, h/128)) }

// plBandRows is band b's rows of n bands of an h rows picture.
func plBandRows(h, n, b int) (int, int) { return b * h / n, (b + 1) * h / n }

// plGroupCount is the number of a plane's contexts.
func plGroupCount(c int) int {
	if c == 0 {
		return plLevels
	}
	return plLevels * plSide
}

// band codes rows y0 to y1 of im: each plane's groups.
func plEncodeBand(im *image.RGBA, y0, y1 int) [3][][]byte {
	w, h := im.Rect.Dx(), y1-y0
	var ps [3]plPlane
	for c := range ps {
		ps[c] = plPlane{w: w, h: h, v: make([]int32, w*h)}
	}
	for y := 0; y < h; y++ {
		r := im.Pix[(y0+y)*im.Stride:]
		for x := 0; x < w; x++ {
			R, G, B := int32(r[4*x]), int32(r[4*x+1]), int32(r[4*x+2])
			i := y*w + x
			ps[0].v[i], ps[1].v[i], ps[2].v[i] = G, R-G, B-G
		}
	}
	var g [3][][]byte
	g[0] = ps[0].groups(nil)
	g[1] = ps[1].groups(ps[0].resid)
	g[2] = ps[2].groups(ps[0].resid)
	return g
}

// encodePhotoLossless codes im (photoLosslessRGBA's) losslessly: the
// bands in parallel, each context's residuals of every band together
// compressed once.
//
// After the header (magic, width, height, uint32 big-endian) a byte of
// the bands' count n; then for each plane and context its residuals'
// count, their data's length times 4 plus its kind (0 raw, 1 FSE, 2 one
// value repeated) and the data; then for each plane, context and band but
// the last that band's count of its residuals (all uvarints).
func encodePhotoLossless(im *image.RGBA) []byte {
	w, h := im.Rect.Dx(), im.Rect.Dy()
	n := plBands(h)
	bands := make([][3][][]byte, n)
	runParallel(n, true, func(b int) {
		y0, y1 := plBandRows(h, n, b)
		bands[b] = plEncodeBand(im, y0, y1)
	})
	type job struct{ c, k int }
	var jobs []job
	for c := 0; c < 3; c++ {
		for k := 0; k < plGroupCount(c); k++ {
			jobs = append(jobs, job{c, k})
		}
	}
	out := make([][]byte, len(jobs))
	runParallel(len(jobs), true, func(j int) {
		c, k := jobs[j].c, jobs[j].k
		var g []byte
		for b := range bands {
			g = append(g, bands[b][c][k]...)
		}
		kind, data := uint64(0), g
		if len(g) > 1 {
			var s fse.Scratch
			switch z, err := fse.Compress(g, &s); err {
			case nil:
				kind, data = 1, z
			case fse.ErrUseRLE:
				kind, data = 2, g[:1]
			}
		}
		o := binary.AppendUvarint(nil, uint64(len(g)))
		o = binary.AppendUvarint(o, uint64(len(data))<<2|kind)
		out[j] = append(o, data...)
	})
	size := 13
	for _, o := range out {
		size += len(o)
	}
	f := make([]byte, 0, size+len(jobs)*(n-1)*2)
	f = append(f, photoLosslessMagic...)
	f = binary.BigEndian.AppendUint32(f, uint32(w))
	f = binary.BigEndian.AppendUint32(f, uint32(h))
	f = append(f, byte(n))
	for _, o := range out {
		f = append(f, o...)
	}
	for _, jb := range jobs {
		for b := 0; b < n-1; b++ {
			f = binary.AppendUvarint(f, uint64(len(bands[b][jb.c][jb.k])))
		}
	}
	return f
}

// decode fills the plane's values from its groups; G's (side nil) wrap to
// a byte, the differences to the pixel's byte less G's.
func (p *plPlane) decode(groups [][]byte, side, g []int32) error {
	p.resid = make([]int32, p.w*p.h)
	for y := 0; y < p.h; y++ {
		for x := 0; x < p.w; x++ {
			pr, k := p.predict(x, y, side)
			i := y*p.w + x
			if len(groups[k]) == 0 {
				return fmt.Errorf("lossless photo: a context's residuals run out")
			}
			v := pr + int(groups[k][0])
			groups[k] = groups[k][1:]
			if g == nil {
				v = int(byte(v))
			} else {
				v = int(byte(v+int(g[i]))) - int(g[i])
			}
			p.v[i] = int32(v)
			e := v - pr
			p.resid[i] = int32(e)
			p.learn(k, e)
		}
	}
	return nil
}

// decodePhotoLossless decodes a lossless photo into dst (reused when its
// size fits).
func decodePhotoLossless(data []byte, dst *image.RGBA) (*image.RGBA, error) {
	if len(data) < 13 || string(data[:4]) != photoLosslessMagic {
		return nil, fmt.Errorf("lossless photo: bad header")
	}
	w, h := int(binary.BigEndian.Uint32(data[4:])), int(binary.BigEndian.Uint32(data[8:]))
	if err := checkImageSize(w, h); err != nil {
		return nil, err
	}
	n := int(data[12])
	if n != plBands(h) {
		return nil, fmt.Errorf("lossless photo: %d bands", n)
	}
	data = data[13:]
	type grp struct {
		cnt  int
		kind uint64
		z    []byte
		out  []byte
	}
	var gs [3][]grp
	for c := range gs {
		gs[c] = make([]grp, plGroupCount(c))
		sum := 0 // a plane's residuals: one a pixel (checked before any is unpacked)
		for k := range gs[c] {
			cnt, a := binary.Uvarint(data)
			if a <= 0 || cnt > uint64(w*h) {
				return nil, fmt.Errorf("lossless photo: bad group")
			}
			data = data[a:]
			tag, b := binary.Uvarint(data)
			if b <= 0 || tag>>2 > uint64(len(data)-b) {
				return nil, fmt.Errorf("lossless photo: truncated")
			}
			data = data[b:]
			gs[c][k] = grp{cnt: int(cnt), kind: tag & 3, z: data[:tag>>2]}
			data = data[tag>>2:]
			if sum += int(cnt); sum > w*h {
				return nil, fmt.Errorf("lossless photo: more residuals than pixels")
			}
		}
		if sum != w*h {
			return nil, fmt.Errorf("lossless photo: %d residuals for %d pixels", sum, w*h)
		}
	}
	// Each band's count of each context's residuals (the last's the rest).
	counts := make([][3][]int, n)
	for b := range counts {
		for c := range counts[b] {
			counts[b][c] = make([]int, plGroupCount(c))
		}
	}
	for c := range gs {
		for k := range gs[c] {
			left := gs[c][k].cnt
			for b := 0; b < n-1; b++ {
				v, a := binary.Uvarint(data)
				if a <= 0 || v > uint64(left) {
					return nil, fmt.Errorf("lossless photo: bad band count")
				}
				data = data[a:]
				counts[b][c][k] = int(v)
				left -= int(v)
			}
			counts[n-1][c][k] = left
		}
	}
	if len(data) != 0 {
		return nil, fmt.Errorf("lossless photo: trailing data")
	}
	for b := range counts {
		y0, y1 := plBandRows(h, n, b)
		for c := range counts[b] {
			sum := 0
			for _, m := range counts[b][c] {
				sum += m
			}
			if sum != w*(y1-y0) {
				return nil, fmt.Errorf("lossless photo: band %d holds %d residuals of %d pixels", b, sum, w*(y1-y0))
			}
		}
	}
	var all []*grp
	for c := range gs {
		for k := range gs[c] {
			all = append(all, &gs[c][k])
		}
	}
	errs := make([]error, len(all))
	runParallel(len(all), true, func(j int) {
		g := all[j]
		switch g.kind {
		case 0:
			g.out = g.z
		case 1:
			g.out, errs[j] = fse.Decompress(g.z, &fse.Scratch{DecompressLimit: g.cnt})
		case 2:
			if len(g.z) != 1 {
				errs[j] = fmt.Errorf("lossless photo: bad run")
				return
			}
			g.out = bytes.Repeat(g.z, g.cnt)
		default:
			errs[j] = fmt.Errorf("lossless photo: bad kind")
		}
		if errs[j] == nil && len(g.out) != g.cnt {
			errs[j] = fmt.Errorf("lossless photo: bad count")
		}
	})
	for _, err := range errs {
		if err != nil {
			return nil, err
		}
	}
	if dst == nil || dst.Rect.Dx() != w || dst.Rect.Dy() != h {
		dst = image.NewRGBA(image.Rect(0, 0, w, h))
	}
	// Each band's slice of each context, then the bands in parallel.
	var off [3][]int
	for c := range off {
		off[c] = make([]int, plGroupCount(c))
	}
	bandGroups := make([][3][][]byte, n)
	for b := range bandGroups {
		for c := range gs {
			bandGroups[b][c] = make([][]byte, len(gs[c]))
			for k := range gs[c] {
				o, m := off[c][k], counts[b][c][k]
				bandGroups[b][c][k] = gs[c][k].out[o : o+m]
				off[c][k] = o + m
			}
		}
	}
	berrs := make([]error, n)
	runParallel(n, true, func(b int) {
		y0, y1 := plBandRows(h, n, b)
		bh := y1 - y0
		var ps [3]plPlane
		for c := range ps {
			ps[c] = plPlane{w: w, h: bh, v: make([]int32, w*bh)}
		}
		if berrs[b] = ps[0].decode(bandGroups[b][0], nil, nil); berrs[b] != nil {
			return
		}
		for c := 1; c < 3; c++ {
			if berrs[b] = ps[c].decode(bandGroups[b][c], ps[0].resid, ps[0].v); berrs[b] != nil {
				return
			}
		}
		for y := 0; y < bh; y++ {
			r := dst.Pix[(y0+y)*dst.Stride:]
			for x := 0; x < w; x++ {
				i := y*w + x
				G := ps[0].v[i]
				r[4*x], r[4*x+1], r[4*x+2], r[4*x+3] = byte(ps[1].v[i]+G), byte(G), byte(ps[2].v[i]+G), 255
			}
		}
	})
	for _, err := range berrs {
		if err != nil {
			return nil, err
		}
	}
	return dst, nil
}
