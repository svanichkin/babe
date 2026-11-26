package pyr

import (
	"encoding/binary"
	"image"
	"sort"
)

// A 2x2 vector is normalized to its first sample. The three contrasts
// form a texture word that survives a brightness change. Plane sharing
// lets a texture learned on luma also describe the chroma planes.
type shapeWord [3]int8
type shapeBook struct {
	words []shapeWord
	ids   map[shapeWord]int
	line  [2]map[int8]int
}

func shapeLevel(d int) int8 {
	if d < 0 {
		return -int8((-d + 4) / 8)
	}
	return int8((d + 4) / 8)
}
func (book *shapeBook) build(p pixels) {
	count := make(map[shapeWord]int)
	for _, plane := range p.p {
		for y := 0; y+1 < p.h; y += 2 {
			for x := 0; x+1 < p.w; x += 2 {
				i := y*p.stride + x
				base := int(plane[i])
				word := shapeWord{shapeLevel(int(plane[i+1]) - base), shapeLevel(int(plane[i+p.stride]) - base), shapeLevel(int(plane[i+p.stride+1]) - base)}
				count[word]++
			}
		}
	}
	book.words = book.words[:0]
	for w := range count {
		book.words = append(book.words, w)
	}
	sort.Slice(book.words, func(i, j int) bool {
		a, b := book.words[i], book.words[j]
		if count[a] != count[b] {
			return count[a] > count[b]
		}
		for k := range a {
			if a[k] != b[k] {
				return a[k] < b[k]
			}
		}
		return false
	})
	book.ids = make(map[shapeWord]int, len(count))
	book.line = [2]map[int8]int{make(map[int8]int), make(map[int8]int)}
	for i, w := range book.words {
		book.ids[w] = i
		for k := range book.line {
			if _, ok := book.line[k][w[k]]; !ok {
				book.line[k][w[k]] = i
			}
		}
	}
}

// The base colour and each plane's contrast word are separate cache IDs.
func (w *atlasWriter) shape(r image.Rectangle) bool {
	if max(r.Dx(), r.Dy()) != 2 || min(r.Dx(), r.Dy()) < 1 {
		return false
	}
	p := view(w.target, r)
	a := w.search
	rank, ok := a.palette.nearest(p, 0, a.p, w.t)
	if !ok {
		return false
	}
	pos := a.palette.pos[a.palette.keys[rank]] - 1
	var ids [3]int
	var result [3][4]byte
	for k, plane := range p.p {
		base := int(a.p.p[k][pos])
		var id int
		var found bool
		book := &a.palette.shapes
		switch {
		case p.w == 1:
			id, found = book.line[1][shapeLevel(int(plane[p.stride])-base)]
		case p.h == 1:
			id, found = book.line[0][shapeLevel(int(plane[1])-base)]
		default:
			word := shapeWord{shapeLevel(int(plane[1]) - base), shapeLevel(int(plane[p.stride]) - base), shapeLevel(int(plane[p.stride+1]) - base)}
			id, found = book.ids[word]
		}
		if !found {
			return false
		}
		ids[k] = id
		word := book.words[id]
		result[k] = [4]byte{byte(base), adjusted(byte(base), 8*int(word[0])), adjusted(byte(base), 8*int(word[1])), adjusted(byte(base), 8*int(word[2]))}
	}
	// Common words fit in a single packed value for all three planes.
	id := a.palette.page(r.Min.Add(w.origin)).id(rank)
	if ids[0] < 16 && ids[1] < 4 && ids[2] < 4 {
		op := byte(atlasShape)
		if id >= 0 {
			op = byte(localShape + id)
		}
		w.data = append(w.data, op, byte(ids[0]|ids[1]<<4|ids[2]<<6))
	} else {
		op := byte(atlasLongShape)
		if id >= 0 && id < 8 {
			op = byte(localLongShape + id)
		} else {
			id = -1
		}
		w.data = append(w.data, op)
		for _, word := range ids {
			w.data = binary.AppendUvarint(w.data, uint64(word))
		}
	}
	if id < 0 {
		w.data = binary.AppendUvarint(w.data, uint64(rank))
	}
	for k, plane := range w.output.p {
		i := r.Min.Y*w.output.stride + r.Min.X
		copy(plane[i:i+p.w], result[k][:p.w])
		if p.h == 2 {
			copy(plane[i+w.output.stride:i+w.output.stride+p.w], result[k][2:2+p.w])
		}
	}
	w.mark(r, textureSource)
	w.composed += p.w * p.h
	return true
}
func readShape(b []byte, dst, src pixels, pal *atlasPalette, r image.Rectangle, extended bool, rank int) ([]byte, error) {
	if max(r.Dx(), r.Dy()) != 2 || len(b) < 1 {
		return nil, errRegion
	}
	var ids [3]int
	if extended {
		for k := range ids {
			id, n := binary.Uvarint(b)
			if n <= 0 || id >= uint64(len(pal.shapes.words)) {
				return nil, errRegion
			}
			ids[k] = int(id)
			b = b[n:]
		}
	} else {
		code := b[0]
		b = b[1:]
		ids = [3]int{int(code & 15), int(code >> 4 & 3), int(code >> 6)}
	}
	b, rank, ok := pal.readRank(b, rank)
	if !ok {
		return nil, errRegion
	}
	pos := pal.pos[pal.keys[rank]] - 1
	i := r.Min.Y*dst.stride + r.Min.X
	for k, id := range ids {
		if int(id) >= len(pal.shapes.words) {
			return nil, errRegion
		}
		word := pal.shapes.words[id]
		plane := dst.p[k]
		base := src.p[k][pos]
		plane[i] = base
		if r.Dx() == 2 {
			plane[i+1] = adjusted(base, 8*int(word[0]))
		}
		if r.Dy() == 2 {
			plane[i+dst.stride] = adjusted(base, 8*int(word[1]))
			if r.Dx() == 2 {
				plane[i+dst.stride+1] = adjusted(base, 8*int(word[2]))
			}
		}
	}
	return b, nil
}

// Reuse an entire texture at a different mean colour. Both the anchor colour
// and the texture are addresses in the same acknowledged snapshot.
func (w *atlasWriter) relight(r image.Rectangle, p pixels) bool {
	if p.w*p.h < 4 || p.w*p.h > 256 {
		return false
	}
	a := w.search
	rank, ok := a.palette.nearest(p, 0, a.p, w.t)
	if !ok {
		return false
	}
	anchor := a.palette.pos[a.palette.keys[rank]] - 1
	loc := r.Add(w.origin)
	try := func(sx, sy int) bool {
		if sx < 0 || sy < 0 || sx+p.w > a.p.w || sy+p.h > a.p.h {
			return false
		}
		src := a.p.at(sx, sy, p.w, p.h)
		var tint [3]int
		for k := range tint {
			tint[k] = int(a.p.p[k][anchor]) - int(src.p[k][0])
		}
		for k, d := range tint {
			for y := 0; y < p.h; y += 4 {
				for x := 0; x < p.w; x += 4 {
					width, height := min(4, p.w-x), min(4, p.h-y)
					sum := 0
					for j := 0; j < height; j++ {
						left := p.p[k][(y+j)*p.stride+x:][:width]
						right := src.p[k][(y+j)*src.stride+x:][:width]
						for i, v := range left {
							err := delta(v, adjusted(right[i], d))
							if err > 2*w.t {
								return false
							}
							sum += err
						}
					}
					if sum > w.t*width*height {
						return false
					}
				}
			}
		}
		id := a.palette.page(loc.Min).id(rank)
		same := sx == loc.Min.X && sy == loc.Min.Y
		switch {
		case id >= 0 && same:
			w.data = append(w.data, byte(localTextureHere+id))
		case id >= 0:
			w.data = append(w.data, byte(localTextureMove+id))
		case same:
			w.data = append(w.data, localTextureGlobalColor)
		default:
			w.data = append(w.data, atlasTexture)
		}
		if !same {
			w.data = binary.AppendUvarint(w.data, atlasToken(loc.Min.X, loc.Min.Y, sx, sy, a.p.w))
		}
		if id < 0 {
			w.data = binary.AppendUvarint(w.data, uint64(rank))
		}
		putTint(view(w.output, r), src, tint)
		w.mark(r, textureSource)
		w.composed += p.w * p.h
		return true
	}
	if try(loc.Min.X, loc.Min.Y) {
		return true
	}
	if side := min(p.w, p.h); side >= 2 {
		i, n := 0, 2
		if side >= 4 {
			i, n = 1, 4
		}
		for _, pos := range a.structure[i][regionHash(p.at(0, 0, n, n))] {
			if pos == 0 {
				break
			}
			if try(int(pos-1)%a.p.w, int(pos-1)/a.p.w) {
				return true
			}
		}
	}
	return false
}
func readRelit(b []byte, dst, src pixels, pal *atlasPalette, r image.Rectangle, token uint64, rank int) ([]byte, error) {
	if token == 0 {
		var n int
		token, n = binary.Uvarint(b)
		if n <= 0 || token == 0 {
			return nil, errRegion
		}
		b = b[n:]
	}
	b, rank, ok := pal.readRank(b, rank)
	if !ok {
		return nil, errRegion
	}
	base, ok := atlasSample(src, r, token)
	if !ok {
		return nil, errRegion
	}
	anchor := pal.pos[pal.keys[rank]] - 1
	var offsets [3]int
	for k := range offsets {
		offsets[k] = int(src.p[k][anchor]) - int(base.p[k][0])
	}
	putTint(view(dst, r), base, offsets)
	return b, nil
}
