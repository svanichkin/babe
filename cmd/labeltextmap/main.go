// Command labeltextmap labels the text network's training cells by the
// codec itself (classic.TextNNCellCosts).
package main

import (
	"bytes"
	"encoding/binary"
	"flag"
	"fmt"
	"image"
	"image/draw"
	"image/jpeg"
	_ "image/jpeg"
	_ "image/png"
	"os"
	"strconv"
	"strings"

	"github.com/svanichkin/Babe/classic"
	"github.com/svanichkin/Babe/internal/textmap"
)

// labeltextmap -out file -q 16,32 img[:jpegQ][:inv]...: per image (as given, or
// JPEG-compressed at jpegQ, or inverted), the cells where our coder's
// error + lambda x bits is below the tree's at every q (label 1) or above
// at every q (label 0), lambda the image's tree slope between q-6 and q+6.
// Appends records: 32 int8 features, 1 byte label.
func main() {
	out := flag.String("out", "/tmp/textmap-labels.bin", "records file (appended)")
	qs := flag.String("q", "16,32", "qualities")
	agree := flag.Bool("agree", false, "label only where the tile rule agrees (screen tiles: ours; photo tiles: the tree)")
	inv := flag.Bool("inv", false, "also the image inverted, with the same labels")
	blur := flag.Bool("blur", false, "also the image lightly blurred (3x3 binomial), with the same labels")
	maxPix := flag.Int("maxpix", 4<<20, "skip larger images")
	listFile := flag.String("list", "", "file of image paths, one a line (with the arguments)")
	flag.Parse()
	var qv []int
	for _, s := range strings.Split(*qs, ",") {
		v, _ := strconv.Atoi(s)
		qv = append(qv, v)
	}
	f, err := os.OpenFile(*out, os.O_CREATE|os.O_APPEND|os.O_WRONLY, 0o644)
	if err != nil {
		panic(err)
	}
	defer f.Close()
	args := flag.Args()
	if *listFile != "" {
		b, err := os.ReadFile(*listFile)
		if err != nil {
			panic(err)
		}
		for _, l := range strings.Split(string(b), "\n") {
			if l = strings.TrimSpace(l); l != "" {
				args = append(args, l)
			}
		}
	}
	for n, arg := range args {
		func() {
			defer func() {
				if r := recover(); r != nil {
					fmt.Fprintf(os.Stderr, "#%d failed\n", n)
				}
			}()
			parts := strings.Split(arg, ":")
			img, ok := tryLoad(parts[0])
			if !ok || img.Bounds().Dx() < 64 || img.Bounds().Dy() < 64 {
				fmt.Fprintf(os.Stderr, "#%d skipped\n", n)
				return
			}
			img = toRGBA(img)
			for img.Bounds().Dx()*img.Bounds().Dy() > *maxPix {
				img = half(img.(*image.RGBA))
			}
			tag := fmt.Sprintf("#%d", n)
			for _, p := range parts[1:] {
				if p == "inv" {
					img = invert(img)
					tag += ":inv"
				} else if jq, err := strconv.Atoi(p); err == nil {
					img = jpegged(img, jq)
					tag += ":" + p
				}
			}
			b := img.Bounds()
			w, h := b.Dx(), b.Dy()
			cw, ch := (w+7)/8, (h+7)/8
			vote := make([]int, cw*ch)
			for _, q := range qv {
				m, err := classic.TextNNCellCosts(img, q, true)
				if err != nil {
					panic(err)
				}
				t, err := classic.TextNNCellCosts(img, q, false)
				if err != nil {
					panic(err)
				}
				lo, err := classic.TextNNCellCosts(img, max(0, q-6), false)
				if err != nil {
					panic(err)
				}
				hi, err := classic.TextNNCellCosts(img, q+6, false)
				if err != nil {
					panic(err)
				}
				lambda := (lo.TotSSE - hi.TotSSE) / max(1, hi.TotBit-lo.TotBit)
				lambda = max(lambda, 1e-3)
				for i := range vote {
					jm := m.SSE[i] + lambda*m.Bits[i]
					jt := t.SSE[i] + lambda*t.Bits[i]
					if jm < jt {
						vote[i]++
					} else {
						vote[i]--
					}
				}
				fmt.Fprintf(os.Stderr, "%s q%d lambda %.1f ours %.0f B %.1f dB tree %.0f B %.1f dB\n", tag, q, lambda, m.TotBit/8, psnr(m.TotSSE, w*h), t.TotBit/8, psnr(t.TotSSE, w*h))
			}
			rgba := toRGBA(img).(*image.RGBA)
			lum := make([]byte, w*h)
			for i := 0; i < w*h; i++ {
				p := rgba.Pix[i*4:]
				lum[i] = byte((19595*int(p[0]) + 38470*int(p[1]) + 7471*int(p[2]) + 32768) >> 16)
			}
			if *agree {
				tl := tileLabels(lum, w, h)
				for i := range vote {
					x, y := i%cw, i/cw
					t := tl(x, y)
					if t == 1 && vote[i] != len(qv) || t == 0 && vote[i] != -len(qv) || t < 0 {
						vote[i] = 0
					}
				}
			}
			emit := func(lum []byte) (int, int) {
				cells := make([]textmap.Cell, cw*ch)
				for y := 0; y < ch; y++ {
					for x := 0; x < cw; x++ {
						cells[y*cw+x] = textmap.Features(lum, w, w, h, x*8, y*8)
					}
				}
				var buf bytes.Buffer
				pos, neg := 0, 0
				for y := 0; y < h/8; y++ {
					for x := 0; x < w/8; x++ {
						i := y*cw + x
						if cells[i].Skip || (vote[i] != len(qv) && vote[i] != -len(qv)) {
							continue
						}
						in := textmap.Input(cells, cw, ch, x, y)
						binary.Write(&buf, binary.LittleEndian, in)
						lab := byte(0)
						if vote[i] > 0 {
							lab = 1
							pos++
						} else {
							neg++
						}
						buf.WriteByte(lab)
					}
				}
				f.Write(buf.Bytes())
				return pos, neg
			}
			pos, neg := emit(lum)
			inverted := func(l []byte) []byte {
				il := make([]byte, len(l))
				for i, v := range l {
					il[i] = 255 - v
				}
				return il
			}
			if *inv {
				emit(inverted(lum))
			}
			if *blur {
				bl := blurred(lum, w, h)
				emit(bl)
				if *inv {
					emit(inverted(bl))
				}
			}
			fmt.Fprintf(os.Stderr, "%s: ours better %d, tree better %d (of %d cells)\n", tag, pos, neg, (w/8)*(h/8))
		}()
	}
}

func tryLoad(p string) (img image.Image, ok bool) {
	defer func() {
		if recover() != nil {
			ok = false
		}
	}()
	f, err := os.Open(p)
	if err != nil {
		return nil, false
	}
	defer f.Close()
	img, _, err = image.Decode(f)
	return img, err == nil
}

func toRGBA(img image.Image) image.Image {
	if r, ok := img.(*image.RGBA); ok && r.Rect.Min == (image.Point{}) {
		return r
	}
	b := img.Bounds()
	d := image.NewRGBA(image.Rect(0, 0, b.Dx(), b.Dy()))
	draw.Draw(d, d.Bounds(), img, b.Min, draw.Src)
	for i := 3; i < len(d.Pix); i += 4 {
		d.Pix[i] = 255
	}
	return d
}

// tileLabels is the tile rule's label of cell (x, y): 1 in a 64x64 tile with
// under 25% photo-like cells (more than four values, under 64 equal pairs),
// 0 with 60% or more, -1 between.
func tileLabels(lum []byte, w, h int) func(x, y int) int {
	cw, ch := w/8, h/8
	kind := make([]int, cw*ch)
	for cy := 0; cy < ch; cy++ {
		for cx := 0; cx < cw; cx++ {
			var seen [256]bool
			nv, eq := 0, 0
			for py := 0; py < 8; py++ {
				for px := 0; px < 8; px++ {
					o := (cy*8+py)*w + cx*8 + px
					if !seen[lum[o]] {
						seen[lum[o]] = true
						nv++
					}
					if px > 0 && lum[o-1] == lum[o] {
						eq++
					}
					if py > 0 && lum[o-w] == lum[o] {
						eq++
					}
				}
			}
			if nv > 4 && eq < 64 {
				kind[cy*cw+cx] = 1
			}
		}
	}
	return func(x, y int) int {
		tx, ty := x/8, y/8
		n, np := 0, 0
		for j := ty * 8; j < min(ch, ty*8+8); j++ {
			for i := tx * 8; i < min(cw, tx*8+8); i++ {
				n++
				np += kind[j*cw+i]
			}
		}
		switch {
		case n == 0:
			return -1
		case float64(np) < .25*float64(n):
			return 1
		case float64(np) >= .6*float64(n):
			return 0
		}
		return -1
	}
}

func psnr(sse float64, n int) float64 {
	if sse == 0 {
		return 99
	}
	return 10 * log10(255*255*3*float64(n)/sse)
}

func log10(x float64) float64 {
	l := 0.0
	for x >= 10 {
		x /= 10
		l++
	}
	for x < 1 {
		x *= 10
		l--
	}
	// ln approximation is enough for a report.
	y := (x - 1) / (x + 1)
	return l + 2*(y+y*y*y/3+y*y*y*y*y/5)/2.302585093
}

func load(p string) image.Image {
	f, err := os.Open(p)
	if err != nil {
		panic(err)
	}
	defer f.Close()
	img, _, err := image.Decode(f)
	if err != nil {
		panic(err)
	}
	return img
}

func invert(img image.Image) image.Image {
	b := img.Bounds()
	d := image.NewRGBA(image.Rect(0, 0, b.Dx(), b.Dy()))
	draw.Draw(d, d.Bounds(), img, b.Min, draw.Src)
	for i := 0; i < len(d.Pix); i += 4 {
		d.Pix[i], d.Pix[i+1], d.Pix[i+2], d.Pix[i+3] = 255-d.Pix[i], 255-d.Pix[i+1], 255-d.Pix[i+2], 255
	}
	return d
}

func jpegged(img image.Image, q int) image.Image {
	var b bytes.Buffer
	if err := jpeg.Encode(&b, img, &jpeg.Options{Quality: q}); err != nil {
		panic(err)
	}
	out, err := jpeg.Decode(&b)
	if err != nil {
		panic(err)
	}
	return out
}

// blurred is the 3x3 binomial blur of a w x h plane (edges clamped).
func blurred(l []byte, w, h int) []byte {
	out := make([]byte, len(l))
	k := [3]int{1, 2, 1}
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			s := 0
			for dy := -1; dy <= 1; dy++ {
				yy := min(h-1, max(0, y+dy))
				for dx := -1; dx <= 1; dx++ {
					xx := min(w-1, max(0, x+dx))
					s += int(l[yy*w+xx]) * k[dy+1] * k[dx+1]
				}
			}
			out[y*w+x] = byte((s + 8) / 16)
		}
	}
	return out
}

// half is an image at half the size (2x2 means).
func half(src *image.RGBA) image.Image {
	w, h := src.Rect.Dx()/2, src.Rect.Dy()/2
	d := image.NewRGBA(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			for c := 0; c < 4; c++ {
				s := 0
				for _, o := range [4]int{(2*y)*src.Stride + 8*x, (2*y)*src.Stride + 8*x + 4, (2*y+1)*src.Stride + 8*x, (2*y+1)*src.Stride + 8*x + 4} {
					s += int(src.Pix[o+c])
				}
				d.Pix[y*d.Stride+4*x+c] = byte((s + 2) / 4)
			}
		}
	}
	return d
}
