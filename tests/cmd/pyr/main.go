// pyr checks exact reconstruction, or compares one versus six levels on
// a scrolling screenshot or a packed BabeCam recording. No data is saved.
package main

import (
	"bytes"
	"encoding/binary"
	"flag"
	"fmt"
	"image"
	"image/color"
	"image/png"
	"io"
	"os"
	"slices"
	"time"

	"github.com/svanichkin/Babe/internal/pyr"
)

func must(err error) {
	if err != nil {
		panic(err)
	}
}

func exact(a, b *image.YCbCr) {
	w, h := a.Rect.Dx(), a.Rect.Dy()
	if b.Rect.Dx() != w || b.Rect.Dy() != h {
		panic("size mismatch")
	}
	for y := range h {
		i, j := y*a.YStride, y*b.YStride
		c, d := y*a.CStride, y*b.CStride
		if !bytes.Equal(a.Y[i:i+w], b.Y[j:j+w]) || !bytes.Equal(a.Cb[c:c+w], b.Cb[d:d+w]) || !bytes.Equal(a.Cr[c:c+w], b.Cr[d:d+w]) {
			panic("pixel mismatch")
		}
	}
}

func check() {
	checkBackground()
	f := image.NewYCbCr(image.Rect(0, 0, 25, 23), image.YCbCrSubsampleRatio444)
	for y := range 23 {
		for x := range 25 {
			i := y*f.YStride + x
			f.Y[i] = byte((x%4)*10 + y%4)
			f.Cb[i] = byte(90 + x%2)
			f.Cr[i] = byte(210 - y%2)
		}
	}
	for _, flat := range []bool{true, false} {
		e, d := pyr.Encoder{Flat: flat}, pyr.Decoder{}
		for _, rect := range []image.Rectangle{image.Rect(1, 2, 24, 21), image.Rect(4, 4, 20, 20), image.Rect(3, 2, 4, 3)} {
			im := f.SubImage(rect).(*image.YCbCr)
			for i := range 20 {
				// Moving stripe across the top, not an exact repeat or sparse patch;
				// the colour alternating every frame, so that every tile differs
				// from the picture before (modeTiles codes only those) yet repeats.
				for x := range rect.Dx() {
					im.Y[x] = byte(i + x)
				}
				for y := range rect.Dy() {
					for x := range rect.Dx() {
						im.Cb[y*im.CStride+x] = byte(90 + (rect.Min.X+x)%2 + i%2)
					}
				}
				p, err := e.Encode(im)
				must(err)
				if i == 0 && (!(e.Stats.Raw || e.Stats.Solid) || e.Stats.Rules != 0) {
					panic("did not start from raw pixels")
				}
				if i == 19 && rect.Dx() > 1 {
					if flat && e.Stats.Refs[0] == 0 {
						panic("no pair references")
					}
					if flat {
						for _, count := range e.Stats.Refs[1:] {
							if count != 0 {
								panic("upper-level reference in flat stream")
							}
						}
					}
					if !flat && e.Stats.Refs[5] == 0 {
						panic("did not learn 8x8")
					}
				}
				// Reject a truncated payload without consuming the sequence.
				if _, err := d.Decode(p[:len(p)-1]); err == nil {
					panic("truncation accepted")
				}
				if i == 3 {
					var fresh pyr.Decoder
					if _, err := fresh.Decode(p); err == nil {
						panic("accepted missing history")
					}
				}
				out, err := d.Decode(p)
				must(err)
				exact(im, out)
			}
		}
	}
	fmt.Println("OK: flat and recursive streams, exact Y/Cb/Cr, all six levels, odd edges, strides, size changes and invalid packets")
}

// Use one padded camera buffer throughout, including unlit/black frames.
// Exact wire-size contracts, not timing or corpus measurements.
func checkBackground() {
	buf := image.NewYCbCr(image.Rect(0, 0, 489, 328), image.YCbCrSubsampleRatio444)
	f := buf.SubImage(image.Rect(3, 4, 484, 325)).(*image.YCbCr)
	w, h := f.Rect.Dx(), f.Rect.Dy()
	var e pyr.Encoder
	var d pyr.Decoder
	var shown *image.YCbCr
	step := func(want int) []byte {
		p, err := e.Encode(f)
		must(err)
		if want >= 0 && len(p) != want {
			panic(fmt.Sprintf("background: got %d bytes, want %d", len(p), want))
		}
		if want == 0 && (!e.Stats.Repeat || e.Stats.NewRules != 0) {
			panic("repeat changed dictionary")
		}
		if len(p) > 0 {
			shown, err = d.Decode(p)
			must(err)
		}
		exact(f, shown)
		return p
	}
	step(18)
	step(0) // zero-filled first picture is not an implicit previous picture
	for y := range h {
		for x := range w {
			f.Cb[y*f.CStride+x] = 128
			f.Cr[y*f.CStride+x] = 176
		}
	}
	step(18)
	f.Y[w]++ // padding only
	step(0)
	for _, plane := range [][]byte{f.Cb, f.Cr, f.Y} {
		plane[0]++
		step(19)
		step(0)
	}
	f.Cr[(h-1)*f.CStride+w-1]++ // the other end of an odd frame: a 3-byte skip
	p, err := e.Encode(f)
	must(err)
	if len(p) != 21 || e.Stats.ChangedPixels != 1 {
		panic("edge change not compact")
	}
	bad := bytes.Clone(p)
	bad[len(bad)-4] = 0x7f // skip beyond the last pixel
	if _, err := d.Decode(bad); err == nil {
		panic("accepted invalid changed pixel")
	}
	shown, err = d.Decode(p)
	must(err)
	exact(f, shown)
	step(0)
	clear(f.Cb)
	clear(f.Cr)
	for y := range h {
		for x := range w {
			f.Y[y*f.YStride+x] = byte(30 + (x+y)%2)
		}
	}
	step(-1) // raw; dictionary definitions pending
	step(0)
	for _, plane := range [][]byte{f.Y, f.Cb, f.Cr} {
		clear(plane)
	}
	step(18)
	step(0)
	for y := range h {
		for x := range w {
			f.Y[y*f.YStride+x] = byte(30 + (x+y)%2)
		}
	}
	step(-1)
	if e.Stats.NewRules == 0 || e.Stats.Refs[0] == 0 {
		panic("lost deferred dictionary")
	}
	step(0)
	f = buf.SubImage(image.Rect(0, 0, 3, 2)).(*image.YCbCr)
	step(18)
	fmt.Println("OK: solid 18 bytes, exact repeat 0 bytes, single changed pixel 19/21 bytes; independent decoder exact")
}

func recording(path string, n int) (frames []*image.YCbCr) {
	f, err := os.Open(path)
	must(err)
	defer f.Close()
	for range n {
		var wh [2]uint16
		err := binary.Read(f, binary.LittleEndian, &wh)
		if err == io.EOF {
			break
		}
		must(err)
		w, h := int(wh[0]), int(wh[1])
		if w*h == 0 || w*h > 4096*2160 {
			panic("invalid recording")
		}
		p := make([]byte, 3*w*h)
		_, err = io.ReadFull(f, p)
		must(err)
		im := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
		for i := range w * h {
			im.Y[i], im.Cb[i], im.Cr[i] = p[3*i], p[3*i+1], p[3*i+2]
		}
		frames = append(frames, im)
	}
	return
}

func scrolling(path string, n int) (frames []*image.YCbCr) {
	f, err := os.Open(path)
	must(err)
	defer f.Close()
	src, err := png.Decode(f)
	must(err)
	b := src.Bounds()
	bg := image.NewYCbCr(b, image.YCbCrSubsampleRatio444)
	for y := range b.Dy() {
		for x := range b.Dx() {
			c := color.YCbCrModel.Convert(src.At(b.Min.X+x, b.Min.Y+y)).(color.YCbCr)
			i := y*bg.YStride + x
			bg.Y[i], bg.Cb[i], bg.Cr[i] = c.Y, c.Cb, c.Cr
		}
	}
	w, h := min(320, b.Dx()), min(240, b.Dy())
	for i := range n {
		y := b.Min.Y + i%(b.Dy()-h+1)
		frames = append(frames, bg.SubImage(image.Rect(b.Min.X, y, b.Min.X+w, y+h)).(*image.YCbCr))
	}
	return
}

type result struct {
	wire, defs, upper int
	enc, dec          time.Duration
}

func round(fs []*image.YCbCr, flat bool) (r result) {
	e, d := pyr.Encoder{Flat: flat}, pyr.Decoder{}
	var out *image.YCbCr
	for _, f := range fs {
		t := time.Now()
		p, err := e.Encode(f)
		r.enc += time.Since(t)
		must(err)
		t = time.Now()
		if len(p) > 0 {
			out, err = d.Decode(p)
		}
		r.dec += time.Since(t)
		must(err)
		exact(f, out)
		r.wire += len(p)
		r.defs += e.Stats.DefinitionBytes
		for _, v := range e.Stats.Refs[1:] {
			r.upper += v
		}
	}
	return
}

func main() {
	call := flag.String("call", "", "packed .frames recording")
	screen := flag.String("screen", "", "scroll a viewport over this PNG")
	n := flag.Int("n", 16, "maximum frames")
	flag.Parse()
	if *call == "" && *screen == "" {
		check()
		return
	}
	if *n <= 0 || (*call != "" && *screen != "") {
		panic("choose one source and positive frame count")
	}
	var fs []*image.YCbCr
	if *call != "" {
		fs = recording(*call, *n)
	} else {
		fs = scrolling(*screen, *n)
	}
	if len(fs) == 0 {
		panic("no frames")
	}
	var enc, dec [2][]float64
	var last [2]result
	for _, flat := range []bool{true, false} {
		round(fs, flat)
	} // warm-up
	for _, v := range "ABABBABAAABBBBAA" {
		i := int(v - 'A')
		var best result
		for k := range 5 {
			r := round(fs, i == 0)
			if k == 0 {
				best = r
			} else {
				best.enc = min(best.enc, r.enc)
				best.dec = min(best.dec, r.dec)
			}
		}
		last[i] = best
		divisor := 1e6 * float64(len(fs))
		enc[i] = append(enc[i], float64(best.enc)/divisor)
		dec[i] = append(dec[i], float64(best.dec)/divisor)
	}
	fmt.Printf("%d frames, first %dx%d; exact Y/Cb/Cr on every round\n", len(fs), fs[0].Rect.Dx(), fs[0].Rect.Dy())
	for i, label := range []string{"flat", "recursive"} {
		slices.Sort(enc[i])
		slices.Sort(dec[i])
		r := last[i]
		fmt.Printf("%s: %d bytes (%d definitions bytes), %d upper refs; encode %.3f/%.3f, decode %.3f/%.3f ms/frame (best/median)\n", label, r.wire, r.defs, r.upper, enc[i][0], (enc[i][3]+enc[i][4])/2, dec[i][0], (dec[i][3]+dec[i][4])/2)
	}
}
