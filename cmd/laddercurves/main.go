// Command laddercurves measures Babe's block, text and split modes, each on
// its own scale, and Go's JPEG at every quality q0-q100 on camera-like
// frames: bytes, luma PSNR and SSIM against the frame in RGB,
// encode and decode times. It prints CSV for scripts/ladder-charts.py.
//
// Each PNG is taken as a camera's frame (4:2:0 YCbCr). The times are the
// best of -runs rounds of each frame, the frames coded in turn (no frame
// twice in a row: the text's cell memo would find every cell).
//
//	go run ./cmd/laddercurves -runs 25 frames/*.png > curves.csv
package main

import (
	"bytes"
	"flag"
	"fmt"
	"image"
	"image/draw"
	"image/jpeg"
	"image/png"
	"math"
	"os"
	"os/exec"
	"strings"
	"time"

	"github.com/svanichkin/Babe/pkg/babe"
)

type codec struct {
	name string
	// run codes f at q and returns the file and its decoder.
	run func(f *image.YCbCr, q int) ([]byte, func() *image.RGBA)
	// External codecs (their command-line tools): every step-th q, their
	// processes' start (start[0] coding, start[1] decoding) taken off the
	// times.
	step  int
	start [2]time.Duration
	// image decodes the file run made last for f when its decoder returned
	// none (external codecs: the timed decode writes a raw file).
	image func(f *image.YCbCr) *image.RGBA
}

// tool is an external codec's command-line pair: its coder's arguments for
// a quality, its decoder's, the file's extension.
type tool struct {
	name, ext  string
	enc, dec   string
	encArgs    func(in, out string, q int) []string
	decArgs    func(in, out string) []string // to a PNG (the metrics, untimed)
	rawExt     string                        // the timed decode's output (raw: writing a PNG took longer than decoding)
	version    []string                      // a quick run, for the process's start
	versionDec []string
}

var tools = []tool{
	{"WebP", "webp", "cwebp", "dwebp",
		func(in, out string, q int) []string { return []string{"-quiet", "-q", fmt.Sprint(q), in, "-o", out} },
		func(in, out string) []string { return []string{"-quiet", in, "-o", out} }, "ppm",
		[]string{"-version"}, []string{"-version"}},
	{"AVIF", "avif", "avifenc", "avifdec",
		func(in, out string, q int) []string { return []string{"-q", fmt.Sprint(q), in, out} },
		func(in, out string) []string { return []string{in, out} }, "y4m",
		[]string{"--version"}, []string{"--version"}},
	{"JPEG XL", "jxl", "cjxl", "djxl",
		func(in, out string, q int) []string { return []string{"-q", fmt.Sprint(max(1, q)), "--quiet", in, out} },
		func(in, out string) []string { return []string{"--quiet", in, out} }, "ppm",
		[]string{"--version"}, []string{"--version"}},
	{"HEIC", "heic", "heif-enc", "heif-dec",
		func(in, out string, q int) []string { return []string{"-q", fmt.Sprint(q), in, "-o", out} },
		func(in, out string) []string { return []string{in, out} }, "y4m",
		[]string{"--version"}, []string{"--version"}},
}

// run starts name with args and waits; it panics with its output on failure.
func run(name string, args ...string) {
	if out, err := exec.Command(name, args...).CombinedOutput(); err != nil {
		panic(fmt.Sprintf("%s %v: %v\n%s", name, args, err, out))
	}
}

// startTime is the least of 5 runs of name args: the process's start.
func startTime(name string, args []string) time.Duration {
	best := time.Hour
	for range 5 {
		t := time.Now()
		exec.Command(name, args...).Run()
		best = min(best, time.Since(t))
	}
	return best
}

// external is tool t as a codec: each frame given as the PNG of its RGB
// (written once into dir), the file read back, the decoder's PNG read.
func external(t tool, dir string, index map[*image.YCbCr]int, srcs []*image.RGBA) codec {
	return codec{name: t.name, step: 5,
		start: [2]time.Duration{startTime(t.enc, t.version), startTime(t.dec, t.versionDec)},
		run: func(f *image.YCbCr, q int) ([]byte, func() *image.RGBA) {
			i := index[f]
			in := fmt.Sprintf("%s/%d.png", dir, i)
			if _, err := os.Stat(in); err != nil {
				w, err := os.Create(in)
				check(err)
				check(png.Encode(w, srcs[i]))
				w.Close()
			}
			out := fmt.Sprintf("%s/%d.%s", dir, i, t.ext)
			run(t.enc, t.encArgs(in, out, q)...)
			b, err := os.ReadFile(out)
			check(err)
			return b, func() *image.RGBA {
				// Timed: to a raw format (writing a PNG took longer than
				// decoding); the picture for the metrics by image.
				raw := fmt.Sprintf("%s/%d-back.%s", dir, i, t.rawExt)
				args := t.decArgs(out, raw)
				if t.dec == "dwebp" {
					args = append([]string{"-ppm"}, args...)
				}
				run(t.dec, args...)
				return nil
			}
		},
		image: func(f *image.YCbCr) *image.RGBA {
			i := index[f]
			out := fmt.Sprintf("%s/%d.%s", dir, i, t.ext)
			back := fmt.Sprintf("%s/%d-back.png", dir, i)
			run(t.dec, t.decArgs(out, back)...)
			r, err := os.Open(back)
			check(err)
			defer r.Close()
			im, err := png.Decode(r)
			check(err)
			return toRGBA(im)
		}}
}

func main() {
	runs := flag.Int("runs", 5, "timing rounds per frame and quality (the best is kept)")
	cblur := flag.Int("cblur", 0, "block: Decoder.BlockChromaBlur (0 its default, -1 none)")
	only := flag.String("codecs", "", "only the codecs whose names start with one of these (comma-separated)")
	noExt := flag.Bool("noext", false, "without the external codecs (WebP, AVIF, JPEG XL, HEIC through their command-line tools)")
	flag.Parse()
	if flag.NArg() == 0 {
		fmt.Fprintln(os.Stderr, "usage: laddercurves [-runs N] frame.png ...")
		os.Exit(2)
	}
	var frames []*image.YCbCr
	var refs [][]byte
	var srcs []*image.RGBA // the frames in RGB, for the chroma's PSNR
	for _, p := range flag.Args() {
		f, err := load(p)
		if err != nil {
			fmt.Fprintln(os.Stderr, err)
			os.Exit(1)
		}
		frames = append(frames, f)
		// The reference: the frame in RGB as Go draws it (what a lossless
		// decode gives back), its luma by the same formula as the decoded's.
		refs = append(refs, luma(toRGBA(f)))
		srcs = append(srcs, toRGBA(f))
	}

	blk, blkD := babe.NewEncoder(), babe.NewDecoder()
	blkD.BlockChromaBlur = *cblur
	txt, txtD := babe.NewEncoder(), babe.NewDecoder()
	txt.Mode = babe.ModeText
	sm, smD := babe.NewEncoder(), babe.NewDecoder()
	sm.Mode = babe.ModeSplit
	sm.LumaSplit, sm.ChromaSplit, sm.JointSplit = true, true, true
	sm.BTCLeaves, sm.BTCFine, sm.Fast, sm.Blend = true, true, true, true
	sm.TextNN = true
	codecs := []codec{
		{name: "Babe block", run: func(f *image.YCbCr, q int) ([]byte, func() *image.RGBA) {
			b, err := blk.Encode(f, q, false)
			check(err)
			return b, func() *image.RGBA { im, err := blkD.Decode(b, false); check(err); return im }
		}},
		{name: "Babe text", run: func(f *image.YCbCr, q int) ([]byte, func() *image.RGBA) {
			b, err := txt.Encode(f, q, false)
			check(err)
			return b, func() *image.RGBA { im, err := txtD.Decode(b, false); check(err); return im }
		}},
		{name: "Babe split", run: func(f *image.YCbCr, q int) ([]byte, func() *image.RGBA) {
			b, err := sm.Encode(f, q, false)
			check(err)
			return b, func() *image.RGBA { im, err := smD.Decode(b, false); check(err); return toRGBA(im) }
		}},
		{name: "JPEG", run: func(f *image.YCbCr, q int) ([]byte, func() *image.RGBA) {
			var buf bytes.Buffer
			check(jpeg.Encode(&buf, f, &jpeg.Options{Quality: max(1, q)}))
			b := buf.Bytes()
			return b, func() *image.RGBA { im, err := jpeg.Decode(bytes.NewReader(b)); check(err); return toRGBA(im) }
		}},
	}

	if !*noExt {
		dir, err := os.MkdirTemp("", "laddercurves")
		check(err)
		defer os.RemoveAll(dir)
		index := map[*image.YCbCr]int{}
		for i, f := range frames {
			index[f] = i
		}
		for _, t := range tools {
			if _, err := exec.LookPath(t.enc); err != nil {
				fmt.Fprintln(os.Stderr, "no", t.enc+": skipped")
				continue
			}
			if *only != "" && !hasPrefix(t.name, *only) {
				continue
			}
			codecs = append(codecs, external(t, dir, index, srcs))
		}
	}
	fmt.Println("codec,q,bytes,psnr,ssim,enc_ms,dec_ms,cb_psnr,cr_psnr")
	for _, c := range codecs {
		if *only != "" {
			keep := false
			for _, p := range strings.Split(*only, ",") {
				keep = keep || strings.HasPrefix(c.name, p)
			}
			if !keep {
				continue
			}
		}
		for q := 0; q <= 100; q++ {
			if c.step > 1 && q%c.step != 0 {
				continue
			}
			be := make([]time.Duration, len(frames))
			bd := make([]time.Duration, len(frames))
			for i := range be {
				be[i], bd[i] = time.Hour, time.Hour
			}
			for range *runs {
				for i, f := range frames {
					t := time.Now()
					_, dec := c.run(f, q)
					be[i] = min(be[i], max(0, time.Since(t)-c.start[0]))
					t = time.Now()
					dec()
					bd[i] = min(bd[i], max(0, time.Since(t)-c.start[1]))
				}
			}
			var by, ps, ss, et, dt, pcb, pcr float64
			for i, f := range frames {
				b, dec := c.run(f, q)
				im := dec()
				if im == nil {
					im = c.image(f)
				}
				s, mse := ssimMSE(refs[i], luma(im), f.Rect.Dx(), f.Rect.Dy())
				cb, cr := chromaMSE(srcs[i], im)
				by += float64(len(b))
				ps += psnr(mse)
				pcb += psnr(cb)
				pcr += psnr(cr)
				ss += s
				et += be[i].Seconds() * 1000
				dt += bd[i].Seconds() * 1000
			}
			n := float64(len(frames))
			fmt.Printf("%s,%d,%.0f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f\n", c.name, q, by/n, ps/n, ss/n, et/n, dt/n, pcb/n, pcr/n)
		}
	}
}

func check(err error) {
	if err != nil {
		panic(err)
	}
}

// load reads a PNG as a camera's frame: 4:2:0 YCbCr, the chroma the mean
// of each 2x2 (JFIF's matrix, as Go's).
func load(p string) (*image.YCbCr, error) {
	f, err := os.Open(p)
	if err != nil {
		return nil, err
	}
	defer f.Close()
	im, err := png.Decode(f)
	if err != nil {
		return nil, fmt.Errorf("%s: %w", p, err)
	}
	rgba := toRGBA(im)
	w, h := rgba.Rect.Dx(), rgba.Rect.Dy()
	y := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio420)
	px := func(i, j int) (r, g, b int32) {
		p := rgba.Pix[j*rgba.Stride+4*i:]
		return int32(p[0]), int32(p[1]), int32(p[2])
	}
	for j := range h {
		for i := range w {
			r, g, b := px(i, j)
			y.Y[y.YOffset(i, j)] = byte((19595*r + 38470*g + 7471*b + 1<<15) >> 16)
		}
	}
	for j := 0; j < (h+1)/2; j++ {
		for i := 0; i < (w+1)/2; i++ {
			var sb, sr, n int32
			for dj := range 2 {
				for di := range 2 {
					x, yy := 2*i+di, 2*j+dj
					if x >= w || yy >= h {
						continue
					}
					r, g, b := px(x, yy)
					sb += (-11056*r - 21712*g + 32768*b + 257<<15) >> 16
					sr += (32768*r - 27440*g - 5328*b + 257<<15) >> 16
					n++
				}
			}
			o := j*y.CStride + i
			y.Cb[o], y.Cr[o] = byte((sb+n/2)/n), byte((sr+n/2)/n)
		}
	}
	return y, nil
}

func toRGBA(im image.Image) *image.RGBA {
	if r, ok := im.(*image.RGBA); ok {
		return r
	}
	r := image.NewRGBA(im.Bounds())
	draw.Draw(r, r.Rect, im, im.Bounds().Min, draw.Src)
	return r
}

// luma is the picture's Y (JFIF's weights, rounded).
func luma(im *image.RGBA) []byte {
	w, h := im.Rect.Dx(), im.Rect.Dy()
	out := make([]byte, w*h)
	for y := range h {
		p := im.Pix[y*im.Stride:]
		for x := range w {
			r, g, b := int32(p[4*x]), int32(p[4*x+1]), int32(p[4*x+2])
			out[y*w+x] = byte((19595*r + 38470*g + 7471*b + 1<<15) >> 16)
		}
	}
	return out
}

// ssimMSE is the mean SSIM over 8x8 windows a step of 4 apart, and the mean
// squared error.
func ssimMSE(a, b []byte, w, h int) (ssim, mse float64) {
	const c1, c2 = (0.01 * 255) * (0.01 * 255), (0.03 * 255) * (0.03 * 255)
	var se int64
	for i := range a[:w*h] {
		d := int64(a[i]) - int64(b[i])
		se += d * d
	}
	mse = float64(se) / float64(w*h)
	var sum float64
	n := 0
	for y := 0; y+8 <= h; y += 4 {
		for x := 0; x+8 <= w; x += 4 {
			var sa, sb, saa, sbb, sab int64
			for j := range 8 {
				ra, rb := a[(y+j)*w+x:], b[(y+j)*w+x:]
				for i := range 8 {
					va, vb := int64(ra[i]), int64(rb[i])
					sa, sb = sa+va, sb+vb
					saa, sbb, sab = saa+va*va, sbb+vb*vb, sab+va*vb
				}
			}
			const k = 64.0
			ma, mb := float64(sa)/k, float64(sb)/k
			va := float64(saa)/k - ma*ma
			vb := float64(sbb)/k - mb*mb
			cv := float64(sab)/k - ma*mb
			sum += (2*ma*mb + c1) * (2*cv + c2) / ((ma*ma + mb*mb + c1) * (va + vb + c2))
			n++
		}
	}
	return sum / float64(n), mse
}

// psnr is the PSNR of a mean squared error (99: none, lossless).
func psnr(mse float64) float64 {
	if mse <= 0 {
		return 99
	}
	return 10 * math.Log10(255*255/mse)
}

// chromaMSE is the mean squared error of Cb and Cr of b against a (JFIF's
// matrix, rounded as Go's).
func chromaMSE(a, b *image.RGBA) (cb, cr float64) {
	w, h := a.Rect.Dx(), a.Rect.Dy()
	var sb, sr int64
	for y := range h {
		p, q := a.Pix[y*a.Stride:], b.Pix[y*b.Stride:]
		for x := range w {
			r0, g0, b0 := int32(p[4*x]), int32(p[4*x+1]), int32(p[4*x+2])
			r1, g1, b1 := int32(q[4*x]), int32(q[4*x+1]), int32(q[4*x+2])
			d := int64((-11056*r0-21712*g0+32768*b0)>>16) - int64((-11056*r1-21712*g1+32768*b1)>>16)
			sb += d * d
			d = int64((32768*r0-27440*g0-5328*b0)>>16) - int64((32768*r1-27440*g1-5328*b1)>>16)
			sr += d * d
		}
	}
	n := float64(w * h)
	return float64(sb) / n, float64(sr) / n
}

// hasPrefix reports whether name starts with one of the comma-separated
// prefixes.
func hasPrefix(name, prefixes string) bool {
	for _, p := range strings.Split(prefixes, ",") {
		if strings.HasPrefix(name, p) {
			return true
		}
	}
	return false
}
