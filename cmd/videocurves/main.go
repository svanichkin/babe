// Command videocurves compares the video codecs over recorded camera frames:
// Babe split video, Babe block video and Babe text video (text cells sent
// as a call sends them; all three as BabeCam runs them) against
// x264, x265, VP9 and SVT-AV1 through ffmpeg, set up as BabeCam's (no
// B-frames, no lookahead, a keyframe every 300 frames, 4:2:0). For each
// codec and quality it prints a CSV row: bytes a frame, the mean luma PSNR
// and SSIM of the frames shown against the camera's, and the CPU time a
// frame to code and to decode in one thread (Babe: the best sum of -runs
// runs; ffmpeg: its user and system time less that of copying the raw
// frames through it, which starts it and reads and writes them).
// Charts: scripts/ladder-charts.py -video.
//
//	videocurves [-frames 300] [-runs 3] [-qs "10 20 ..."] [-codecs x264,Babe] call.frames > video.csv
//
// The frames file (uint16 w, h little endian, then w·h YCbCr 4:4:4 triples
// a frame) is a recorded call: private, never committed.
package main

import (
	"bytes"
	"encoding/binary"
	"flag"
	"fmt"
	"image"
	"math"
	"os"
	"os/exec"
	"path/filepath"
	"regexp"
	"runtime"
	"strconv"
	"strings"
	"time"

	"github.com/svanichkin/Babe/pkg/babe"
)

const gop = 300

type ffCodec struct {
	name, format string
	opts         func(q int) []string
}

// ffCodecs are BabeCam's (cmd/babecam/video.go), held to one thread.
func ffCodecs() []ffCodec {
	crf := func(q, hi int) string { return fmt.Sprint(int(math.Round(float64(hi) * float64(100-q) / 100))) }
	g := fmt.Sprint(gop)
	return []ffCodec{
		{"x264", "h264", func(q int) []string {
			return []string{"-c:v", "libx264", "-preset", "veryfast", "-tune", "zerolatency", "-crf", crf(q, 51), "-g", g, "-threads", "1"}
		}},
		{"x265", "hevc", func(q int) []string {
			return []string{"-c:v", "libx265", "-preset", "veryfast", "-tune", "zerolatency", "-crf", crf(q, 51), "-g", g,
				"-x265-params", "log-level=none:pools=1:frame-threads=1"}
		}},
		{"VP9", "ivf", func(q int) []string {
			return []string{"-c:v", "libvpx-vp9", "-deadline", "realtime", "-cpu-used", "8", "-lag-in-frames", "0",
				"-crf", crf(q, 63), "-b:v", "0", "-g", g, "-threads", "1"}
		}},
		{"AV1", "ivf", func(q int) []string {
			return []string{"-c:v", "libsvtav1", "-preset", "10", "-crf", fmt.Sprint(1 + int(math.Round(62*float64(100-q)/100))),
				"-g", g, "-svtav1-params", "pred-struct=1:rtc=1:svt-log-level=1:lp=1"}
		}},
	}
}

func main() {
	nFrames := flag.Int("frames", 300, "frames from the start of the file")
	runs := flag.Int("runs", 3, "Babe: runs over the frames, the best time kept")
	qsFlag := flag.String("qs", "0 10 20 30 40 50 60 70 80 90", "qualities")
	only := flag.String("codecs", "", "only the codecs whose names start with one of these (comma-separated)")
	flag.Parse()
	if flag.NArg() != 1 {
		fmt.Fprintln(os.Stderr, "videocurves [flags] call.frames")
		os.Exit(2)
	}
	runtime.GOMAXPROCS(1)
	frames := load(flag.Arg(0), *nFrames)
	var qs []int
	for _, s := range strings.Fields(*qsFlag) {
		q, err := strconv.Atoi(s)
		check(err)
		qs = append(qs, q)
	}
	want := func(name string) bool {
		if *only == "" {
			return true
		}
		for _, p := range strings.Split(*only, ",") {
			if strings.HasPrefix(name, p) {
				return true
			}
		}
		return false
	}
	fmt.Println("codec,q,bytes,psnr,ssim,enc_ms,dec_ms")
	if want("Babe split video") {
		for _, q := range qs {
			row("Babe split video", q, babeRun(frames, q, *runs, splitVideo))
		}
	}
	if want("Babe block video") {
		for _, q := range qs {
			row("Babe block video", q, babeRun(frames, q, *runs, blockVideo))
		}
	}
	if want("Babe text video") {
		for _, q := range qs {
			row("Babe text video", q, babeRun(frames, q, *runs, textVideo))
		}
	}
	var tmp string
	for _, c := range ffCodecs() {
		if !want(c.name) {
			continue
		}
		if tmp == "" {
			var err error
			tmp, err = os.MkdirTemp("", "videocurves")
			check(err)
			defer os.RemoveAll(tmp)
			writeYUV(filepath.Join(tmp, "in.yuv"), frames)
			base = ffBase(tmp, frames)
		}
		for _, q := range qs {
			row(c.name, q, ffRun(tmp, frames, c, q))
		}
	}
}

type result struct {
	bytes, psnr, ssim, enc, dec float64 // a frame; times in ms
}

func row(name string, q int, r result) {
	fmt.Printf("%s,%d,%.0f,%.3f,%.4f,%.3f,%.3f\n", name, q, r.bytes, r.psnr, r.ssim, r.enc, r.dec)
}

// session codes the frames one by one: a packet a frame and the luma shown.
type session interface {
	encode(f *image.YCbCr, q int) ([]byte, error)
	decode(pk []byte) error
	luma() []byte // of the frame shown (not timed)
}

type split struct {
	enc *babe.SplitVideoEncoder
	dec *babe.SplitVideoDecoder
	y   []byte
}

// splitCoders are BabeCam's split coders (cmd/babecam/codecs.go).
func splitCoders() (*babe.Encoder, *babe.Decoder) {
	e, d := babe.NewEncoder(), babe.NewDecoder()
	e.Mode = babe.ModeSplit
	e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
	e.BTCLeaves, e.BTCFine, e.Fast, e.Blend = true, true, true, true
	e.NoScreen = true // a camera's frames
	return e, d
}

func splitVideo() session {
	e, d := splitCoders()
	_, d2 := splitCoders()
	v := babe.NewSplitVideoEncoder(e, d)
	v.SkipUnchanged = true
	return &split{enc: v, dec: babe.NewSplitVideoDecoder(d2)}
}

func (s *split) encode(f *image.YCbCr, q int) ([]byte, error) {
	pk, _, _, _, err := s.enc.Encode(f, q)
	return pk, err
}

func (s *split) decode(pk []byte) (err error) {
	if pk == nil {
		return nil // the same picture stays
	}
	_, _, s.y, _, _, err = s.dec.Decode(pk)
	return err
}

func (s *split) luma() []byte { return s.y }

type block struct {
	enc *babe.BlockVideoEncoder
	dec *babe.BlockVideoDecoder
}

func blockVideo() session {
	e := babe.NewEncoder()
	e.BlockPalette = true
	ve, vd := babe.NewBlockVideoEncoder(e), babe.NewBlockVideoDecoder(babe.NewDecoder())
	ve.UseAcknowledgedPalette()
	vd.UseAcknowledgedPalette()
	ve.Chat = true
	return &block{ve, vd}
}

func (b *block) encode(f *image.YCbCr, q int) ([]byte, error) { return b.enc.EncodeLadder(f, q) }

// decode draws the frame over the one shown (nil: none sent, the same
// picture stays).
func (b *block) decode(pk []byte) error {
	if pk == nil {
		return nil
	}
	if err := b.dec.Decode(pk); err != nil {
		return err
	}
	return b.enc.AcknowledgePaletteFrame(pk)
}

func (b *block) luma() []byte { return luma(b.dec.Picture()) }

// text is Babe text video as BabeCam's "Text (видео)" (cmd/babecam/codecs.go):
// the grid by the quality, the cell hold at 13, a frame with no changed cell
// not sent but one at least every 200 ms (6 frames at 30 a second).
type text struct {
	enc        *babe.TextVideoEncoder
	dec        *babe.TextVideoDecoder
	data       []byte
	tf         *babe.TextFrame
	w, h       int
	cols, rows int
	unsent     int
}

func textVideo() session { return &text{} }

func (t *text) encode(f *image.YCbCr, q int) ([]byte, error) {
	w, h := f.Rect.Dx(), f.Rect.Dy()
	if t.enc == nil {
		kmin := max(1.0, float64(w)/(4*babe.TextMaxCols), float64(h)/(8*babe.TextMaxRows))
		k := kmin * (1 + 2*float64(100-q)/100)
		t.cols, t.rows = max(1, min(babe.TextMaxCols, int(float64(w)/(4*k)))), max(1, min(babe.TextMaxRows, int(float64(h)/(8*k))))
		t.enc, t.dec, t.w, t.h = babe.NewTextVideoEncoder(false, 0, 0, false), babe.NewTextVideoDecoder(), w, h
		t.enc.SetShapeHold(13)
		t.data = make([]byte, 3*w*h)
	}
	t.enc.SetSkipEmpty(t.tf != nil && t.unsent < 5)
	for i := 0; i < w*h; i++ {
		t.data[3*i], t.data[3*i+1], t.data[3*i+2] = f.Y[i], f.Cb[i], f.Cr[i]
	}
	b, err := t.enc.Encode(babe.TextVideoFrame{Data: t.data, Width: w, Height: h}, t.cols, t.rows)
	if b == nil {
		t.unsent++
	} else {
		t.unsent = 0
	}
	return b, err
}

func (t *text) decode(pk []byte) (err error) {
	if pk == nil {
		return nil
	}
	t.tf, err = t.dec.Decode(pk)
	return err
}

// luma is the cells' Y where the text's encoder took them from (as BabeCam
// draws them: the frame covers the cells' shape, the rest cropped).
func (t *text) luma() []byte {
	tf, w, h := t.tf, t.w, t.h
	cps := babe.TextGlyphCodepoints()
	out := make([]byte, w*h)
	cw, ch := tf.Cols*4, tf.Rows*8
	scale := max(float64(cw)/float64(w), float64(ch)/float64(h))
	sw, sh := max(1, int(float64(w)*scale)), max(1, int(float64(h)*scale))
	xo, yo := max(0, (sw-cw)/2), max(0, (sh-ch)/2)
	for y := 0; y < h; y++ {
		sy := max(0, min(ch-1, y*sh/h-yo))
		for x := 0; x < w; x++ {
			sx := max(0, min(cw-1, x*sw/w-xo))
			i := (sy/8)*tf.Cols + sx/4
			pat, _ := babe.TextGlyphPattern(cps[tf.Glyphs[i]])
			v := tf.BgYCbCr[3*i]
			if pat&(1<<(31-((sy%8)*4+sx%4))) != 0 {
				v = tf.FgYCbCr[3*i]
			}
			out[y*w+x] = v
		}
	}
	return out
}

func babeRun(frames []*image.YCbCr, q, runs int, mk func() session) result {
	var r result
	r.enc, r.dec = math.Inf(1), math.Inf(1)
	for run := range runs {
		s := mk()
		var te, td time.Duration
		var nb int
		var ps, ss float64
		for _, f := range frames {
			t := time.Now()
			pk, err := s.encode(f, q)
			te += time.Since(t)
			check(err)
			t = time.Now()
			err = s.decode(pk)
			td += time.Since(t)
			check(err)
			if run == 0 {
				y := s.luma()
				nb += len(pk)
				w, h := f.Rect.Dx(), f.Rect.Dy()
				sv, mse := ssimMSE(f.Y, y, w, h)
				ps += psnr(mse)
				ss += sv
			}
		}
		n := float64(len(frames))
		if run == 0 {
			r.bytes, r.psnr, r.ssim = float64(nb)/n, ps/n, ss/n
		}
		r.enc = min(r.enc, te.Seconds()*1000/n)
		r.dec = min(r.dec, td.Seconds()*1000/n)
	}
	return r
}

var benchRE = regexp.MustCompile(`bench: utime=([0-9.]+)s stime=([0-9.]+)s`)

// ffmpeg runs ffmpeg with -benchmark and returns its CPU seconds.
func ffmpeg(args ...string) float64 {
	cmd := exec.Command("ffmpeg", append([]string{"-hide_banner", "-nostats", "-loglevel", "info", "-benchmark", "-y"}, args...)...)
	var out bytes.Buffer
	cmd.Stdout, cmd.Stderr = &out, &out
	if err := cmd.Run(); err != nil {
		fmt.Fprintln(os.Stderr, out.String())
		check(err)
	}
	m := benchRE.FindStringSubmatch(out.String())
	if m == nil {
		check(fmt.Errorf("no ffmpeg bench line: %s", out.String()))
	}
	u, _ := strconv.ParseFloat(m[1], 64)
	s, _ := strconv.ParseFloat(m[2], 64)
	return u + s
}

// base is ffmpeg's CPU seconds to copy the raw frames (the least of 5).
var base float64

func ffBase(tmp string, frames []*image.YCbCr) float64 {
	w, h := frames[0].Rect.Dx(), frames[0].Rect.Dy()
	b := math.Inf(1)
	for range 5 {
		b = min(b, ffmpeg("-f", "rawvideo", "-pix_fmt", "yuv420p", "-s", fmt.Sprintf("%dx%d", w, h), "-r", "30",
			"-i", filepath.Join(tmp, "in.yuv"), "-c:v", "rawvideo", "-f", "rawvideo", filepath.Join(tmp, "dec.yuv")))
	}
	return b
}

func ffRun(tmp string, frames []*image.YCbCr, c ffCodec, q int) result {
	w, h := frames[0].Rect.Dx(), frames[0].Rect.Dy()
	n := float64(len(frames))
	in, stream, dec := filepath.Join(tmp, "in.yuv"), filepath.Join(tmp, "s."+c.format), filepath.Join(tmp, "dec.yuv")
	args := []string{"-f", "rawvideo", "-pix_fmt", "yuv420p", "-s", fmt.Sprintf("%dx%d", w, h), "-r", "30", "-i", in, "-bf", "0"}
	args = append(append(args, c.opts(q)...), "-f", c.format, stream)
	te := ffmpeg(args...)
	td := ffmpeg("-threads", "1", "-i", stream, "-f", "rawvideo", "-pix_fmt", "yuv420p", dec)
	st, err := os.Stat(stream)
	check(err)
	size := float64(st.Size())
	if c.format == "ivf" { // the file's header and a header a frame
		size -= 32 + 12*n
	}
	data, err := os.ReadFile(dec)
	check(err)
	fs := w*h + 2*((w+1)/2)*((h+1)/2)
	if len(data) < len(frames)*fs {
		check(fmt.Errorf("%s q%d: %d decoded bytes, want %d", c.name, q, len(data), len(frames)*fs))
	}
	var ps, ss float64
	for i, f := range frames {
		sv, mse := ssimMSE(f.Y, data[i*fs:i*fs+w*h], w, h)
		ps += psnr(mse)
		ss += sv
	}
	return result{size / n, ps / n, ss / n, max(te-base, 0) * 1000 / n, max(td-base, 0) * 1000 / n}
}

// writeYUV writes the frames as raw 4:2:0 (the chroma a 2x2 mean).
func writeYUV(path string, frames []*image.YCbCr) {
	var buf bytes.Buffer
	for _, f := range frames {
		w, h := f.Rect.Dx(), f.Rect.Dy()
		buf.Write(f.Y[:w*h])
		for _, p := range [][]byte{f.Cb, f.Cr} {
			for y := 0; y < h; y += 2 {
				for x := 0; x < w; x += 2 {
					s, k := 0, 0
					for dy := range 2 {
						for dx := range 2 {
							if y+dy < h && x+dx < w {
								s += int(p[(y+dy)*w+x+dx])
								k++
							}
						}
					}
					buf.WriteByte(byte((s + k/2) / k))
				}
			}
		}
	}
	check(os.WriteFile(path, buf.Bytes(), 0o600))
}

// load reads up to n frames of the first frame's size.
func load(path string, n int) []*image.YCbCr {
	data, err := os.ReadFile(path)
	check(err)
	var frames []*image.YCbCr
	for len(data) >= 4 && len(frames) < n {
		w, h := int(binary.LittleEndian.Uint16(data)), int(binary.LittleEndian.Uint16(data[2:]))
		if len(frames) > 0 && (w != frames[0].Rect.Dx() || h != frames[0].Rect.Dy()) {
			break
		}
		im := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
		for i := 0; i < w*h; i++ {
			im.Y[i], im.Cb[i], im.Cr[i] = data[4+3*i], data[5+3*i], data[6+3*i]
		}
		frames = append(frames, im)
		data = data[4+w*h*3:]
	}
	if len(frames) == 0 {
		check(fmt.Errorf("%s: no frames", path))
	}
	return frames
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
// squared error (as cmd/laddercurves).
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

func check(err error) {
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}
