// planlog collects the planner's decisions for its network
// (docs/BSM4_BACKLOG.md, item 18): it codes pictures as the command line's
// -smooth (serially) at several qualities, and recorded video frames as
// Say does, and writes every node classic.PlanLog sees: the picture's
// number, the quality, whether video, the decision and the features.
//
//	go run ./cmd/planlog -local "$HOME/Downloads,$HOME/Vault/Media/Screenshots" \
//	    -n 200 -frames rec/call1.frames -out plan.bin
//
// The pictures are private: the output stays local.
package main

import (
	"bufio"
	"encoding/binary"
	"flag"
	"fmt"
	"image"
	"image/draw"
	_ "image/jpeg"
	_ "image/png"
	"io/fs"
	"math"
	"math/rand"
	"os"
	"path/filepath"
	"sort"
	"strconv"
	"strings"

	"github.com/svanichkin/Babe/classic"
)

// A record: picture uint32, q, video, flags (1 split, 2 two-tone, 4 copy),
// log2 w, log2 h, depth, then the features as float32.
const recSize = 4 + 6 + 4*classic.PlanFeatures

func main() {
	local := flag.String("local", "", "comma-separated folders of pictures")
	n := flag.Int("n", 200, "pictures taken (at random, by -seed)")
	seed := flag.Int64("seed", 1, "the pictures' shuffle")
	qs := flag.String("q", "10,20,30,40,50,60,70,80,90", "qualities")
	maxPx := flag.Int("maxpx", 1<<20, "larger pictures are shrunk to about this many pixels")
	frames := flag.String("frames", "", "comma-separated recorded frames (rec/*.frames)")
	nf := flag.Int("nf", 300, "frames taken from each recording")
	vqs := flag.String("vq", "10,20,30,40,50,60,70", "video qualities")
	out := flag.String("out", "plan.bin", "output")
	keep := flag.Float64("keep", 1, "the share of the nodes kept (at random)")
	id0 := flag.Int("id0", 0, "the first picture's number (to add to another run's records)")
	flag.Parse()

	f, err := os.Create(*out)
	if err != nil {
		panic(err)
	}
	defer f.Close()
	w := bufio.NewWriterSize(f, 1<<20)
	defer w.Flush()

	var rec [recSize]byte
	id := uint32(*id0)
	var q, video byte
	var count, splits int
	pick := rand.New(rand.NewSource(*seed + 1))
	classic.PlanLog = func(s *classic.PlanSample) {
		if *keep < 1 && pick.Float64() >= *keep {
			return
		}
		binary.LittleEndian.PutUint32(rec[0:], id)
		rec[4], rec[5] = q, video
		fl := byte(0)
		if s.Split {
			fl |= 1
			splits++
		}
		if s.BTC {
			fl |= 2
		}
		if s.Copy {
			fl |= 4
		}
		rec[6] = fl
		rec[7], rec[8], rec[9] = byte(math.Log2(float64(s.W))), byte(math.Log2(float64(s.H))), byte(s.Depth)
		for i, v := range s.F {
			binary.LittleEndian.PutUint32(rec[10+4*i:], math.Float32bits(v))
		}
		w.Write(rec[:])
		count++
	}

	for _, path := range pictures(*local, *n, *seed) {
		img, err := load(path, *maxPx)
		if err != nil {
			fmt.Fprintln(os.Stderr, "skip", filepath.Base(path), err)
			continue
		}
		for _, qq := range ints(*qs) {
			q, video = byte(qq), 0
			e := smoothEncoder()
			if _, err := e.Encode(img, qq, false); err != nil {
				fmt.Fprintln(os.Stderr, "skip", filepath.Base(path), qq, err)
			}
		}
		fmt.Fprintf(os.Stderr, "%d %s: %d nodes, %.1f%% split\n", id, filepath.Base(path), count, 100*float64(splits)/float64(max(1, count)))
		id++
	}
	for _, path := range strings.Split(*frames, ",") {
		if path == "" {
			continue
		}
		fr, err := readFrames(path, *nf)
		if err != nil {
			fmt.Fprintln(os.Stderr, "skip", path, err)
			continue
		}
		for _, qq := range ints(*vqs) {
			q, video = byte(qq), 1
			e, d := videoCoders()
			ve := classic.NewVideoEncoder(e, d)
			for _, im := range fr {
				if _, _, _, _, err := ve.Encode(im, qq); err != nil {
					panic(err)
				}
			}
			fmt.Fprintf(os.Stderr, "%d %s q%d: %d nodes, %.1f%% split\n", id, filepath.Base(path), qq, count, 100*float64(splits)/float64(max(1, count)))
		}
		id++
	}
}

// smoothEncoder is the command line's -smooth, serial.
func smoothEncoder() *classic.Encoder {
	e := classic.NewEncoder()
	e.ClassicLadder = true
	e.SparseCorners, e.LargeGradients, e.CornerMinSize = true, true, 5
	e.GlyphDownscaleAuto, e.PatternLines = true, true
	e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
	e.Fast, e.BTCLeaves, e.BTCFine = true, true, true
	e.TextNN, e.Blend = true, true
	e.Parallel = false
	return e
}

// videoCoders are Say's -smooth video coders, serial.
func videoCoders() (*classic.Encoder, *classic.Decoder) {
	e := classic.NewEncoder()
	d := classic.NewDecoder()
	e.SparseCorners, e.LargeGradients, e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true, true, true
	e.CornerMinSize = 5
	e.GlyphDownscaleAuto, e.PatternLines = true, true
	e.BTCLeaves, e.BTCFine, e.Fast, e.Blend = true, true, true, true
	d.Smooth = true
	e.Parallel, d.Parallel = false, false
	return e, d
}

func ints(s string) []int {
	var v []int
	for _, f := range strings.Split(s, ",") {
		if x, err := strconv.Atoi(strings.TrimSpace(f)); err == nil {
			v = append(v, x)
		}
	}
	return v
}

// pictures lists the JPEG and PNG files under the folders and takes n of
// them at random (the same for the same seed).
func pictures(dirs string, n int, seed int64) []string {
	var all []string
	for _, dir := range strings.Split(dirs, ",") {
		if dir == "" {
			continue
		}
		filepath.WalkDir(dir, func(p string, d fs.DirEntry, err error) error {
			if err != nil || d.IsDir() {
				return nil
			}
			switch strings.ToLower(filepath.Ext(p)) {
			case ".jpg", ".jpeg", ".png":
				all = append(all, p)
			}
			return nil
		})
	}
	sort.Strings(all)
	rand.New(rand.NewSource(seed)).Shuffle(len(all), func(i, j int) { all[i], all[j] = all[j], all[i] })
	return all[:min(n, len(all))]
}

// load decodes a picture as opaque RGBA, box-shrunk by a whole factor to
// about maxPx pixels at most.
func load(path string, maxPx int) (*image.RGBA, error) {
	f, err := os.Open(path)
	if err != nil {
		return nil, err
	}
	defer f.Close()
	src, _, err := image.Decode(f)
	if err != nil {
		return nil, err
	}
	b := src.Bounds()
	rgba := image.NewRGBA(image.Rect(0, 0, b.Dx(), b.Dy()))
	draw.Draw(rgba, rgba.Rect, src, b.Min, draw.Src)
	k := 1
	for b.Dx()/k*(b.Dy()/k) > maxPx {
		k++
	}
	w, h := b.Dx()/k, b.Dy()/k
	if w < 16 || h < 16 {
		return nil, fmt.Errorf("too small")
	}
	out := image.NewRGBA(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			var s [3]int
			for yy := y * k; yy < y*k+k; yy++ {
				for xx := x * k; xx < x*k+k; xx++ {
					p := rgba.Pix[yy*rgba.Stride+4*xx:]
					s[0], s[1], s[2] = s[0]+int(p[0]), s[1]+int(p[1]), s[2]+int(p[2])
				}
			}
			o := out.Pix[y*out.Stride+4*x:]
			kk := k * k
			o[0], o[1], o[2], o[3] = byte((s[0]+kk/2)/kk), byte((s[1]+kk/2)/kk), byte((s[2]+kk/2)/kk), 255
		}
	}
	return out, nil
}

// readFrames reads up to n frames of a recording: each its width and height
// (uint16) and its Y, Cb, Cr interleaved at full resolution.
func readFrames(path string, n int) ([]*image.YCbCr, error) {
	data, err := os.ReadFile(path)
	if err != nil {
		return nil, err
	}
	var frames []*image.YCbCr
	for len(data) >= 4 && len(frames) < n {
		w, h := int(binary.LittleEndian.Uint16(data)), int(binary.LittleEndian.Uint16(data[2:]))
		k := w * h * 3
		if len(data) < 4+k {
			break
		}
		im := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
		for i := 0; i < w*h; i++ {
			im.Y[i], im.Cb[i], im.Cr[i] = data[4+3*i], data[5+3*i], data[6+3*i]
		}
		frames = append(frames, im)
		data = data[4+k:]
	}
	return frames, nil
}
