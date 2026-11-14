//go:build darwin || linux

// Command codecbench compares warmed BABE -smooth and Go JPEG cycles at nearby
// file sizes. Source loading, quality matching and metrics are not timed.
package main

import (
	"bytes"
	"crypto/sha256"
	"encoding/json"
	"flag"
	"fmt"
	"image"
	"image/draw"
	"image/jpeg"
	_ "image/png"
	"math"
	"math/rand"
	"os"
	"runtime"
	"strconv"
	"strings"
	"syscall"
	"time"

	"github.com/svanichkin/Babe/classic"
)

type measurement struct {
	Codec         string  `json:"codec"`
	Quality       int     `json:"quality"`
	TargetQuality int     `json:"babe_target_quality"`
	Round         int     `json:"round"`
	Bytes         int     `json:"bytes"`
	Encode        float64 `json:"encode_ms"`
	Decode        float64 `json:"decode_ms"`
	Cycle         float64 `json:"cycle_ms"`
	CPU           float64 `json:"cpu_ms"`
	PSNR          float64 `json:"rgb_psnr_db"`
	Pixels        string  `json:"pixels_sha256"`
	Stream        string  `json:"stream_sha256"`
}

type codecCase struct {
	codec     string
	q, target int
	encode    func() ([]byte, error)
	decode    func([]byte) (*image.RGBA, error)
	data      []byte
	pixels    string
	psnr      float64
}

func rgba(img image.Image) *image.RGBA {
	out := image.NewRGBA(image.Rect(0, 0, img.Bounds().Dx(), img.Bounds().Dy()))
	draw.Draw(out, out.Bounds(), img, img.Bounds().Min, draw.Src)
	return out
}

func jpegEncode(img image.Image, q int) ([]byte, error) {
	var b bytes.Buffer
	err := jpeg.Encode(&b, img, &jpeg.Options{Quality: q})
	return b.Bytes(), err
}

func newCase(img *image.RGBA, codec string, q, target int) (*codecCase, error) {
	c := &codecCase{codec: codec, q: q, target: target}
	if codec == "babe" {
		e, d := classic.NewEncoder(), classic.NewDecoder()
		e.SparseCorners, e.LargeGradients, e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true, true, true
		d.Smooth = true
		c.encode = func() ([]byte, error) { return e.Encode(img, q, false) }
		c.decode = func(b []byte) (*image.RGBA, error) { return d.Decode(b, false) }
	} else {
		c.encode = func() ([]byte, error) { return jpegEncode(img, q) }
		c.decode = func(b []byte) (*image.RGBA, error) {
			im, err := jpeg.Decode(bytes.NewReader(b))
			if err != nil {
				return nil, err
			}
			return rgba(im), nil
		}
	}
	// Warm the complete cycle and preserve an independent output for verification.
	b, err := c.encode()
	if err != nil {
		return nil, err
	}
	c.data = bytes.Clone(b)
	out, err := c.decode(b)
	if err != nil {
		return nil, err
	}
	c.pixels = fmt.Sprintf("%x", sha256.Sum256(out.Pix))
	var sq float64
	for i := 0; i < len(img.Pix); i += 4 {
		for k := 0; k < 3; k++ {
			v := float64(img.Pix[i+k]) - float64(out.Pix[i+k])
			sq += v * v
		}
	}
	c.psnr = 10 * math.Log10(255*255*float64(len(img.Pix)/4*3)/math.Max(sq, 1e-9))
	return c, nil
}

func measure(c *codecCase, n, round int) (measurement, error) {
	var et, dt time.Duration
	var before, after syscall.Rusage
	if err := syscall.Getrusage(syscall.RUSAGE_SELF, &before); err != nil {
		return measurement{}, err
	}
	var data []byte
	var out *image.RGBA
	var err error
	for i := 0; i < n; i++ {
		t := time.Now()
		data, err = c.encode()
		et += time.Since(t)
		if err != nil {
			return measurement{}, err
		}
		t = time.Now()
		out, err = c.decode(data)
		dt += time.Since(t)
		if err != nil {
			return measurement{}, err
		}
	}
	if err := syscall.Getrusage(syscall.RUSAGE_SELF, &after); err != nil {
		return measurement{}, err
	}
	pixels := fmt.Sprintf("%x", sha256.Sum256(out.Pix))
	if !bytes.Equal(c.data, data) || pixels != c.pixels {
		return measurement{}, fmt.Errorf("%s q%d output changed after warmup", c.codec, c.q)
	}
	cpu := float64(after.Utime.Sec-before.Utime.Sec+after.Stime.Sec-before.Stime.Sec)*1000 + float64(after.Utime.Usec-before.Utime.Usec+after.Stime.Usec-before.Stime.Usec)/1000
	return measurement{c.codec, c.q, c.target, round, len(data), float64(et) / 1e6 / float64(n), float64(dt) / 1e6 / float64(n), float64(et+dt) / 1e6 / float64(n), cpu / float64(n), c.psnr, pixels, fmt.Sprintf("%x", sha256.Sum256(data))}, nil
}

func run() error {
	input := flag.String("input", "4.jpg", "source image")
	qualities := flag.String("qualities", "10,50,80", "BABE lossy qualities; JPEG quality is matched by size")
	rounds := flag.Int("rounds", 3, "number of shuffled rounds (at least 3)")
	n := flag.Int("n", 10, "complete cycles per case per round")
	flag.Parse()
	if *rounds < 3 || *n < 1 {
		return fmt.Errorf("require at least 3 rounds and positive n")
	}
	var qs []int
	for _, s := range strings.Split(*qualities, ",") {
		q, err := strconv.Atoi(s)
		if err != nil || q < 0 || q >= 100 {
			return fmt.Errorf("lossy qualities must be 0–99")
		}
		qs = append(qs, q)
	}
	f, err := os.Open(*input)
	if err != nil {
		return err
	}
	im, _, err := image.Decode(f)
	f.Close()
	if err != nil {
		return err
	}
	img := rgba(im)
	// Exhaustive matching avoids assuming JPEG size is strictly monotonic in q.
	var sizes [101]int
	for q := 1; q <= 100; q++ {
		b, err := jpegEncode(img, q)
		if err != nil {
			return err
		}
		sizes[q] = len(b)
	}
	var cases []*codecCase
	for _, q := range qs {
		b, err := newCase(img, "babe", q, q)
		if err != nil {
			return err
		}
		best := 1
		dist := func(q int) int {
			d := sizes[q] - len(b.data)
			if d < 0 {
				return -d
			}
			return d
		}
		for j := 2; j <= 100; j++ {
			if dist(j) < dist(best) {
				best = j
			}
		}
		j, err := newCase(img, "go-jpeg", best, q)
		if err != nil {
			return err
		}
		cases = append(cases, b, j)
	}
	var rows []measurement
	for round := 1; round <= *rounds; round++ {
		order := rand.New(rand.NewSource(int64(7341 + round))).Perm(len(cases))
		for _, i := range order {
			m, err := measure(cases[i], *n, round)
			if err != nil {
				return err
			}
			rows = append(rows, m)
			fmt.Fprintf(os.Stderr, "round %d %s q%d: %.3f + %.3f ms, %d B\n", round, m.Codec, m.Quality, m.Encode, m.Decode, m.Bytes)
		}
	}
	return json.NewEncoder(os.Stdout).Encode(map[string]any{"input": *input, "width": img.Bounds().Dx(), "height": img.Bounds().Dy(), "rgb_sha256": fmt.Sprintf("%x", sha256.Sum256(img.Pix)), "go": runtime.Version(), "os": runtime.GOOS, "arch": runtime.GOARCH, "gomaxprocs": runtime.GOMAXPROCS(0), "rounds": *rounds, "iterations": *n, "measurements": rows})
}

func main() {
	if err := run(); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}
