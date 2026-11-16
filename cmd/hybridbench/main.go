//go:build darwin || linux

// Command hybridbench measures the in-memory -smooth -hybrid codec cycle.
// Image loading, RGBA conversion, warmup and pixel checks are not timed.
package main

import (
	"bytes"
	"crypto/sha256"
	"encoding/json"
	"flag"
	"fmt"
	"image"
	"image/draw"
	_ "image/jpeg"
	_ "image/png"
	"math"
	"os"
	"runtime"
	"runtime/pprof"
	"syscall"
	"time"

	"github.com/svanichkin/Babe/classic"
)

func main() {
	input := flag.String("input", "benchmark.jpg", "source image")
	q := flag.Int("q", 50, "lossy quality, 0–99")
	prof := flag.String("profile", "", "optional CPU profile (includes output verification)")
	hybrid := flag.Bool("hybrid", true, "enable hybrid cells alongside smooth planning")
	n := flag.Int("rounds", 3, "complete warmed cycles, at least three")
	flag.Parse()
	if *n < 3 || *q < 0 || *q > 99 {
		fmt.Fprintln(os.Stderr, "require at least three rounds and quality 0–99")
		os.Exit(2)
	}
	f, e := os.Open(*input)
	check(e)
	im, format, e := image.Decode(f)
	check(e)
	f.Close()
	img := image.NewRGBA(im.Bounds())
	draw.Draw(img, img.Bounds(), im, im.Bounds().Min, draw.Src)
	enc, dec := classic.NewEncoder(), classic.NewDecoder()
	enc.CornerMinSize = 5
	enc.GlyphDownscaleAuto = true
	enc.PatternLines = true
	enc.SparseCorners = true
	enc.LargeGradients = true
	enc.LumaSplit = true
	enc.ChromaSplit = true
	enc.JointSplit = true
	enc.Fast = true
	enc.BTCLeaves = true
	enc.BTCFine = true
	enc.Hybrid = *hybrid
	enc.HybridHalfMask = true
	enc.HybridFlatChroma = true
	enc.HybridCompact = true
	dec.Smooth = true
	b, e := enc.Encode(im, *q, false)
	check(e)
	ref := bytes.Clone(b)
	out, e := dec.Decode(b, false)
	check(e)
	hash := sha256.Sum256(out.Pix)
	var sq float64
	for i := 0; i < len(out.Pix); i += 4 {
		for k := 0; k < 3; k++ {
			d := float64(out.Pix[i+k]) - float64(img.Pix[i+k])
			sq += d * d
		}
	}
	if *prof != "" {
		f, e := os.Create(*prof)
		check(e)
		check(pprof.StartCPUProfile(f))
		defer f.Close()
		defer pprof.StopCPUProfile()
	}
	rows := []map[string]any{}
	for r := 0; r < *n; r++ {
		var m0, m1 runtime.MemStats
		runtime.ReadMemStats(&m0)
		var cpu0, cpu1 syscall.Rusage
		check(syscall.Getrusage(syscall.RUSAGE_SELF, &cpu0))
		t := time.Now()
		b, e = enc.Encode(im, *q, false)
		check(e)
		et := time.Since(t)
		t = time.Now()
		out, e = dec.Decode(b, false)
		check(e)
		dt := time.Since(t)
		check(syscall.Getrusage(syscall.RUSAGE_SELF, &cpu1))
		runtime.ReadMemStats(&m1)
		if !bytes.Equal(b, ref) || sha256.Sum256(out.Pix) != hash {
			panic("nondeterministic")
		}
		rows = append(rows, map[string]any{"encode_ms": float64(et) / 1e6, "decode_ms": float64(dt) / 1e6, "cycle_ms": float64(et+dt) / 1e6, "cpu_ms": cpuMS(cpu1) - cpuMS(cpu0), "alloc_bytes": m1.TotalAlloc - m0.TotalAlloc})
		fmt.Fprintf(os.Stderr, "round %d: %.2f + %.2f ms; %d bytes\n", r+1, float64(et)/1e6, float64(dt)/1e6, len(b))
	}
	check(json.NewEncoder(os.Stdout).Encode(map[string]any{"input": *input, "source_format": format, "source_type": fmt.Sprintf("%T", im), "q": *q, "hybrid": *hybrid, "width": img.Bounds().Dx(), "height": img.Bounds().Dy(), "bytes": len(b), "stream": fmt.Sprintf("%x", sha256.Sum256(b)), "pixels": fmt.Sprintf("%x", hash), "input_pixels": fmt.Sprintf("%x", sha256.Sum256(img.Pix)), "os": runtime.GOOS, "arch": runtime.GOARCH, "psnr": 10 * math.Log10(255*255*float64(len(img.Pix)/4*3)/math.Max(sq, 1e-9)), "rounds": rows, "go": runtime.Version(), "procs": runtime.GOMAXPROCS(0)}))
}
func check(e error) {
	if e != nil {
		panic(e)
	}
}

func cpuMS(r syscall.Rusage) float64 {
	return float64(r.Utime.Sec+r.Stime.Sec)*1000 + float64(r.Utime.Usec+r.Stime.Usec)/1000
}
