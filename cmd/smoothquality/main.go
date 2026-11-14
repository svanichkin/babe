//go:build darwin || linux

// Command smoothquality compares BSM4 split coding and decoded image quality. JPEG/PNG input
// loading and SHA-256 verification are outside the timed codec operations.
package main

import (
	"crypto/sha256"
	"encoding/json"
	"flag"
	"fmt"
	"image"
	"image/draw"
	_ "image/jpeg"
	"image/png"
	"math"
	"os"
	"path/filepath"
	"runtime"
	"syscall"
	"time"

	"github.com/svanichkin/Babe/classic"
)

func main() {
	input := flag.String("input", "4.jpg", "source image")
	q := flag.Int("q", 10, "quality (0–100)")
	n := flag.Int("n", 30, "complete encode/decode cycles per process")
	legacy := flag.Bool("legacy", false, "use the earlier BSM4 split encoder and reconstruction")
	output := flag.String("out", "", "optional output prefix for .babe and decoded .png")
	flag.Parse()
	if err := run(*input, *q, *n, *legacy, *output); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}

func run(input string, q, n int, legacy bool, output string) error {
	if q < 0 || q > 100 || n < 1 {
		return fmt.Errorf("q must be 0–100 and n must be positive")
	}
	f, err := os.Open(input)
	if err != nil {
		return err
	}
	img, _, err := image.Decode(f)
	f.Close()
	if err != nil {
		return err
	}
	enc, dec := classic.NewEncoder(), classic.NewDecoder()
	enc.SparseCorners, enc.LargeGradients, enc.LumaSplit, enc.ChromaSplit = true, true, true, true
	enc.LegacySplit = legacy
	dec.Smooth = true
	var a, b time.Duration
	var data []byte
	var out *image.RGBA
	var before, after syscall.Rusage
	if err := syscall.Getrusage(syscall.RUSAGE_SELF, &before); err != nil {
		return err
	}
	for i := 0; i < n; i++ {
		start := time.Now()
		data, err = enc.Encode(img, q, false)
		a += time.Since(start)
		if err != nil {
			return err
		}
		start = time.Now()
		out, err = dec.Decode(data, false)
		b += time.Since(start)
		if err != nil {
			return err
		}
	}
	if err := syscall.Getrusage(syscall.RUSAGE_SELF, &after); err != nil {
		return err
	}
	cpu := float64(after.Utime.Sec-before.Utime.Sec+after.Stime.Sec-before.Stime.Sec) + float64(after.Utime.Usec-before.Utime.Usec+after.Stime.Usec-before.Stime.Usec)/1e6
	rss := after.Maxrss
	if runtime.GOOS == "linux" {
		rss *= 1024
	}
	source := image.NewRGBA(image.Rect(0, 0, img.Bounds().Dx(), img.Bounds().Dy()))
	draw.Draw(source, source.Bounds(), img, img.Bounds().Min, draw.Src)
	psnr, ssim := quality(source, out)
	inputBytes, err := os.ReadFile(input)
	if err != nil {
		return err
	}
	if output != "" {
		if err := os.MkdirAll(filepath.Dir(output), 0755); err != nil {
			return err
		}
		if err := os.WriteFile(output+".babe", data, 0644); err != nil {
			return err
		}
		f, err := os.Create(output + ".png")
		if err != nil {
			return err
		}
		err = png.Encode(f, out)
		closeErr := f.Close()
		if err != nil {
			return err
		}
		if closeErr != nil {
			return closeErr
		}
	}
	// JSON cannot represent infinity; exact reconstruction reports null PSNR.
	var psnrValue any = psnr
	if math.IsInf(psnr, 1) {
		psnrValue = nil
	}
	return json.NewEncoder(os.Stdout).Encode(map[string]any{
		"q": q, "iterations": n, "legacy": legacy, "input": input,
		"enc_ms": float64(a) / 1e6 / float64(n), "dec_ms": float64(b) / 1e6 / float64(n), "cycle_ms": float64(a+b) / 1e6 / float64(n),
		"psnr": psnrValue, "ssim": ssim, "source_sha256": fmt.Sprintf("%x", sha256.Sum256(inputBytes)), "width": img.Bounds().Dx(), "height": img.Bounds().Dy(),
		"bytes": len(data), "pixels": fmt.Sprintf("%x", sha256.Sum256(out.Pix)), "bitstream": fmt.Sprintf("%x", sha256.Sum256(data)),
		"cpu_ms": cpu * 1000 / float64(n), "rss": rss,
	})
}

// SSIM uses 8x8 luma windows at stride four, population moments, and
// C1=(0.01*255)^2, C2=(0.03*255)^2. PSNR uses all decoded RGB samples.
func quality(a, b *image.RGBA) (float64, float64) {
	var sq float64
	for i := 0; i < len(a.Pix); i += 4 {
		for c := 0; c < 3; c++ {
			d := float64(a.Pix[i+c]) - float64(b.Pix[i+c])
			sq += d * d
		}
	}
	psnr := 10 * math.Log10(255*255/(sq/float64(len(a.Pix)/4*3)))
	luma := func(p []byte, i int) float64 { return .299*float64(p[i]) + .587*float64(p[i+1]) + .114*float64(p[i+2]) }
	var total float64
	n := 0
	for y := 0; y+8 <= a.Bounds().Dy(); y += 4 {
		for x := 0; x+8 <= a.Bounds().Dx(); x += 4 {
			var sa, sb, saa, sbb, sab float64
			for yy := 0; yy < 8; yy++ {
				for xx := 0; xx < 8; xx++ {
					i := (y+yy)*a.Stride + (x+xx)*4
					va, vb := luma(a.Pix, i), luma(b.Pix, i)
					sa += va
					sb += vb
					saa += va * va
					sbb += vb * vb
					sab += va * vb
				}
			}
			ma, mb := sa/64, sb/64
			va, vb, cov := saa/64-ma*ma, sbb/64-mb*mb, sab/64-ma*mb
			total += ((2*ma*mb + 6.5025) * (2*cov + 58.5225)) / ((ma*ma + mb*mb + 6.5025) * (va + vb + 58.5225))
			n++
		}
	}
	if n == 0 {
		if sq == 0 {
			return psnr, 1
		}
		return psnr, 0
	}
	return psnr, total / float64(n)
}
