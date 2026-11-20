package main

import (
	"bufio"
	"fmt"
	"image"
	"io"
	"math"
	"os"
	"strconv"
	"time"

	"github.com/svanichkin/Babe/classic"
)

// bbench in.ppm quality runs [classic|plain|say]: Babe -smooth (or, with
// classic, the default mode without -smooth on its ladder; plain, the
// classic mode at its own quality; say, Say's cells, from the coarsest at
// q0 to the picture's 4x8 blocks at q100) encode and decode in memory,
// best of runs, plus RGB PSNR and luma SSIM of the decoded image.
// DECODED_OUT=path also writes the decoded image as PPM.
func main() {
	f, err := os.Open(os.Args[1])
	if err != nil {
		panic(err)
	}
	r := bufio.NewReader(f)
	var w, h, mx int
	fmt.Fscanf(r, "P6\n%d %d\n%d\n", &w, &h, &mx)
	rgb := make([]byte, w*h*3)
	if _, err := io.ReadFull(r, rgb); err != nil {
		panic(err)
	}
	f.Close()
	src := image.NewRGBA(image.Rect(0, 0, w, h))
	for i := 0; i < w*h; i++ {
		copy(src.Pix[i*4:i*4+3], rgb[i*3:i*3+3])
		src.Pix[i*4+3] = 255
	}
	q, _ := strconv.Atoi(os.Args[2])
	runs, _ := strconv.Atoi(os.Args[3])
	mode := "smooth"
	if len(os.Args) >= 5 {
		mode = os.Args[4]
	}
	smooth := mode == "smooth"
	name := map[string]string{"smooth": "babe", "classic": "babe-classic", "plain": "babe-plain", "say": "babe-say"}[mode]
	bestE, bestD := time.Hour, time.Hour
	var data []byte
	var psnr, ss float64
	for run := 0; run < runs; run++ {
		e := classic.NewEncoder()
		// As the command line: the classic mode's quality through its
		// ladder (without it q99's file came out at q95).
		e.ClassicLadder = mode == "classic" || mode == "smooth"
		if mode == "say" {
			// Say's cells at the ladder's scale for q (its 43 steps over 0-100).
			s, _ := classic.Ladder(q*42/100, w, h)
			e.ClassicSay = s
		}
		if smooth {
			// As the command line's -smooth.
			e.SparseCorners, e.LargeGradients, e.CornerMinSize = true, true, 5
			e.GlyphDownscaleAuto, e.PatternLines = true, true
			e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
			// As the command line's -smooth: no 1:2:1 splits, textured leaves,
			// the screen's text cells found by the text network, the means
			// blended along the quality scale.
			e.Fast, e.BTCLeaves, e.BTCFine = true, true, true
			e.TextNN, e.Blend = true, true
		}
		t0 := time.Now()
		eq := q
		if mode == "say" {
			eq = min(q, 99) // q100 is the classic mode's lossless
		}
		data, err = e.Encode(src, eq, false)
		bestE = min(bestE, time.Since(t0))
		if err != nil {
			panic(err)
		}
		d := classic.NewDecoder()
		d.Smooth = smooth
		t0 = time.Now()
		img, err := d.Decode(data, false)
		bestD = min(bestD, time.Since(t0))
		if err != nil {
			panic(err)
		}
		if run == 0 {
			if out := os.Getenv("DECODED_OUT"); out != "" {
				writePPM(out, img.Pix, w, h)
			}
			var sq float64
			for i := 0; i < w*h; i++ {
				for c := 0; c < 3; c++ {
					x := float64(rgb[i*3+c]) - float64(img.Pix[i*4+c])
					sq += x * x
				}
			}
			psnr = 10 * math.Log10(255*255*float64(w*h*3)/sq)
			ss = ssim(rgb, img.Pix, w, h)
		}
	}
	fmt.Printf("%s q%d size %d encode %.6f s decode %.6f s psnr %.2f dB ssim %.5f\n", name, q, len(data), bestE.Seconds(), bestD.Seconds(), psnr, ss)
}

// writePPM writes the RGBA pixels pix as a binary PPM.
func writePPM(path string, pix []byte, w, h int) {
	f, err := os.Create(path)
	if err != nil {
		panic(err)
	}
	bw := bufio.NewWriter(f)
	fmt.Fprintf(bw, "P6\n%d %d\n255\n", w, h)
	for i := 0; i < w*h; i++ {
		bw.Write(pix[i*4 : i*4+3])
	}
	bw.Flush()
	f.Close()
}

// ssim is the mean SSIM of luma over 8x8 windows at a 4 pixel step, as the
// BABE experiments measure it; a is RGB, b RGBA.
func ssim(a, b []byte, w, h int) float64 {
	const c1, c2 = 6.5025, 58.5225
	var total float64
	n := 0
	for y := 0; y+8 <= h; y += 4 {
		for x := 0; x+8 <= w; x += 4 {
			var s1, s2, s11, s22, s12 float64
			for yy := 0; yy < 8; yy++ {
				for xx := 0; xx < 8; xx++ {
					i := (y+yy)*w + x + xx
					va := 0.299*float64(a[i*3]) + 0.587*float64(a[i*3+1]) + 0.114*float64(a[i*3+2])
					vb := 0.299*float64(b[i*4]) + 0.587*float64(b[i*4+1]) + 0.114*float64(b[i*4+2])
					s1, s2, s11, s22, s12 = s1+va, s2+vb, s11+va*va, s22+vb*vb, s12+va*vb
				}
			}
			m1, m2 := s1/64, s2/64
			v1, v2, cov := s11/64-m1*m1, s22/64-m2*m2, s12/64-m1*m2
			total += ((2*m1*m2 + c1) * (2*cov + c2)) / ((m1*m1 + m2*m2 + c1) * (v1 + v2 + c2))
			n++
		}
	}
	return total / float64(n)
}
