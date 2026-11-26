// Command brushvideo (tests/cmd): internal/brushpaint's Video over a recording, as the
// anchors' counter counts (300 frames, the means past the first frame).
// Env: FRAMES, MAXB (bytes a frame), LMIN (the least price of a byte), WORK
// (work a frame, 0 none), MOTION=1, WASH=1, PROBES=1 (12 a place), CROPS=dir
// (source | shown at frames 60, 150, 240), TIME=1 (a frame's time: the
// median and the slowest past the first, warm in one process). Usage: brushvideo file.frames
package main

import (
	"encoding/binary"
	"fmt"
	"image"
	"image/color"
	"image/png"
	"os"
	"path/filepath"
	"runtime/pprof"
	"sort"
	"strconv"
	"strings"
	"time"

	"github.com/svanichkin/Babe/internal/brushpaint"
)

func env(k string, d float64) float64 {
	if v, err := strconv.ParseFloat(os.Getenv(k), 64); err == nil {
		return v
	}
	return d
}

func main() {
	fh, err := os.Open(os.Args[1])
	if err != nil {
		panic(err)
	}
	defer fh.Close()
	var hdr [4]byte
	fh.ReadAt(hdr[:], 0)
	w, h := int(binary.LittleEndian.Uint16(hdr[:])), int(binary.LittleEndian.Uint16(hdr[2:]))
	v := brushpaint.Video{
		MaxB:      int(env("MAXB", 1000)),
		LambdaMin: env("LMIN", 0.5),
		Work:      int64(env("WORK", 0)),
		Motion:    os.Getenv("MOTION") == "1",
		Wash:      os.Getenv("WASH") == "1",
		Probes:    int(env("PROBES", 0)),
		Gate:      env("GATE", 0),
		Sub:       os.Getenv("SUB") == "1",
		SmallTurn: os.Getenv("SMALLTURN") == "1",
		Sparse:    os.Getenv("SPARSE") == "1",
	}
	nf := int(env("FRAMES", 300))
	if pf := os.Getenv("CPUPROF"); pf != "" {
		o, _ := os.Create(pf)
		pprof.StartCPUProfile(o)
		defer pprof.StopCPUProfile()
	}
	buf := make([]byte, 3*w*h)
	var sum brushpaint.VStats
	var psnr, lam float64
	var first brushpaint.VStats
	n := 0
	var maxWork int64
	var times []time.Duration
	for f := 0; f < nf; f++ {
		if _, err := fh.ReadAt(buf, int64(f*(4+3*w*h)+4)); err != nil {
			break
		}
		var src [3][]byte
		for k := range src {
			src[k] = make([]byte, w*h)
			for j := range src[k] {
				src[k][j] = buf[3*j+k]
			}
		}
		t0 := time.Now()
		shown, st := v.Frame(src, w, h)
		if f > 0 {
			times = append(times, time.Since(t0))
		}
		if f == 0 {
			first = st
		} else {
			n++
			sum.Bytes += st.Bytes
			sum.Stamps += st.Stamps
			sum.MotionBytes += st.MotionBytes
			sum.Moved += st.Moved
			sum.Work += st.Work
			for l := range st.LevelWork {
				sum.LevelWork[l] += st.LevelWork[l]
			}
			for k := range st.ByKind {
				sum.ByKind[k] += st.ByKind[k]
			}
			psnr += st.PSNR
			lam += st.Lambda
			maxWork = max(maxWork, st.Work)
		}
		if dir := os.Getenv("CROPS"); dir != "" && (f == 60 || f == 150 || f == 240) {
			im := image.NewRGBA(image.Rect(0, 0, 2*w, h))
			for y := 0; y < h; y++ {
				for x := 0; x < w; x++ {
					i := y*w + x
					r, g, b := color.YCbCrToRGB(src[0][i], src[1][i], src[2][i])
					im.SetRGBA(x, y, color.RGBA{r, g, b, 255})
					r, g, b = color.YCbCrToRGB(shown[0][i], shown[1][i], shown[2][i])
					im.SetRGBA(w+x, y, color.RGBA{r, g, b, 255})
				}
			}
			base := filepath.Base(os.Args[1])
			name := strings.TrimSuffix(base, filepath.Ext(base))
			out, _ := os.Create(filepath.Join(dir, fmt.Sprintf("%s_brushvideo_f%03d.png", name, f)))
			png.Encode(out, im)
			out.Close()
		}
	}
	fn := float64(n)
	fmt.Printf("first frame %d B (wash %d) %d stamps %.2f dB work %d\n", first.Bytes, first.WashBytes, first.Stamps, first.PSNR, first.Work)
	fmt.Printf("then a frame: %.0f B (motion %.1f, nodes moved %.1f), stamps %.1f (round %.1f oval %.1f line %.1f edge %.1f), Y PSNR %.2f dB, work %.0f (max %d), price %.1f\n",
		float64(sum.Bytes)/fn, float64(sum.MotionBytes)/fn, float64(sum.Moved)/fn, float64(sum.Stamps)/fn,
		float64(sum.ByKind[0])/fn, float64(sum.ByKind[1])/fn, float64(sum.ByKind[2])/fn, float64(sum.ByKind[3])/fn,
		psnr/fn, float64(sum.Work)/fn, maxWork, lam/fn)
	fmt.Printf("mask samples a frame by size (r 16 11 8 5.5 4 2.8 2 1.4 1), thousands:")
	for _, x := range sum.LevelWork {
		fmt.Printf(" %.0f", float64(x)/fn/1000)
	}
	fmt.Println()
	if os.Getenv("TIME") == "1" && len(times) > 0 {
		sort.Slice(times, func(i, j int) bool { return times[i] < times[j] })
		fmt.Printf("a frame's time: median %.1f ms, 90%% %.1f ms, the slowest %.1f ms\n",
			float64(times[len(times)/2].Microseconds())/1000, float64(times[len(times)*9/10].Microseconds())/1000, float64(times[len(times)-1].Microseconds())/1000)
	}
}
