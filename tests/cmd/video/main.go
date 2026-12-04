// video: Babe split video over recorded frames (the file given: frames of
// uint16 w, h little endian, then w·h YCbCr 4:4:4 triples), up to 300, at
// the qualities QS (default "20 30 40"), as BabeCam codes it (NoScreen,
// SkipUnchanged: a frame skipped counts 0 bytes and shows the one before):
// bytes a frame, the luma's PSNR and the SHA-256 of all packets and
// reconstructed planes, to compare builds.
// MODE=block: the block mode's video as BabeCam codes it (the ladder, the
// chat mode, the acknowledged palette): bytes, the luma's PSNR of the
// decoder's picture, the hash of the packets and the pictures, and the
// encoding's and the decoding's time a frame (the best of RUNS passes,
// default 5; the RGBA for the PSNR not timed; PREDICT: the ladder q from
// which the values are predicted, babe.BlockVideoPredictFrom). Recorded calls are private:
// never committed.
package main

import (
	"crypto/sha256"
	"encoding/binary"
	"fmt"
	"image"
	"image/color"
	"math"
	"os"
	"runtime"
	"runtime/pprof"
	"strconv"
	"strings"
	"time"

	"github.com/svanichkin/Babe/pkg/babe"
)

func main() {
	data, err := os.ReadFile(os.Args[1])
	if err != nil {
		panic(err)
	}
	var frames []*image.YCbCr
	for len(data) >= 4 && len(frames) < 300 {
		w, h := int(binary.LittleEndian.Uint16(data)), int(binary.LittleEndian.Uint16(data[2:]))
		im := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
		for i := 0; i < w*h; i++ {
			im.Y[i], im.Cb[i], im.Cr[i] = data[4+3*i], data[5+3*i], data[6+3*i]
		}
		frames = append(frames, im)
		data = data[4+w*h*3:]
	}
	if p := os.Getenv("PROF"); p != "" {
		// PROF: a CPU profile of the run into that file.
		f, err := os.Create(p)
		if err != nil {
			panic(err)
		}
		pprof.StartCPUProfile(f)
		defer pprof.StopCPUProfile()
	}
	if p := os.Getenv("MEMPROF"); p != "" {
		// MEMPROF: the allocations of the run (alloc_space) into that file.
		runtime.MemProfileRate = 4096
		defer func() {
			f, err := os.Create(p)
			if err != nil {
				panic(err)
			}
			runtime.GC() // the profile is published at a collection
			pprof.Lookup("allocs").WriteTo(f, 0)
			f.Close()
		}()
	}
	qs := os.Getenv("QS")
	if qs == "" {
		qs = "20 30 40"
	}
	if os.Getenv("MODE") == "block" {
		blockVideo(frames, qs)
		return
	}
	for _, s := range strings.Fields(qs) {
		q, _ := strconv.Atoi(s)
		e := babe.NewEncoder()
		d := babe.NewDecoder()
		e.Mode = babe.ModeSplit
		e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
		e.BTCLeaves, e.BTCFine, e.Fast, e.Blend = true, true, true, true
		// As BabeCam (cmd/babecam newSplitCoders, splitVideo): without
		// NoScreen a camera's frames went to the screen layer, no copies
		// under it (call1 q0 1162 B a frame, not 35).
		e.NoScreen = true
		ve := babe.NewSplitVideoEncoder(e, d)
		ve.SkipUnchanged = true
		hs := sha256.New()
		b, ps := 0, 0.0
		t0 := time.Now()
		for _, f := range frames {
			pk, y, cb, cr, err := ve.Encode(f, q)
			if err != nil {
				panic(err)
			}
			hs.Write(pk)
			hs.Write(y)
			hs.Write(cb)
			hs.Write(cr)
			b += len(pk)
			se := 0.0
			for i := range y {
				x := float64(y[i]) - float64(f.Y[i])
				se += x * x
			}
			ps += 10 * math.Log10(255*255/math.Max(se/float64(len(y)), 1e-9))
		}
		n := float64(len(frames))
		fmt.Printf("q%d %.0f B %.2f dB %x %.2f ms a frame\n", q, float64(b)/n, ps/n, hs.Sum(nil), time.Since(t0).Seconds()*1000/n)
	}
}

// blockVideo is MODE=block.
func blockVideo(frames []*image.YCbCr, qs string) {
	runs := 5
	if v, err := strconv.Atoi(os.Getenv("RUNS")); err == nil && v > 0 {
		runs = v
	}
	if v, err := strconv.Atoi(os.Getenv("STORE")); err == nil {
		babe.BlockVideoStoreBelow = v // the tile store below this ladder q (0: none)
	}
	if os.Getenv("SMOOTH") == "0" {
		babe.BlockVideoSmooth = false // the picture shown as decoded
	}
	if v, err := strconv.Atoi(os.Getenv("PREDICT")); err == nil {
		babe.BlockVideoPredictFrom = v // the values predicted from this ladder q up
	}
	for _, s := range strings.Fields(qs) {
		q, _ := strconv.Atoi(s)
		bestE, bestD := time.Duration(math.MaxInt64), time.Duration(math.MaxInt64)
		var line string
		for r := 0; r < runs; r++ {
			e := babe.NewEncoder()
			e.BlockPalette = true
			e.BlockCtx = os.Getenv("CTX") == "1" // the context-coded streams too (experiment)
			if v, err := strconv.Atoi(os.Getenv("NEAR")); err == nil {
				babe.PalNearBits = v // a cell's mask as a palette entry within this many bits (experiment)
			}
			ve := babe.NewBlockVideoEncoder(e)
			vd := babe.NewBlockVideoDecoder(babe.NewDecoder())
			ve.UseAcknowledgedPalette()
			vd.UseAcknowledgedPalette()
			ve.Chat = true
			hs := sha256.New()
			b, ps := 0, 0.0
			var pc [2]float64 // the Cb and Cr PSNR
			var te, td time.Duration
			for _, f := range frames {
				t0 := time.Now()
				pk, err := ve.EncodeLadder(f, q)
				te += time.Since(t0)
				if err != nil {
					panic(err)
				}
				if pk != nil {
					t0 = time.Now()
					err = vd.Decode(pk)
					td += time.Since(t0)
					if err != nil {
						panic(err)
					}
					if err := ve.AcknowledgePaletteFrame(pk); err != nil {
						panic(err)
					}
				}
				hs.Write(pk)
				b += len(pk)
				pic := vd.Picture()
				hs.Write(pic.Pix)
				se, sb, sr := 0.0, 0.0, 0.0
				for i := range f.Y {
					o := 4 * i
					y, cb, cr := color.RGBToYCbCr(pic.Pix[o], pic.Pix[o+1], pic.Pix[o+2])
					x := float64(y) - float64(f.Y[i])
					se += x * x
					x = float64(cb) - float64(f.Cb[i])
					sb += x * x
					x = float64(cr) - float64(f.Cr[i])
					sr += x * x
				}
				nn := float64(len(f.Y))
				ps += 10 * math.Log10(255*255/math.Max(se/nn, 1e-9))
				pc[0] += 10 * math.Log10(255*255/math.Max(sb/nn, 1e-9))
				pc[1] += 10 * math.Log10(255*255/math.Max(sr/nn, 1e-9))
			}
			bestE, bestD = min(bestE, te), min(bestD, td)
			n := float64(len(frames))
			line = fmt.Sprintf("q%d %.0f B %.2f dB %x Cb %.2f Cr %.2f", q, float64(b)/n, ps/n, hs.Sum(nil), pc[0]/n, pc[1]/n)
		}
		n := float64(len(frames))
		fmt.Printf("%s enc %.3f dec %.3f ms\n", line, float64(bestE.Microseconds())/1000/n, float64(bestD.Microseconds())/1000/n)
	}
}
