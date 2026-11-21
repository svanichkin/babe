// video: Babe smooth video over recorded frames (the file given: frames of
// uint16 w, h little endian, then w·h YCbCr 4:4:4 triples), up to 300, at
// the qualities QS (default "20 30 40"): bytes a frame, the luma's PSNR and
// the SHA-256 of all packets and reconstructed planes, to compare builds.
// Recorded calls are private: never committed.
package main

import (
	"crypto/sha256"
	"encoding/binary"
	"fmt"
	"image"
	"math"
	"os"
	"strconv"
	"strings"

	"github.com/svanichkin/Babe/classic"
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
	qs := os.Getenv("QS")
	if qs == "" {
		qs = "20 30 40"
	}
	for _, s := range strings.Fields(qs) {
		q, _ := strconv.Atoi(s)
		e := classic.NewEncoder()
		d := classic.NewDecoder()
		e.SparseCorners, e.LargeGradients, e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true, true, true
		e.CornerMinSize = 5
		e.GlyphDownscaleAuto, e.PatternLines = true, true
		e.BTCLeaves, e.BTCFine, e.Fast, e.Blend = true, true, true, true
		d.Smooth = true
		ve := classic.NewVideoEncoder(e, d)
		hs := sha256.New()
		b, ps := 0, 0.0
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
		fmt.Printf("q%d %.0f B %.2f dB %x\n", q, float64(b)/n, ps/n, hs.Sum(nil))
	}
}
