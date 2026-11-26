// anchorhash: internal/anchorhash on a recording: bytes a frame
// as sent (no compression), what the anchors did, the luma PSNR (by 50
// frames too). Usage: anchorhash file.frames. Env: FRAMES (300), CROPS=dir
// (frames 60, 150, 240, the source left; private: never committed).
package main

import (
	"encoding/binary"
	"fmt"
	"image"
	"image/color"
	"image/png"
	"math"
	"os"
	"path/filepath"
	"strconv"

	"github.com/svanichkin/Babe/internal/anchorhash"
)

func main() {
	data, err := os.ReadFile(os.Args[1])
	if err != nil {
		panic(err)
	}
	maxF := 300
	if v, err := strconv.Atoi(os.Getenv("FRAMES")); err == nil {
		maxF = v
	}
	var c anchorhash.Coder
	c.StayRadius, _ = strconv.Atoi(os.Getenv("STAY"))
	c.Phases = os.Getenv("PHASES") == "1"
	c.RecallRadius, _ = strconv.Atoi(os.Getenv("RECALL"))
	c.Quiet, _ = strconv.Atoi(os.Getenv("QUIET"))
	c.HardDraw = os.Getenv("HARD") == "1"
	c.NoNearby = os.Getenv("NONEARBY") == "1"
	c.EyeGuard, _ = strconv.Atoi(os.Getenv("EYEGUARD"))
	c.Mesh = os.Getenv("MESH") == "1"
	c.Layers = os.Getenv("LAYERS") == "1"
	c.StoreVariants, _ = strconv.Atoi(os.Getenv("VARIANTS"))
	c.StoreGate, _ = strconv.Atoi(os.Getenv("STOREGATE"))
	c.Persist, _ = strconv.Atoi(os.Getenv("PERSIST"))
	c.Palette, _ = strconv.Atoi(os.Getenv("PALETTE"))
	c.Denoise = os.Getenv("DENOISE") == "1"
	c.Correct, _ = strconv.Atoi(os.Getenv("CORRECT"))
	c.PackEvents = os.Getenv("PACK") == "1"
	c.Brush = os.Getenv("BRUSH") == "1"
	c.Strokes, _ = strconv.Atoi(os.Getenv("STROKES"))
	c.LayerHide = os.Getenv("LAYERHIDE") == "1"
	if v, err := strconv.Atoi(os.Getenv("RADIUS")); err == nil {
		anchorhash.Radius = v
	}
	if v, err := strconv.Atoi(os.Getenv("OFFMIN")); err == nil {
		anchorhash.OffsetMin = v
	}
	frameNo := 0
	if os.Getenv("NEWLOG") == "1" {
		c.NewLog = func(x, y, bits, vis int, mean float64, nearMean float64, nearBits int) {
			fmt.Printf("new f%d (%d,%d) bits %d vis %d mean %.1f near %.1f nearbits %d\n", frameNo, x, y, bits, vis, mean, nearMean, nearBits)
		}
	}
	var sum anchorhash.Stats
	var psnr float64
	var window []float64
	var key, n int
	var cleanPSNR float64
	var cleanN, events int
	var layersSum float64
	for f := 0; len(data) >= 4 && f < maxF; f++ {
		w, h := int(binary.LittleEndian.Uint16(data)), int(binary.LittleEndian.Uint16(data[2:]))
		var src [3][]byte
		for k := range src {
			src[k] = make([]byte, w*h)
		}
		for i := 0; i < w*h; i++ {
			src[0][i], src[1][i], src[2][i] = data[4+3*i], data[5+3*i], data[6+3*i]
		}
		data = data[4+w*h*3:]
		frameNo = f
		keysBefore := anchorhash.KeysComputed
		shown := c.Encode(src, w, h)
		if cl := c.Cleaned(); cl[0] != nil && f > 0 {
			se := 0.0
			for i := range src[0] {
				d := float64(src[0][i]) - float64(cl[0][i])
				se += d * d
			}
			cleanPSNR += 10 * math.Log10(255*255/math.Max(se/float64(w*h), 1e-9))
			cleanN++
		}
		events += len(c.Events)
		s := c.Stats
		if os.Getenv("GROWTH") == "1" && f > 0 && f%150 == 0 {
			looks, stored := c.Sizes()
			fmt.Printf("growth f%d: anchors %d, their looks %d, the shared cache %d, hashes this frame %d, %d B\n", f, s.Anchors, looks, stored, anchorhash.KeysComputed-keysBefore, s.Bytes)
		}
		if os.Getenv("PERFRAME") == "1" && f > 0 {
			fmt.Printf("f%d: %d B, moved %d, new %d (new anchors %d, gone %d), anchors %d, groups %d (make-up %d B) | places and flags %d, steps %d, hashes %d, offsets %d (%d), cache %d, cuts %d, new looks %d\n", f, s.Bytes, s.Moved, s.New, s.Spawned, s.Dropped, s.Anchors, s.Groups, s.GroupBytes,
				s.IDBytes, s.MoveBytes, s.HashBytes, s.OffsetBytes, s.Offset, s.GlobalBytes, s.PhaseBytes, s.NewBytes)
			fmt.Printf("   offsets: held look %d (its Y moved %.1f on average), on a switch %d, from the cache %d\n", s.OffSame, float64(s.OffDrift)/float64(max(1, s.OffSame)), s.OffSwitch, s.OffRecall)
		}
		if f == 0 {
			key = s.Bytes
		} else {
			n++
			sum.Moved += s.Moved
			sum.Same += s.Same
			sum.Hashed += s.Hashed
			sum.New += s.New
			sum.Bytes += s.Bytes
			sum.IDBytes += s.IDBytes
			sum.MoveBytes += s.MoveBytes
			sum.HashBytes += s.HashBytes
			sum.NewBytes += s.NewBytes
			sum.SameOff += s.SameOff
			sum.Dropped += s.Dropped
			sum.Spawned += s.Spawned
			sum.SpawnHashed += s.SpawnHashed
			sum.NewColour += s.NewColour
			sum.NewBits += s.NewBits
			sum.NewNeighbour += s.NewNeighbour
			sum.NewFar += s.NewFar
			sum.NewStill += s.NewStill
			sum.NewStillTiny += s.NewStillTiny
			sum.NewStillFlatEdge += s.NewStillFlatEdge
			sum.Offset += s.Offset
			sum.Phase += s.Phase
			sum.Global += s.Global
			sum.Near += s.Near
			sum.Pal += s.Pal
			sum.Corr += s.Corr
			sum.CorrBytes += s.CorrBytes
			sum.Strk += s.Strk
			sum.StrkStrokes += s.StrkStrokes
			sum.PalBytes += s.PalBytes
			layersSum += s.Layers
			sum.Groups += s.Groups
			sum.Grouped += s.Grouped
			sum.Units += s.Units
			sum.GroupBytes += s.GroupBytes
			sum.GlobalBytes += s.GlobalBytes
			sum.Shared += s.Shared
			sum.OffsetBytes += s.OffsetBytes
			sum.SharedBytes += s.SharedBytes
			if f%50 == 0 {
				fmt.Printf("   f%d: pixels under no anchor %d (%.1f%%)\n", f, s.Uncovered, 100*float64(s.Uncovered)/float64(w*h))
			}
			sum.Anchors = s.Anchors
		}
		se := 0.0
		for i := range src[0] {
			d := float64(src[0][i]) - float64(shown[0][i])
			se += d * d
		}
		p := 10 * math.Log10(255*255/math.Max(se/float64(w*h), 1e-9))
		if f > 0 {
			psnr += p
			if (f-1)%50 == 0 {
				window = append(window, 0)
			}
			window[len(window)-1] += p / 50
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
			out, _ := os.Create(filepath.Join(dir, fmt.Sprintf("%s_anchorhash_f%03d.png", base[:len(base)-len(filepath.Ext(base))], f)))
			png.Encode(out, im)
			out.Close()
		}
	}
	fn := float64(n)
	a := float64(sum.Anchors)
	fmt.Printf("anchors %d; the first frame %d B; then a frame: %.0f B as sent (ids and flags %.0f, steps %.0f, hashes %.0f, new looks %.0f)\n",
		sum.Anchors, key, float64(sum.Bytes)/fn, float64(sum.IDBytes)/fn, float64(sum.MoveBytes)/fn, float64(sum.HashBytes)/fn, float64(sum.NewBytes)/fn)
	fmt.Printf("   an anchor a frame: moved %.1f%% · the same look %.1f%% · an earlier look by its hash %.1f%% · a new look %.1f%% (%.1f a frame)\n",
		100*float64(sum.Moved)/fn/a, 100*float64(sum.Same)/fn/a, 100*float64(sum.Hashed)/fn/a, 100*float64(sum.New)/fn/a, float64(sum.New)/fn)
	fmt.Printf("   anchors gone onto older ones %.1f a frame; new on uncovered cells %.1f a frame (by a hash near %.1f)\n", float64(sum.Dropped)/fn, float64(sum.Spawned)/fn, float64(sum.SpawnHashed)/fn)
	fmt.Printf("   groups %.0f a frame holding %.0f anchors; units (groups and lone anchors) %.0f; the groups' make-up %.0f B a frame\n",
		float64(sum.Groups)/fn, float64(sum.Grouped)/fn, float64(sum.Units)/fn, float64(sum.GroupBytes)/fn)
	fmt.Printf("   a look a pixel off in its surround %.1f a frame; from the picture before a few pixels off %.1f; from the shared cache %.1f a frame (%.0f B)\n", float64(sum.Phase)/fn, float64(sum.Near)/fn, float64(sum.Global)/fn, float64(sum.GlobalBytes)/fn)
	fmt.Printf("   a look by the hash and a colour offset %.1f a frame (%.0f B), a neighbour's look %.1f a frame (%.0f B)\n",
		float64(sum.Offset)/fn, float64(sum.OffsetBytes)/fn, float64(sum.Shared)/fn, float64(sum.SharedBytes)/fn)
	fmt.Printf("   an old anchor's look not in its list, a frame: the colour a step off %.1f, a look of its own 1-2 bits past the radius %.1f, a neighbour has it %.1f, none %.1f\n",
		float64(sum.NewColour)/fn, float64(sum.NewBits)/fn, float64(sum.NewNeighbour)/fn, float64(sum.NewFar)/fn)
	fmt.Printf("   new looks of anchors that did not move %.1f a frame: the block within a mean of 4 of the look %.1f (one side flat for the hash, the other not: %.1f)\n",
		float64(sum.NewStill)/fn, float64(sum.NewStillTiny)/fn, float64(sum.NewStillFlatEdge)/fn)
	fmt.Printf("   the same look by the hash but its mean error beyond 12: %.1f%% of those\n", 100*float64(sum.SameOff)/float64(max(1, sum.Same)))
	fmt.Printf("   anchors over a covered pixel %.2f on average\n", layersSum/fn)
	fmt.Printf("   events a frame %.1f", float64(events)/fn)
	if cleanN > 0 {
		fmt.Printf("; the cleaned frame against the source: Y PSNR %.2f dB", cleanPSNR/float64(cleanN))
	}
	fmt.Println()
	fmt.Printf("   looks from the place's palette %.1f a frame (%.0f B); new looks as a base and a correction %.1f a frame (%.0f B)\n", float64(sum.Pal)/fn, float64(sum.PalBytes)/fn, float64(sum.Corr)/fn, float64(sum.CorrBytes)/fn)
	fmt.Printf("   new looks the strokes missed, by the worst 2 x 2 part reached (steps of 16): %v\n", anchorhash.StrokeMiss)
	fmt.Printf("   of those with brush strokes %.1f a frame, strokes %.1f a frame\n", float64(sum.Strk)/fn, float64(sum.StrkStrokes)/fn)
	fmt.Printf("   Y PSNR %.2f dB; by 50 frames:", psnr/fn)
	for _, v := range window {
		fmt.Printf(" %.1f", v)
	}
	fmt.Println()
}
