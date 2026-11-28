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
	"math"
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
		MaxB:        int(env("MAXB", 1000)),
		LambdaMin:   env("LMIN", 0.5),
		Work:        int64(env("WORK", 0)),
		Motion:      os.Getenv("MOTION") == "1",
		Wash:        os.Getenv("WASH") == "1",
		Probes:      int(env("PROBES", 0)),
		Gate:        env("GATE", 0),
		Sub:         os.Getenv("SUB") == "1",
		SmallTurn:   os.Getenv("SMALLTURN") == "1",
		Sparse:      os.Getenv("SPARSE") == "1",
		Prio:        int(env("PRIO", 0)),
		Hex:         os.Getenv("HEX") == "1",
		Coded:       os.Getenv("CODED") == "1",
		MotionCoded: os.Getenv("MOTIONCODED") == "1",
		PlaceCells:  os.Getenv("PLACECELLS") == "1",
		RDChoice:    os.Getenv("RD") == "1",
		Refine:      os.Getenv("REFINE") == "1",
		DownWash:    int(env("DOWNWASH", 0)),
		HexWash:     env("HEXWASH", 0),
		HexSmooth:   os.Getenv("HEXSMOOTH") == "1",
		Debug:       os.Getenv("DBG") == "1",
		RefineEvery: int(env("REFINEEVERY", 8)),
		RefineMax:   env("REFINEMAX", 16),
	}
	nf := int(env("FRAMES", 300))
	brushpaint.BrushStep, brushpaint.BilinearMove = int(env("STEP", 32)), os.Getenv("BILINEAR") == "1"
	brushpaint.RefineDone = env("REFINEDONE", 9)
	brushpaint.RefineStop = int(env("REFINESTOP", 40))
	if pf := os.Getenv("CPUPROF"); pf != "" {
		o, _ := os.Create(pf)
		pprof.StartCPUProfile(o)
		defer pprof.StopCPUProfile()
	}
	if os.Getenv("BLUE") == "1" {
		blue(fh, w, h, nf)
		return
	}
	if os.Getenv("MESH") == "1" {
		mesh(fh, w, h, nf)
		return
	}
	buf := make([]byte, 3*w*h)
	var sum brushpaint.VStats
	var psnr, lam float64
	var first brushpaint.VStats
	n := 0
	var maxWork int64
	var times []time.Duration
	var laid [][]brushpaint.Stamp
	var repPrev []brushpaint.Stamp
	repN, repSame, repAll := 0, 0, 0
	defer func() {
		if os.Getenv("REPEAT") == "1" {
			fmt.Printf("stamps again where one of the same size and kind was the frame before: %.1f%% (of them the same colour within a level: %.1f%%) of %d\n",
				100*float64(repN)/float64(max(1, repAll)), 100*float64(repSame)/float64(max(1, repAll)), repAll)
		}
	}()
	rate, bucket := env("RATE", 0), 0.0
	base, priceK := v.LambdaMin, 1.0
	var dA, dK0, dAg, dK10, dMov, dLaid int
	var dR [4]int
	defer func() {
		if os.Getenv("DBG") == "1" {
			fmt.Printf("dbg: stamps %d; their area still theirs at the frame's end %.0f%%, 10 frames later %.0f%%; on moving blocks %.0f%%; gain over price <1.5 / 1.5-3 / 3-10 / more: %.0f%% %.0f%% %.0f%% %.0f%%\n",
				dLaid, 100*float64(dK0)/float64(max(1, dA)), 100*float64(dK10)/float64(max(1, dAg)), 100*float64(dMov)/float64(max(1, dLaid)),
				100*float64(dR[0])/float64(max(1, dLaid)), 100*float64(dR[1])/float64(max(1, dLaid)), 100*float64(dR[2])/float64(max(1, dLaid)), 100*float64(dR[3])/float64(max(1, dLaid)))
		}
	}()
	for f := 0; f < nf; f++ {
		fr := f
		if fz := int(env("FREEZE", -1)); fz >= 0 {
			fr = fz // the same frame again and again: a still picture
		}
		if _, err := fh.ReadAt(buf, int64(fr*(4+3*w*h)+4)); err != nil {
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
		// RATE (bytes a second, 30 frames a second): a bucket of at most a
		// second's bytes, a frame may spend what it holds
		if rate > 0 {
			bucket = math.Min(bucket+rate/30, rate)
			v.MaxB = max(0, int(bucket))
			v.MotionMinB = 16
			if os.Getenv("PRICEK") == "1" {
				v.LambdaMin = base * priceK
			}
		}
		shown, st := v.Frame(src, w, h)
		if f > 0 {
			dA += st.DbgArea
			dK0 += st.DbgKeep0
			dAg += st.DbgAged
			dK10 += st.DbgKeep10
			dMov += st.DbgMoving
			dLaid += st.Stamps
			for i := range dR {
				dR[i] += st.DbgRatio[i]
			}
		}
		if rate > 0 {
			bucket -= float64(st.Bytes - st.WashBytes)
			if os.Getenv("PRICEK") == "1" {
				switch {
				case bucket > 0.8*rate:
					priceK = max(1.0/1024, priceK*0.7)
				case bucket < 0.3*rate:
					priceK = min(1, priceK*1.5)
				}
			}
			if f%30 == 0 && os.Getenv("TRACE") == "1" {
				fmt.Printf("frame %d: %d B, stamps %d, %.2f dB, bucket %.0f, price x%.4f (%.1f), work %d\n", f, st.Bytes, st.Stamps, st.PSNR, bucket, priceK, v.LambdaMin, st.Work)
			}
		}
		if os.Getenv("REPEAT") == "1" && f > 0 {
			// a stamp near one of the frame before's of the same size (within
			// a cell) and the same kind: one that paints the same again
			for _, s := range st.Laid {
				g := max(1, int([]float64{16, 11, 8, 5.5, 4, 2.8, 2, 1.4, 1}[s.Size]))
				for _, p := range repPrev {
					if p.Size == s.Size && p.Kind == s.Kind && abs(p.X-s.X) <= g && abs(p.Y-s.Y) <= g {
						repN++
						dc := abs(p.Col[0]-s.Col[0]) + abs(p.Col[1]-s.Col[1]) + abs(p.Col[2]-s.Col[2])
						if dc <= 1 {
							repSame++
						}
						break
					}
				}
				repAll++
			}
		}
		repPrev = st.Laid
		if f > 0 {
			times = append(times, time.Since(t0))
		}
		if f > 0 {
			laid = append(laid, st.Laid)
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
	if fb, off := v.StampFields(); os.Getenv("FIELDS") == "1" {
		tot := 0.0
		for _, x := range fb {
			tot += x
		}
		fmt.Printf("coded stamps' bits by field: kind %.1f%%, size %.1f%%, turn %.1f%%, hard+half %.1f%%, place %.1f%%, colour %.1f%%; off the grid %d\n",
			100*fb[0]/tot, 100*fb[1]/tot, 100*fb[2]/tot, 100*fb[3]/tot, 100*fb[4]/tot, 100*fb[5]/tot, off)
	}
	fmt.Printf("first frame %d B (wash %d B, %.2f dB alone) %d stamps %.2f dB work %d\n", first.Bytes, first.WashBytes, first.WashPSNR, first.Stamps, first.PSNR, first.Work)
	fmt.Printf("then a frame: %.0f B (motion %.1f, nodes moved %.1f), stamps %.1f (round %.1f oval %.1f line %.1f edge %.1f hex %.1f), Y PSNR %.2f dB, work %.0f (max %d), price %.1f\n",
		float64(sum.Bytes)/fn, float64(sum.MotionBytes)/fn, float64(sum.Moved)/fn, float64(sum.Stamps)/fn,
		float64(sum.ByKind[0])/fn, float64(sum.ByKind[1])/fn, float64(sum.ByKind[2])/fn, float64(sum.ByKind[3])/fn, float64(sum.ByKind[4])/fn,
		psnr/fn, float64(sum.Work)/fn, maxWork, lam/fn)
	fmt.Printf("mask samples a frame by size (r 16 11 8 5.5 4 2.8 2 1.4 1), thousands:")
	for _, x := range sum.LevelWork {
		fmt.Printf(" %.0f", float64(x)/fn/1000)
	}
	fmt.Println()
	if os.Getenv("TRAFFIC") == "1" {
		traffic(laid, w, h, fn, sum)
	}
	if os.Getenv("TIME") == "1" && len(times) > 0 {
		sort.Slice(times, func(i, j int) bool { return times[i] < times[j] })
		fmt.Printf("a frame's time: median %.1f ms, 90%% %.1f ms, the slowest %.1f ms\n",
			float64(times[len(times)/2].Microseconds())/1000, float64(times[len(times)*9/10].Microseconds())/1000, float64(times[len(times)-1].Microseconds())/1000)
	}
}

// traffic: what a frame sends, and what each stamp's field carries (order-0
// entropy over the whole run; the places as gaps in raster order).
func traffic(laid [][]brushpaint.Stamp, w, h int, fn float64, sum brushpaint.VStats) {
	n := 0
	for _, fr := range laid {
		n += len(fr)
	}
	if n == 0 {
		return
	}
	ent := func(get func(s brushpaint.Stamp) (int, bool)) (float64, int) {
		c := map[int]int{}
		t := 0
		for _, fr := range laid {
			for _, s := range fr {
				if v, ok := get(s); ok {
					c[v]++
					t++
				}
			}
		}
		var e float64
		for _, k := range c {
			p := float64(k) / float64(t)
			e -= p * math.Log2(p)
		}
		return e, t
	}
	fmt.Printf("a frame sends %.0f B: stamps %.0f B (%.1f stamps x 6 B), motion %.1f B (flag 1, a bit a node, a byte a moved node: %.1f moved)\n",
		float64(sum.Bytes)/fn, 6*float64(n)/fn, float64(n)/fn, float64(sum.MotionBytes)/fn, float64(sum.Moved)/fn)
	total := 0.0
	row := func(name string, bits int, get func(s brushpaint.Stamp) (int, bool)) {
		e, t := ent(get)
		share := float64(t) / float64(n)
		total += e * share
		fmt.Printf("  %-34s sent %2d bits, carries %5.2f bits (on %3.0f%% of stamps)\n", name, bits, e, 100*share)
	}
	row("kind", 2, func(s brushpaint.Stamp) (int, bool) { return s.Kind, true })
	row("size", 4, func(s brushpaint.Stamp) (int, bool) { return s.Size, true })
	row("turn (not round)", 6, func(s brushpaint.Stamp) (int, bool) { return s.Turn, s.Kind != 0 })
	row("hard", 1, func(s brushpaint.Stamp) (int, bool) { return s.Hard, true })
	row("half", 1, func(s brushpaint.Stamp) (int, bool) { return s.Half, true })
	row("colour Y", 6, func(s brushpaint.Stamp) (int, bool) { return s.Col[0], true })
	row("colour Cb", 5, func(s brushpaint.Stamp) (int, bool) { return s.Col[1], true })
	row("colour Cr", 5, func(s brushpaint.Stamp) (int, bool) { return s.Col[2], true })
	row("place x", 9, func(s brushpaint.Stamp) (int, bool) { return s.X, true })
	row("place y", 9, func(s brushpaint.Stamp) (int, bool) { return s.Y, true })
	px, py := total, 0.0
	_ = px
	// places as raster-order gaps (log2 bucket + its bits)
	var gapBits float64
	for _, fr := range laid {
		idx := make([]int, len(fr))
		for i, s := range fr {
			idx[i] = s.Y*w + s.X
		}
		sort.Ints(idx)
		prev := -1
		for _, v := range idx {
			g := v - prev
			prev = v
			if g < 1 {
				g = 1
			}
			gapBits += math.Floor(math.Log2(float64(g)))
		}
	}
	// the gap's bucket's entropy
	bc := map[int]int{}
	for _, fr := range laid {
		idx := make([]int, len(fr))
		for i, s := range fr {
			idx[i] = s.Y*w + s.X
		}
		sort.Ints(idx)
		prev := -1
		for _, v := range idx {
			g := max(1, v-prev)
			prev = v
			bc[int(math.Floor(math.Log2(float64(g))))]++
		}
	}
	var be float64
	for _, k := range bc {
		p := float64(k) / float64(n)
		be -= p * math.Log2(p)
	}
	px, _ = ent(func(s brushpaint.Stamp) (int, bool) { return s.X, true })
	py, _ = ent(func(s brushpaint.Stamp) (int, bool) { return s.Y, true })
	place := gapBits/float64(n) + be
	fields := total - px - py
	fmt.Printf("  the place as a gap in raster order: %.2f bits (against %.2f as x and y)\n", place, px+py)
	est := (fields + place) / 8
	fmt.Printf("a stamp: sent 6 B; carries about %.2f B (fields %.2f bits + place %.2f bits): stamps %.0f B a frame -> about %.0f B (%.0f%%)\n",
		est, fields, place, 6*float64(n)/fn, est*float64(n)/fn, 100*est/6)
	_ = h
}

// mesh: brushpaint.Mesh over the recording (MESH=1): the same counts.
func mesh(fh *os.File, w, h, nf int) {
	m := brushpaint.Mesh{MaxB: int(env("MAXB", 4000)), LambdaMin: env("LMIN", 0.5), Motion: os.Getenv("MOTION") == "1"}
	buf := make([]byte, 3*w*h)
	var sum brushpaint.MStats
	var psnr float64
	n := 0
	var first brushpaint.MStats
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
		shown, st := m.Frame(src, w, h)
		if f == 0 {
			first = st
		} else {
			n++
			sum.Bytes += st.Bytes
			sum.Fixed += st.Fixed
			sum.Split += st.Split
			sum.Rebuilt += st.Rebuilt
			sum.Points += st.Points
			sum.MotionBytes += st.MotionBytes
			sum.TreeBits += st.TreeBits
			sum.NewBits += st.NewBits
			sum.FixBits += st.FixBits
			psnr += st.PSNR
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
	fmt.Printf("first frame %d B %d points %.2f dB\n", first.Bytes, first.Points, first.PSNR)
	fmt.Printf("then a frame: %.0f B (motion %.1f, tree %.0f, new points %.0f, new colours %.0f), points %.0f, new colours %.1f, cells split %.1f, roots afresh %.1f, Y PSNR %.2f dB\n",
		float64(sum.Bytes)/fn, float64(sum.MotionBytes)/fn, float64(sum.TreeBits)/8/fn, float64(sum.NewBits)/8/fn, float64(sum.FixBits)/8/fn, float64(sum.Points)/fn, float64(sum.Fixed)/fn, float64(sum.Split)/fn, float64(sum.Rebuilt)/fn, psnr/fn)
}

// blue: brushpaint.Blue over the recording (BLUE=1): the same counts.
func blue(fh *os.File, w, h, nf int) {
	m := brushpaint.Blue{MaxB: int(env("MAXB", 4000)), LambdaMin: env("LMIN", 0.5), Motion: os.Getenv("MOTION") == "1"}
	if v, err := strconv.ParseFloat(os.Getenv("LIFE"), 64); err == nil {
		brushpaint.MoveLife = v
	}
	if q, err := strconv.Atoi(os.Getenv("Q")); err == nil {
		// as BabeCam: the price from q, the refresh after a motion at
		// q + 30 (50 - q) / 50 below q50 (REFRESH=0: none)
		price := func(q int) float64 { return 3000 * math.Pow(2, -float64(q)/20) }
		m.LambdaMin = price(q)
		if q < 50 && os.Getenv("REFRESH") != "0" {
			m.RefreshLambda = price(min(99, q+30*(50-q)/50))
		}
	}
	buf := make([]byte, 3*w*h)
	var sum brushpaint.BStats
	var psnr float64
	n := 0
	var first brushpaint.BStats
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
		shown, st := m.Frame(src, w, h)
		if os.Getenv("LOGREF") == "1" && (st.Refreshed > 0 || os.Getenv("LOGALL") == "1") {
			fmt.Printf("frame %d: moving %d, rough %d, refreshed %d, %d B\n", f, st.MovingBlocks, st.Rough, st.Refreshed, st.Bytes)
		}
		if f == 0 {
			first = st
		} else {
			n++
			sum.Bytes += st.Bytes
			sum.Fixed += st.Fixed
			sum.Added += st.Added
			sum.Dropped += st.Dropped
			sum.Raised += st.Raised
			sum.Lowered += st.Lowered
			sum.Refreshed += st.Refreshed
			sum.Triangulated += st.Triangulated
			sum.Points += st.Points
			sum.MotionBytes += st.MotionBytes
			sum.MapBits += st.MapBits
			sum.NewBits += st.NewBits
			sum.FixBits += st.FixBits
			psnr += st.PSNR
		}
		if dir := os.Getenv("CROPS"); dir != "" && (f == 60 || f == 150 || f == 240 || os.Getenv("CROPAT") == strconv.Itoa(f) || os.Getenv("CROPAT2") == strconv.Itoa(f)) {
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
			if os.Getenv("MARKS") == "1" {
				for _, mk := range m.Marks() {
					x, y := int(mk.X+0.5), int(mk.Y+0.5)
					if x >= 0 && y >= 0 && x < w && y < h {
						c := color.RGBA{0, 220, 0, 255}
						if mk.Kind == brushpaint.MarkTrack {
							c = color.RGBA{255, 255, 255, 255}
						}
						im.SetRGBA(w+x, y, c)
					}
				}
			}
			png.Encode(out, im)
			out.Close()
		}
	}
	fn := float64(n)
	fmt.Printf("first frame %d B %d points %.2f dB\n", first.Bytes, first.Points, first.PSNR)
	fmt.Printf("then a frame: %.0f B (motion %.1f, map %.0f, new points %.0f, new colours %.0f), points %.0f, new colours %.1f, added %.1f, dropped %.1f, raised %.1f, lowered %.1f, refreshed %.2f blocks, triangulated %.2f a frame, Y PSNR %.2f dB\n",
		float64(sum.Bytes)/fn, float64(sum.MotionBytes)/fn, float64(sum.MapBits)/8/fn, float64(sum.NewBits)/8/fn, float64(sum.FixBits)/8/fn, float64(sum.Points)/fn, float64(sum.Fixed)/fn, float64(sum.Added)/fn, float64(sum.Dropped)/fn, float64(sum.Raised)/fn, float64(sum.Lowered)/fn, float64(sum.Refreshed)/fn, float64(sum.Triangulated)/fn, psnr/fn)
}

func abs(x int) int {
	if x < 0 {
		return -x
	}
	return x
}
