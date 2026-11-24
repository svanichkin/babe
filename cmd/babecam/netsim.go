package main

import (
	"encoding/binary"
	"fmt"
	"image"
	"math"
	"math/rand"
	"os"
	"strconv"
	"strings"
	"time"
)

// runNetSim is BabeCam without its window (-netsim, for measurements, run
// from tests/): a recorded call's frames (a frames file: uint16 w, h, then
// w·h YCbCr 4:4:4 triples) sent through a simulated path at 30 a second by
// the path's own clock (the run repeats exactly and goes as fast as the
// coding), as the window's codecs send them, the call looped to the
// seconds asked. Each second: the path, what was sent, the quality, how far
// the picture shown is behind the camera, how much of the second it was
// frozen or noise, and the PSNR of what was shown against the camera frame
// it was made of; then the totals.
//
//	BabeCam -netsim SCENARIO split|block Q FRAMES [SECONDS]
//
// SCENARIO is the network menu's number (netScenarios: 4 all together, 5
// all at once, heavy); NETSEED another draw of the losses and the jitter.
func runNetSim(args []string) error {
	if len(args) < 4 {
		return fmt.Errorf("-netsim SCENARIO split|block Q FRAMES [SECONDS]")
	}
	sc, err := strconv.Atoi(args[0])
	if err != nil || sc <= 0 || sc >= len(netScenarios) {
		return fmt.Errorf("a scenario 1-%d", len(netScenarios)-1)
	}
	kind := args[1]
	q, err := strconv.Atoi(args[2])
	if err != nil {
		return err
	}
	frames, err := readFrames(args[3])
	if err != nil {
		return err
	}
	seconds := 60
	if len(args) > 4 {
		if seconds, err = strconv.Atoi(args[4]); err != nil {
			return err
		}
	}
	var now time.Duration
	var send func(*image.YCbCr) (*image.RGBA, int, []byte, error)
	var path *netPath
	var quality func() float64
	var noise func() bool
	rateOf := func() string { return "" }
	var status func() string
	switch kind {
	case "split":
		n := newSplitNet(&netScenarios[sc])
		path = n.path
		send = func(f *image.YCbCr) (*image.RGBA, int, []byte, error) { return n.frame(f, q) }
		quality = func() float64 { return n.q }
		noise = func() bool { return n.broken }
		rateOf = func() string { return fmt.Sprintf("%5.0f %s", n.rc.rate, n.rc.why) }
		status = n.status
	case "block":
		n := newBlockNet(&netScenarios[sc])
		path = n.path
		send = func(f *image.YCbCr) (*image.RGBA, int, []byte, error) { return n.frame(f, q) }
		quality = func() float64 { return n.q }
		rateOf = func() string { return fmt.Sprintf("%5.0f %s", n.rc.rate, n.rc.why) }
		noise = func() bool { return n.broken }
		status = n.status
	default:
		return fmt.Errorf("split or block, not %q", kind)
	}
	path.clock = func() time.Duration { return now }
	if v, err := strconv.ParseInt(os.Getenv("NETSEED"), 10, 64); err == nil {
		path.rng = rand.New(rand.NewSource(v)) // another draw of the losses and the jitter
	}
	const fps = 30
	fmt.Printf("%s, %s at q%d, %s, %d s\n", netScenarios[sc].label, kind, q, args[3], seconds)
	fmt.Println("  s  kbit/s link   ping  sent  q     behind  frozen  PSNR  what | rate, the last cut")
	var tot struct {
		bytes, sent, shown, frozen int
		behind, psnr               float64
		psnrN                      int
	}
	var sec struct {
		bytes, sent, frozen, psnrN int
		behind, psnr               float64
		behindN                    int
	}
	for i := 0; i < seconds*fps; i++ {
		now = time.Duration(i) * time.Second / fps
		f := frames[i%len(frames)]
		img, n, src, err := send(f)
		if err != nil {
			return err
		}
		sec.bytes += n
		tot.bytes += n
		if n > 0 {
			sec.sent++
			tot.sent++
		}
		if img == nil || noise() {
			sec.frozen++
			tot.frozen++
		} else if src != nil {
			p := lumaPSNR(img, src)
			sec.psnr += p
			sec.psnrN++
			tot.psnr += p
			tot.psnrN++
		}
		if src != nil {
			// How far behind: the camera frame shown against this one, by
			// their frames' numbers (the call's frames are 1/30 s apart).
			b := behindOf(frames, i, src, fps)
			sec.behind += b
			sec.behindN++
			tot.behind += b
			tot.shown++
		}
		if (i+1)%fps == 0 {
			s := path.state(now)
			link := "  ∞  "
			if s.rate > 0 {
				link = fmt.Sprintf("%5.0f", s.rate)
			}
			if s.down {
				link = " down"
			}
			ps, bh := 0.0, 0.0
			if sec.psnrN > 0 {
				ps = sec.psnr / float64(sec.psnrN)
			}
			if sec.behindN > 0 {
				bh = sec.behind / float64(sec.behindN)
			}
			fmt.Printf("%3d %7.0f %s %5d %5d %5.1f %6.2f s %5.0f%% %5.1f  %s | %s\n", (i+1)/fps, float64(sec.bytes*8)/1000, link,
				s.ping.Milliseconds(), sec.sent, quality(), bh, 100*float64(sec.frozen)/fps, ps, s.what, rateOf())
			sec = struct {
				bytes, sent, frozen, psnrN int
				behind, psnr               float64
				behindN                    int
			}{}
		}
	}
	n := float64(seconds * fps)
	fmt.Printf("total: %.0f kbit/s, frames sent %.0f%%, frozen or noise %.1f%% of the time, behind %.2f s on average, PSNR %.2f dB\n",
		float64(tot.bytes*8)/1000/float64(seconds), 100*float64(tot.sent)/n, 100*float64(tot.frozen)/n,
		tot.behind/math.Max(1, float64(tot.shown)), tot.psnr/math.Max(1, float64(tot.psnrN)))
	fmt.Println(status())
	return nil
}

// readFrames reads a frames file.
func readFrames(path string) ([]*image.YCbCr, error) {
	data, err := os.ReadFile(path)
	if err != nil {
		return nil, err
	}
	var out []*image.YCbCr
	for len(data) >= 4 {
		w, h := int(binary.LittleEndian.Uint16(data)), int(binary.LittleEndian.Uint16(data[2:]))
		if len(data) < 4+3*w*h {
			break
		}
		im := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
		for i := 0; i < w*h; i++ {
			im.Y[i], im.Cb[i], im.Cr[i] = data[4+3*i], data[5+3*i], data[6+3*i]
		}
		out = append(out, im)
		data = data[4+3*w*h:]
	}
	if len(out) == 0 {
		return nil, fmt.Errorf("%s: no frames", path)
	}
	return out, nil
}

// lumaPSNR is the luma's PSNR of img against src (a luma plane).
func lumaPSNR(img *image.RGBA, src []byte) float64 {
	se := 0.0
	for i, s := range src {
		o := 4 * i
		y := (19595*int(img.Pix[o]) + 38470*int(img.Pix[o+1]) + 7471*int(img.Pix[o+2]) + 1<<15) >> 16
		d := float64(y) - float64(s)
		se += d * d
	}
	return 10 * math.Log10(255*255/math.Max(se/float64(len(src)), 1e-9))
}

// behindOf is how far (seconds) the camera frame src (a luma plane some
// frame of the call's) is behind frame i: found among the 300 frames
// before by its first bytes and checked whole.
func behindOf(frames []*image.YCbCr, i int, src []byte, fps int) float64 {
	for k := 0; k <= 300 && k <= i; k++ {
		f := frames[(i-k)%len(frames)]
		if &f.Y[0] == &src[0] || string(f.Y[:64]) == string(src[:64]) && string(f.Y) == string(src) {
			return float64(k) / float64(fps)
		}
	}
	return 10
}

// netSimMain runs -netsim when asked: true when it did.
func netSimMain() bool {
	if len(os.Args) < 2 || os.Args[1] != "-netsim" {
		return false
	}
	if err := runNetSim(os.Args[2:]); err != nil {
		fmt.Fprintln(os.Stderr, "netsim:", strings.TrimSpace(err.Error()))
		os.Exit(1)
	}
	return true
}
