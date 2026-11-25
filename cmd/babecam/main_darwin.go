//go:build darwin && cgo

package main

/*
#cgo CFLAGS: -x objective-c -fobjc-arc -fblocks
#cgo LDFLAGS: -framework AppKit -framework Foundation -framework CoreVideo -framework QuartzCore
#include <stdint.h>
#include <stdlib.h>
#include <libproc.h>
#include <mach/mach_time.h>
// procCPU is the CPU time of process pid (user and system, all threads)
// in seconds; -1 when it is gone.
static double procCPU(int pid) {
	struct rusage_info_v2 ri;
	if (proc_pid_rusage(pid, RUSAGE_INFO_V2, (rusage_info_t *)&ri) != 0) return -1;
	static mach_timebase_info_data_t tb;
	if (tb.denom == 0) mach_timebase_info(&tb);
	return (double)(ri.ri_user_time + ri.ri_system_time) * tb.numer / tb.denom / 1e9;
}
void uiRun(void);
int uiQuality(void);
int uiCodec(void);
int uiNetwork(void);
int uiGrain(void);
int uiCompare(void);
int uiCompareFrac(void);
int uiThermal(void);
int uiCacheMap(void);
int uiScale(void);
int uiFilter(void);
void uiAddFilter(const char*);
void uiAddNetwork(const char*);
int uiGlyphs(void);
void uiAddCodec(const char*);
void uiPublish(const uint8_t*,int,int,int,double,double,double,double,double,double,int,const char*,const char*);
void uiPublishYCC(const uint8_t*,const uint8_t*,const uint8_t*,int,int,int,int,double,double,double,double,double,double,int,const char*,const char*);
void uiError(const char*);
void uiPanel(const char*);
void uiGraph(const double*,const double*,const int*,int);
*/
import "C"
import (
	"context"
	"fmt"
	"github.com/svanichkin/gocam"
	"image"
	"os"
	"runtime"
	"syscall"
	"time"
	"unsafe"
)

// cpuMeter is the CPU load of BabeCam with its helper programs, in % of
// one core (as Activity Monitor; 100% a core), over about a second: this
// process, the helpers that have ended (rusage of the children) and the
// ones running (the video codecs' ffmpegs).
type cpuMeter struct {
	at   time.Time
	used float64
	load float64
}

func cpuSeconds(pids []int) float64 {
	t := float64(C.procCPU(C.int(os.Getpid())))
	var ru syscall.Rusage
	if syscall.Getrusage(syscall.RUSAGE_CHILDREN, &ru) == nil {
		t += float64(ru.Utime.Nano()+ru.Stime.Nano()) / 1e9
	}
	for _, pid := range pids {
		if v := float64(C.procCPU(C.int(pid))); v > 0 {
			t += v
		}
	}
	return t
}

func (c *cpuMeter) update(now time.Time, pids []int) {
	if !c.at.IsZero() && now.Sub(c.at) < time.Second {
		return
	}
	u := cpuSeconds(pids)
	if !c.at.IsZero() {
		c.load = max(0, 100*(u-c.used)/now.Sub(c.at).Seconds())
	}
	c.at, c.used = now, u
}

func main() {
	if netSimMain() {
		return // -netsim: no window (netsim.go)
	}
	runtime.LockOSThread()
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	p := newProcessor()
	for _, c := range p.codecs {
		n := C.CString(c.name())
		C.uiAddCodec(n)
		C.free(unsafe.Pointer(n))
	}
	for _, f := range postFilters {
		n := C.CString(f.label)
		C.uiAddFilter(n)
		C.free(unsafe.Pointer(n))
	}
	for _, s := range netScenarios {
		n := C.CString(s.label)
		C.uiAddNetwork(n)
		C.free(unsafe.Pointer(n))
	}
	go capture(ctx, p)
	C.uiRun()
}
func capture(ctx context.Context, p *processor) {
	frames, err := gocam.StartStream(ctx)
	if err != nil {
		showError(fmt.Sprintf("Не удалось открыть камеру: %v", err))
		return
	}
	var m meter
	cur := -1
	glyphsWas := false
	var cpu cpuMeter
	scaleWas, scaled := 100, []byte(nil)
	for {
		select {
		case <-ctx.Done():
			return
		case f, ok := <-frames:
			if !ok {
				if ctx.Err() == nil {
					showError("Камера отключена или поток остановлен")
				}
				return
			}
			if c := int(C.uiCodec()); c != cur {
				// Another codec: its own counts.
				p.setCodec(c)
				cur, m = c, meter{}
			}
			if o := (splitOpts{grain: C.uiGrain() != 0}); o != splitSwitches {
				splitSwitches, m = o, meter{} // Babe split's switches: the counts anew
			}
			if n := int(C.uiNetwork()); n != netChoice && n >= 0 && n < len(netScenarios) {
				// Another path: the counts anew.
				netChoice, m = n, meter{}
			}
			// Temporary: every codec gets the frame scaled (the scale
			// slider), the counts anew when it moves.
			data, fw, fh := f.Data, f.Width, f.Height
			if s := int(C.uiScale()); s != scaleWas {
				scaleWas, m = s, meter{}
			}
			if scaleWas < 100 {
				data, fw, fh = shrinkPacked(f.Data, f.Width, f.Height, scaleWas, &scaled)
			}
			q := int(C.uiQuality())
			var im *image.RGBA
			var size int
			var err error
			coded := false // by the native path: its RGBA, never coded twice (video)
			if gq, fc := int(C.uiGlyphs()), int(C.uiFilter()); gq < 0 && fc == 0 && C.uiCompare() == 0 && C.uiThermal() == 0 {
				// Babe's pictures as their decoder holds them: planes
				// the window's GPU converts as it draws.
				pic, n, native, nerr := p.processNative(data, fw, fh, q)
				if native {
					coded, size, err = true, n, nerr
				}
				if native && err == nil {
					im, _ = pic.(*image.RGBA)
					if ycc, ok := pic.(*image.YCbCr); ok {
						if glyphsWas {
							glyphsWas, m = false, meter{}
						}
						filterChoice = 0
						w, h := ycc.Rect.Dx(), ycc.Rect.Dy()
						ssim, mse, measured := p.measureY(ycc.Y, ycc.YStride, w, h)
						now := time.Now()
						m.add(now, size, ssim, mse, measured)
						trafficGraph.tick(&m, q)
						cpu.update(now, p.childPIDs())
						name := C.CString(p.codecName())
						net := C.CString(p.netStatus())
						C.uiPublishYCC((*C.uint8_t)(unsafe.Pointer(&ycc.Y[0])), (*C.uint8_t)(unsafe.Pointer(&ycc.Cb[0])), (*C.uint8_t)(unsafe.Pointer(&ycc.Cr[0])), C.int(w), C.int(h), C.int(ycc.YStride), C.int(ycc.CStride), C.double(m.fps), C.double(m.frameB), C.double(m.rateB), C.double(m.ssim), C.double(m.psnr), C.double(cpu.load), C.int(q), name, net)
						C.free(unsafe.Pointer(name))
						C.free(unsafe.Pointer(net))
						continue
					}
				}
			}
			if !coded {
				im, size, err = p.process(data, fw, fh, q)
			}
			if err != nil {
				// A codec's failure (a missing program) leaves the others usable.
				showError(fmt.Sprintf("%s: %v", p.codecName(), err))
				time.Sleep(200 * time.Millisecond)
				continue
			}
			if im == nil {
				continue // a video stream starting: no frame decoded yet
			}
			label := p.codecName()
			gq := int(C.uiGlyphs())
			if gq >= 0 != glyphsWas {
				// Glyphs on or off: the quality measured anew.
				glyphsWas, m = gq >= 0, meter{}
			}
			if gq >= 0 {
				// The decoded picture shown as Say's glyphs; the traffic stays
				// the codec's, the quality is of what is shown.
				if im, err = p.glyphs(im, gq); err != nil {
					showError(fmt.Sprintf("Глифы text: %v", err))
					time.Sleep(200 * time.Millisecond)
					continue
				}
				label += fmt.Sprintf(" → глифы text %d", gq)
			}
			ssim, mse, measured := p.measure(im)
			// The comparison (display only, measured before): block or split
			// video without the refresh after a motion on the other side of
			// a cut.
			if mode := int(C.uiCompare()); mode != 0 {
				var other codec
				cur := p.codecs[p.cur]
				switch cur.(type) {
				case *blockVideo:
					other = &blockVideo{noRefresh: true}
				case *splitVideo:
					other = &splitVideo{noRefresh: true}
				}
				if other != nil && p.frame != nil {
					if comparing.for_ != cur {
						comparing = compareSide{for_: cur, c: other}
					}
					if b, _, err := comparing.c.run(p.frame, nil, q); err == nil && b != nil && b.Rect == im.Rect {
						im = comparing.compose(im, b, mode, int(C.uiCompareFrac()))
						label += " · сравнение"
					}
				}
			} else {
				comparing = compareSide{}
			}
			filterChoice = int(C.uiFilter())
			im = filtered(im) // display only: measured before
			if C.uiThermal() != 0 {
				if c, ok := p.codecs[p.cur].(interface{ temperatureMap() *image.RGBA }); ok {
					if heat := c.temperatureMap(); heat != nil {
						im = heat
						label += " · температурная карта"
					}
				}
			}
			if C.uiCacheMap() != 0 {
				if c, ok := p.codecs[p.cur].(interface{ cacheMap() *image.RGBA }); ok {
					if m := c.cacheMap(); m != nil && m.Rect == im.Rect {
						im = m
						label += " · якоря: новые / из кеша"
					}
				}
			}
			if filterChoice > 0 && filterChoice < len(postFilters) {
				label += " · " + postFilters[filterChoice].label
			}
			now := time.Now()
			m.add(now, size, ssim, mse, measured)
			trafficGraph.tick(&m, q)
			cpu.update(now, p.childPIDs())
			name := C.CString(label)
			net := C.CString(p.netStatus())
			// The codec's own lines, left of the picture.
			pt := ""
			if pc, ok := p.codecs[p.cur].(interface{ panel() string }); ok {
				pt = pc.panel()
			}
			panelText := C.CString(pt)
			C.uiPanel(panelText)
			C.free(unsafe.Pointer(panelText))
			C.uiPublish((*C.uint8_t)(unsafe.Pointer(&im.Pix[0])), C.int(im.Rect.Dx()), C.int(im.Rect.Dy()), C.int(im.Stride), C.double(m.fps), C.double(m.frameB), C.double(m.rateB), C.double(m.ssim), C.double(m.psnr), C.double(cpu.load), C.int(q), name, net)
			C.free(unsafe.Pointer(name))
			C.free(unsafe.Pointer(net))
		}
	}
}

func showError(s string) { p := C.CString(s); defer C.free(unsafe.Pointer(p)); C.uiError(p) }

// graphSeconds are the seconds the traffic graph keeps.
const graphSeconds = 600

// graphHist is the traffic graph's seconds (the oldest first): the bytes
// a second, the mean frame, the quality.
type graphHist struct {
	traffic, frame []float64
	q              []C.int
}

var trafficGraph graphHist

// tick adds the meter's second when it has just closed one, and shows the
// graph.
func (g *graphHist) tick(m *meter, q int) {
	if !m.tick {
		return
	}
	m.tick = false
	g.traffic = append(g.traffic, m.rateB)
	g.frame = append(g.frame, m.frameB)
	g.q = append(g.q, C.int(q))
	if n := len(g.traffic); n > graphSeconds {
		g.traffic, g.frame, g.q = g.traffic[n-graphSeconds:], g.frame[n-graphSeconds:], g.q[n-graphSeconds:]
	}
	C.uiGraph((*C.double)(unsafe.Pointer(&g.traffic[0])), (*C.double)(unsafe.Pointer(&g.frame[0])), &g.q[0], C.int(len(g.traffic)))
}

// compareSide is the comparison's other side: a block or split video
// without the refresh after a motion, coding the same camera frames (for:
// the codec it is set beside; a new one for another).
type compareSide struct {
	for_ codec
	c    codec
	out  *image.RGBA
}

var comparing compareSide

// compose is a on one side of the cut and b on the other (mode 1: a
// vertical cut, a left; 2: a horizontal cut, a above), the cut at frac
// thousandths of the picture.
func (s *compareSide) compose(a, b *image.RGBA, mode, frac int) *image.RGBA {
	if s.out == nil || s.out.Rect != a.Rect {
		s.out = image.NewRGBA(a.Rect)
	}
	w, h := a.Rect.Dx(), a.Rect.Dy()
	cx, cy := w*frac/1000, h*frac/1000
	for y := 0; y < h; y++ {
		row := s.out.Pix[y*s.out.Stride : y*s.out.Stride+4*w]
		src := a.Pix[y*a.Stride:]
		if mode == 2 && y >= cy {
			src = b.Pix[y*b.Stride:]
		}
		copy(row, src[:4*w])
		if mode == 1 {
			copy(row[4*cx:], b.Pix[y*b.Stride+4*cx:y*b.Stride+4*w])
		}
	}
	return s.out
}
