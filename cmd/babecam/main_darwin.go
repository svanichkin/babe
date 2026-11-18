//go:build darwin && cgo

package main

/*
#cgo CFLAGS: -x objective-c -fobjc-arc -fblocks
#cgo LDFLAGS: -framework AppKit -framework Foundation
#include <stdint.h>
#include <stdlib.h>
void uiRun(void);
int uiQuality(void);
int uiCodec(void);
int uiGlyphs(void);
void uiAddCodec(const char*);
void uiPublish(const uint8_t*,int,int,int,double,double,double,double,double,int,const char*);
void uiError(const char*);
*/
import "C"
import (
	"context"
	"fmt"
	"github.com/svanichkin/gocam"
	"runtime"
	"time"
	"unsafe"
)

func main() {
	runtime.LockOSThread()
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	p := newProcessor()
	for _, c := range p.codecs {
		n := C.CString(c.name())
		C.uiAddCodec(n)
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
			q := int(C.uiQuality())
			im, size, err := p.process(f.Data, f.Width, f.Height, q)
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
					showError(fmt.Sprintf("Глифы Say: %v", err))
					time.Sleep(200 * time.Millisecond)
					continue
				}
				label += fmt.Sprintf(" → глифы Say %d", gq)
			}
			ssim, mse, measured := p.measure(im)
			m.add(time.Now(), size, ssim, mse, measured)
			name := C.CString(label)
			C.uiPublish((*C.uint8_t)(unsafe.Pointer(&im.Pix[0])), C.int(im.Rect.Dx()), C.int(im.Rect.Dy()), C.int(im.Stride), C.double(m.fps), C.double(m.frameB), C.double(m.rateB), C.double(m.ssim), C.double(m.psnr), C.int(q), name)
			C.free(unsafe.Pointer(name))
		}
	}
}

func showError(s string) { p := C.CString(s); defer C.free(unsafe.Pointer(p)); C.uiError(p) }
