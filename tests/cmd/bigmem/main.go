// bigmem: a 13x9 mosaic of the PNGs given (each drawn at 576x576 from its
// top left; 7488x5184, 38.8 MP), -smooth at quality Q, MODE=enc or dec:
// the time, the process's peak RSS and the heap in use at its peak (a heap
// profile taken near the peak goes to HEAP, if set).
package main

import (
	"fmt"
	"image"
	"image/draw"
	"os"
	"runtime"
	"runtime/pprof"
	"strconv"
	"sync/atomic"
	"syscall"
	"time"

	"github.com/svanichkin/Babe/tests/internal/bt"
)

func main() {
	q, _ := strconv.Atoi(os.Getenv("Q"))
	mode := os.Getenv("MODE")
	if len(os.Args) < 2 {
		fmt.Fprintln(os.Stderr, "bigmem: PNGs needed")
		os.Exit(2)
	}
	const cols, rows, side = 13, 9, 576
	big := image.NewRGBA(image.Rect(0, 0, cols*side, rows*side))
	for i := 0; i < cols*rows; i++ {
		im := bt.Load(os.Args[1+i%(len(os.Args)-1)])
		x, y := (i%cols)*side, (i/cols)*side
		draw.Draw(big, image.Rect(x, y, x+side, y+side), im, im.Bounds().Min, draw.Src)
	}
	var data []byte
	if mode == "dec" {
		var err error
		if data, err = bt.Enc().Encode(big, q, false); err != nil {
			panic(err)
		}
		big = nil
	}
	runtime.GC()
	var base syscall.Rusage
	syscall.Getrusage(syscall.RUSAGE_SELF, &base)
	// The heap in use, sampled; a profile whenever it grows 5%.
	var peak atomic.Uint64
	stop := make(chan bool)
	done := make(chan bool)
	heap := os.Getenv("HEAP")
	go func() {
		var ms runtime.MemStats
		for {
			select {
			case <-stop:
				close(done)
				return
			case <-time.After(20 * time.Millisecond):
			}
			runtime.ReadMemStats(&ms)
			if ms.HeapInuse > peak.Load()*105/100 {
				peak.Store(ms.HeapInuse)
				if heap == "" {
					continue
				}
				if f, err := os.Create(heap); err == nil {
					pprof.Lookup("heap").WriteTo(f, 0)
					f.Close()
				}
			}
		}
	}()
	if heap != "" {
		runtime.MemProfileRate = 64 << 10
	}
	t := time.Now()
	if mode == "dec" {
		if _, err := bt.Dec().Decode(data, false); err != nil {
			panic(err)
		}
	} else {
		var err error
		if data, err = bt.Enc().Encode(big, q, false); err != nil {
			panic(err)
		}
	}
	el := time.Since(t)
	close(stop)
	<-done
	var ru syscall.Rusage
	syscall.Getrusage(syscall.RUSAGE_SELF, &ru)
	fmt.Printf("q%d %s %d bytes %.2f s rss %.0f MB (before %.0f MB) heap %.0f MB\n",
		q, mode, len(data), el.Seconds(), float64(ru.Maxrss)/1e6, float64(base.Maxrss)/1e6, float64(peak.Load())/1e6)
}
