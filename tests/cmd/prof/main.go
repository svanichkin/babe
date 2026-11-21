// prof: a CPU profile (PROF) of -smooth in one thread, MODE=dec (default)
// or enc, at quality Q over the PNGs, ROUNDS rounds; MEMPROF also writes
// the allocations.
package main

import (
	"fmt"
	"image"
	"os"
	"runtime"
	"runtime/pprof"
	"strconv"
	"time"

	"github.com/svanichkin/Babe/tests/internal/bt"
)

func main() {
	if os.Getenv("MEMPROF") != "" {
		runtime.MemProfileRate = 4096
	}
	q, _ := strconv.Atoi(os.Getenv("Q"))
	rounds, _ := strconv.Atoi(os.Getenv("ROUNDS"))
	rounds = max(rounds, 1)
	enc := os.Getenv("MODE") == "enc"
	var ims []*image.RGBA
	var data [][]byte
	for _, p := range os.Args[1:] {
		im := bt.Load(p)
		if enc {
			ims = append(ims, im)
			continue
		}
		b, err := bt.Enc().Encode(im, q, false)
		if err != nil {
			panic(err)
		}
		data = append(data, b)
	}
	f, err := os.Create(os.Getenv("PROF"))
	if err != nil {
		panic(err)
	}
	pprof.StartCPUProfile(f)
	t := time.Now()
	for k := 0; k < rounds; k++ {
		for _, im := range ims {
			e := bt.Enc()
			e.Parallel = false
			if _, err := e.Encode(im, q, false); err != nil {
				panic(err)
			}
		}
		for _, b := range data {
			d := bt.Dec()
			d.Parallel = false
			if _, err := d.Decode(b, false); err != nil {
				panic(err)
			}
		}
	}
	pprof.StopCPUProfile()
	f.Close()
	if mp := os.Getenv("MEMPROF"); mp != "" {
		mf, err := os.Create(mp)
		if err != nil {
			panic(err)
		}
		pprof.Lookup("allocs").WriteTo(mf, 0)
		mf.Close()
	}
	fmt.Printf("q%d %.1f ms a round (%d pictures)\n", q, time.Since(t).Seconds()*1000/float64(rounds), len(ims)+len(data))
}
