// speed: one round of timing of split (CODEC=block, text: those). REUSE=1:
// one decoder for a picture's runs (as a video's or a viewer's), else a new
// one each run. For each quality (QS) the sum over
// the PNGs of the best of RUNS (default 5) codings, or decodings with
// DEC=1 (the file coded once, untimed). Warm, in one process; prints
// "q<Q> <ms> ms" a line.
package main

import (
	"fmt"
	"image"
	"os"
	"strconv"
	"strings"
	"time"

	"github.com/svanichkin/babe/tests/internal/bt"
)

func main() {
	runs, _ := strconv.Atoi(os.Getenv("RUNS"))
	if runs <= 0 {
		runs = 5
	}
	dec := os.Getenv("DEC") == "1"
	enc, decoder := bt.Coders()
	reuse := os.Getenv("REUSE") == "1"
	var ims []*image.RGBA
	for _, p := range os.Args[1:] {
		ims = append(ims, bt.Load(p))
	}
	for _, s := range strings.Fields(os.Getenv("QS")) {
		q, _ := strconv.Atoi(s)
		var tot time.Duration
		for _, im := range ims {
			var data []byte
			if dec {
				var err error
				if data, err = enc().Encode(im, q, false); err != nil {
					panic(err)
				}
			}
			best := time.Hour
			d := decoder()
			for r := 0; r < runs; r++ {
				t0 := time.Now()
				if dec {
					if !reuse {
						d = decoder()
					}
					if _, err := d.Decode(data, false); err != nil {
						panic(err)
					}
				} else if _, err := enc().Encode(im, q, false); err != nil {
					panic(err)
				}
				best = min(best, time.Since(t0))
			}
			tot += best
		}
		fmt.Printf("q%d %.3f ms\n", q, tot.Seconds()*1000)
	}
}
