// hash: for each PNG and quality (QS, "10 30" ...) the -smooth file's size,
// its SHA-256 and that of its decoded pixels, to compare two builds.
package main

import (
	"crypto/sha256"
	"fmt"
	"os"
	"path/filepath"
	"strconv"
	"strings"

	"github.com/svanichkin/Babe/tests/internal/bt"
)

func main() {
	for _, p := range os.Args[1:] {
		im := bt.Load(p)
		for _, s := range strings.Fields(os.Getenv("QS")) {
			q, _ := strconv.Atoi(s)
			b, err := bt.Enc().Encode(im, q, false)
			if err != nil {
				panic(err)
			}
			out, err := bt.Dec().Decode(b, false)
			if err != nil {
				panic(err)
			}
			fmt.Printf("%s q%d %d %x %x\n", filepath.Base(p), q, len(b), sha256.Sum256(b), sha256.Sum256(out.Pix))
		}
	}
}
