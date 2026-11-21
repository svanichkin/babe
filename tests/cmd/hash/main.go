// hash: for each PNG and quality (QS, "10 30" ...) the split file's size,
// its SHA-256 and that of its decoded pixels, to compare two builds.
// CODEC=block: the block ladder (text cells, the block mode's blocks,
// lossless) with the default decoder instead.
package main

import (
	"crypto/sha256"
	"fmt"
	"os"
	"path/filepath"
	"strconv"
	"strings"

	"github.com/svanichkin/Babe/pkg/babe"
	"github.com/svanichkin/Babe/tests/internal/bt"
)

func main() {
	enc, dec := bt.Enc, bt.Dec
	if os.Getenv("CODEC") == "block" {
		enc = func() *babe.Encoder {
			e := babe.NewEncoder()
			e.BlockLadder = true
			return e
		}
		dec = babe.NewDecoder
	}
	for _, p := range os.Args[1:] {
		im := bt.Load(p)
		for _, s := range strings.Fields(os.Getenv("QS")) {
			q, _ := strconv.Atoi(s)
			b, err := enc().Encode(im, q, false)
			if err != nil {
				panic(err)
			}
			out, err := dec().Decode(b, false)
			if err != nil {
				panic(err)
			}
			fmt.Printf("%s q%d %d %x %x\n", filepath.Base(p), q, len(b), sha256.Sum256(b), sha256.Sum256(out.Pix))
		}
	}
}
