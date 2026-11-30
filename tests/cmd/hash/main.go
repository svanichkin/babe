// hash: for each PNG and quality (QS, "10 30" ...) the split file's size,
// its SHA-256 and that of its decoded pixels, to compare two builds.
// CODEC=block: the block mode; CODEC=text: the text cells (both with the
// default decoder). NOMAGIC=1: the file's hash without its first 4 bytes.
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
	enc, dec := bt.Coders()
	for _, p := range os.Args[1:] {
		im := bt.Load(p)
		for _, s := range strings.Fields(os.Getenv("QS")) {
			q, _ := strconv.Atoi(s)
			b, err := enc().Encode(im, q, false)
			if err != nil {
				// Refused (as lossless with transparency): a line, and on.
				fmt.Printf("%s q%d refused: %v\n", filepath.Base(p), q, err)
				continue
			}
			out, err := dec().Decode(b, false)
			if os.Getenv("NOMAGIC") == "1" && len(b) > 4 {
				b = b[4:]
			}
			if err != nil {
				fmt.Printf("%s q%d %d %x undecodable: %v\n", filepath.Base(p), q, len(b), sha256.Sum256(b), err)
				continue
			}
			fmt.Printf("%s q%d %d %x %x\n", filepath.Base(p), q, len(b), sha256.Sum256(b), sha256.Sum256(out.Pix))
		}
	}
}
