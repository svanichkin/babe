// ccpriors trains the starting models of our cell colour coder's bands
// (classic/ccpriors.go): it codes pictures from the given folders as
// -smooth at a few qualities (the screens take our coder), collects the
// models at the end of each band and writes their weighted mean.
//
//	go run ./cmd/ccpriors -n 300 -out classic/ccpriors.bin ~/Vault/Media/Screenshots
//
// The pictures are the user's own (private): only the table is kept.
package main

import (
	"flag"
	"fmt"
	"image"
	_ "image/jpeg"
	_ "image/png"
	"math/rand"
	"os"
	"path/filepath"
	"strings"

	"github.com/svanichkin/Babe/classic"
)

func main() {
	n := flag.Int("n", 300, "pictures to code (a random sample of the folders')")
	out := flag.String("out", "classic/ccpriors.bin", "the table")
	qs := flag.String("q", "22,40,60,80,97", "qualities")
	flag.Parse()
	var files []string
	for _, dir := range flag.Args() {
		filepath.WalkDir(dir, func(p string, d os.DirEntry, err error) error {
			if err == nil && !d.IsDir() {
				switch strings.ToLower(filepath.Ext(p)) {
				case ".png", ".jpg", ".jpeg":
					files = append(files, p)
				}
			}
			return nil
		})
	}
	rand.New(rand.NewSource(1)).Shuffle(len(files), func(i, j int) { files[i], files[j] = files[j], files[i] })
	var quals []int
	for _, s := range strings.Split(*qs, ",") {
		var q int
		fmt.Sscan(s, &q)
		quals = append(quals, q)
	}
	classic.SetCCPriors(false, 0) // the models learnt from a half, as before
	classic.CCTrainStart()
	done := 0
	for _, f := range files {
		if done >= *n {
			break
		}
		r, err := os.Open(f)
		if err != nil {
			continue
		}
		img, _, err := image.Decode(r)
		r.Close()
		if err != nil || img.Bounds().Dx()*img.Bounds().Dy() > 8<<20 {
			continue
		}
		for _, q := range quals {
			e := classic.NewEncoder()
			e.SparseCorners, e.LargeGradients, e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true, true, true
			e.CornerMinSize = 5
			e.GlyphDownscaleAuto, e.PatternLines = true, true
			e.BTCLeaves, e.BTCFine, e.Fast, e.Blend = true, true, true, true
			if _, err := e.Encode(img, q, false); err != nil {
				fmt.Fprintln(os.Stderr, f, err)
			}
		}
		done++
		if done%25 == 0 {
			fmt.Fprintln(os.Stderr, done, "pictures")
		}
	}
	if err := os.WriteFile(*out, classic.CCTrainFinish(), 0o644); err != nil {
		panic(err)
	}
	fmt.Fprintln(os.Stderr, "wrote", *out)
}
