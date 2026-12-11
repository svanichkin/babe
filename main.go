package main

import (
	"bytes"
	"fmt"
	"image"
	_ "image/gif"
	_ "image/jpeg"
	"image/png"
	"io"
	"os"
	"path/filepath"
	"strconv"
	"strings"
	"time"

	"github.com/svanichkin/babe/pkg/babe"
)

// cliUsage lists the command line's variants.
const cliUsage = `Usage:
  babe -s <image> [quality] [decoded.png]   code with Babe split (the error-split tree)
  babe -b <image> [quality] [decoded.png]   code with Babe block (blocks on a grid)
  babe -t <image> [quality] [decoded.png]   code with Babe text (text cells: a glyph and two colours)
  babe <file.babe> [decoded.png]            decode
Quality 0-100 (default 70; 100 lossless for -s and -b). The file is written
next to the image as <image>.babe; a .png given also gets it decoded.
`

// exit ends the program (a test's own in tests).
var exit = os.Exit

func main() {
	exit(run(os.Args[1:], os.Stdout, os.Stderr))
}

// run is the command line of args (the program's name left out); it
// returns the exit code.
func run(args []string, stdout, stderr io.Writer) int {
	// The coding mode: -s, -b or -t before the image.
	mode := ""
	if len(args) > 0 {
		switch args[0] {
		case "-s", "-b", "-t":
			mode, args = args[0], args[1:]
		}
	}
	if len(args) == 0 {
		fmt.Fprint(stderr, cliUsage)
		return 1
	}
	in, options := args[0], args[1:]
	for _, a := range options {
		if strings.HasPrefix(a, "-") {
			fmt.Fprintf(stderr, "unknown option %q\n", a)
			return 1
		}
	}
	base := strings.TrimSuffix(in, filepath.Ext(in))
	if strings.EqualFold(filepath.Ext(in), ".babe") {
		out := base + ".png"
		for _, a := range options {
			if isPNG(a) {
				out = a
			}
		}
		if err := decodeFile(in, out, stdout); err != nil {
			fmt.Fprintln(stderr, "decode error:", err)
			return 1
		}
		return 0
	}
	if mode == "" {
		fmt.Fprint(stderr, cliUsage)
		return 1
	}
	quality := 70
	if len(options) > 0 {
		if q, err := strconv.Atoi(options[0]); err == nil {
			if q < 0 || q > 100 {
				fmt.Fprintln(stderr, "quality must be between 0 and 100")
				return 1
			}
			quality, options = q, options[1:]
		} else if options[0] != "bw" && !isPNG(options[0]) {
			fmt.Fprintln(stderr, "quality must be an integer between 0 and 100")
			return 1
		}
	}
	bw, decoded := false, ""
	for _, a := range options {
		switch {
		case a == "bw":
			bw = true
		case isPNG(a):
			decoded = a
		}
	}
	e := babe.NewEncoder()
	// Split: textured leaves (two-tone masks of one- and two-pixel cells),
	// no 1:2:1 splits, the means blended along the quality scale
	// (bsp_blend.go).
	e.BTCLeaves, e.BTCFine, e.Fast = true, true, true
	switch mode {
	case "-s":
		e.Mode, e.Blend = babe.ModeSplit, true
	case "-t":
		e.Mode = babe.ModeText
	}
	out := base + ".babe"
	if err := encodeFile(e, in, out, quality, bw, stdout); err != nil {
		fmt.Fprintln(stderr, "encode error:", err)
		return 1
	}
	if decoded != "" {
		if err := decodeFile(out, decoded, stdout); err != nil {
			fmt.Fprintln(stderr, "decode error:", err)
			return 1
		}
	}
	return 0
}

func isPNG(name string) bool { return strings.EqualFold(filepath.Ext(name), ".png") }

// encodeFile codes the picture in in into out.
func encodeFile(e *babe.Encoder, in, out string, quality int, bw bool, stdout io.Writer) error {
	src, err := os.ReadFile(in)
	if err != nil {
		return err
	}
	img, _, err := image.Decode(bytes.NewReader(src))
	if err != nil {
		return err
	}
	start := time.Now()
	data, err := e.Encode(img, quality, bw)
	if err != nil {
		return err
	}
	took := time.Since(start)
	if err := os.WriteFile(out, data, 0o666); err != nil {
		return err
	}
	fmt.Fprintf(stdout, "%s (%s) → %s (%s)\n", in, size(len(src)), out, size(len(data)))
	fmt.Fprintf(stdout, "quality=%d, ratio=%.3f, time=%s\n", quality, float64(len(data))/float64(len(src)), took)
	return nil
}

// decodeFile decodes the Babe file in into the PNG out.
func decodeFile(in, out string, stdout io.Writer) error {
	data, err := os.ReadFile(in)
	if err != nil {
		return err
	}
	start := time.Now()
	img, err := babe.NewDecoder().Decode(data, false)
	if err != nil {
		return err
	}
	took := time.Since(start)
	var buf bytes.Buffer
	_ = png.Encode(&buf, img) // an RGBA picture into memory: no error
	if err := os.WriteFile(out, buf.Bytes(), 0o666); err != nil {
		return err
	}
	fmt.Fprintf(stdout, "%s (%s) → %s (%s)\n", in, size(len(data)), out, size(buf.Len()))
	fmt.Fprintf(stdout, "ratio=%.3f, time=%s\n", float64(buf.Len())/float64(len(data)), took)
	return nil
}

// size is a file's size in KB or MB.
func size(n int) string {
	if n < 1<<20 {
		return fmt.Sprintf("%.2f KB", float64(n)/1024)
	}
	return fmt.Sprintf("%.2f MB", float64(n)/(1<<20))
}
