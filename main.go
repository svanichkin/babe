package main

import (
	"fmt"
	"image"
	"image/color"
	_ "image/gif"
	_ "image/jpeg"
	"image/png"
	"io"
	"math"
	"os"
	"path/filepath"
	"runtime/pprof"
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

func main() {
	// The coding mode: -s, -b or -t before the image.
	mode := ""
	if len(os.Args) >= 2 {
		switch os.Args[1] {
		case "-s", "-b", "-t":
			mode = os.Args[1]
			os.Args = append(os.Args[:1], os.Args[2:]...)
		}
	}
	if len(os.Args) < 2 {
		fmt.Fprint(os.Stderr, cliUsage)
		os.Exit(1)
	}
	inputPath := os.Args[1]
	ext := strings.ToLower(filepath.Ext(inputPath))
	base := strings.TrimSuffix(inputPath, filepath.Ext(inputPath))
	options := os.Args[2:]
	if err := validateCLIFlags(options, ext == ".babe"); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	if ext == ".babe" {
		postfilter := false
		outPath := base + ".png"
		for _, a := range options {
			switch a {
			case "-postfilter":
				postfilter = true
			default:
				if strings.EqualFold(filepath.Ext(a), ".png") {
					outPath = a
				} else {
					parseDecodeTuning(a)
				}
			}
		}
		if err := decodeBabe(inputPath, outPath, false, postfilter); err != nil {
			fmt.Fprintln(os.Stderr, "decode error:", err)
			os.Exit(1)
		}
		return
	}
	// Coding: the mode.
	switch mode {
	case "-s":
	case "-b":
	case "-t":
	default:
		fmt.Fprint(os.Stderr, cliUsage)
		os.Exit(1)
	}
	quality := defaultEncodeQuality
	if len(options) > 0 {
		q, err := strconv.Atoi(options[0])
		if err != nil && !strings.HasPrefix(options[0], "-") && options[0] != "bw" && !strings.EqualFold(filepath.Ext(options[0]), ".png") {
			fmt.Fprintln(os.Stderr, "quality must be an integer between 0 and 100")
			os.Exit(1)
		}
		if err == nil {
			if q < 0 || q > 100 {
				fmt.Fprintln(os.Stderr, "quality must be between 0 and 100")
				os.Exit(1)
			}
			quality = q
			options = options[1:]
		}
	}
	bwmode := false
	split := mode == "-s"
	decodeOutPath := ""
	for _, a := range options {
		switch a {
		case "bw":
			bwmode = true
		default:
			if parseDecodeTuning(a) {
				continue
			}
			if strings.EqualFold(filepath.Ext(a), ".png") {
				decodeOutPath = a
			}
		}
	}
	outPath := base + ".babe"
	encoder, err := newCLIEncoder(split, mode == "-t")
	if err == nil {
		// Split: textured leaves (two-tone masks of one- and two-pixel
		// cells), no 1:2:1 splits, the means blended along the quality
		// scale (bsp_blend.go).
		encoder.BTCLeaves, encoder.BTCFine, encoder.Fast = true, true, true
		encoder.Blend = split
	}
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	if err := encodeToBabe(encoder, inputPath, outPath, quality, bwmode); err != nil {
		fmt.Fprintln(os.Stderr, "encode error:", err)
		os.Exit(1)
	}
	if decodeOutPath != "" {
		if err := decodeBabe(outPath, decodeOutPath, false, false); err != nil {
			fmt.Fprintln(os.Stderr, "decode error:", err)
			os.Exit(1)
		}
	}
}

func validateCLIFlags(args []string, decoding bool) error {
	for _, arg := range args {
		if !strings.HasPrefix(arg, "-") {
			continue
		}
		if strings.HasPrefix(arg, "-runs=") || strings.HasPrefix(arg, "-cpuprof=") || (decoding && arg == "-postfilter") {
			continue
		}
		return fmt.Errorf("unknown option %q", arg)
	}
	return nil
}

// newCLIEncoder makes the encoder of the mode: split, text or block.
func newCLIEncoder(split, text bool) (*Encoder, error) {
	encoder := NewEncoder()
	switch {
	case split:
		encoder.Mode = babe.ModeSplit
	case text:
		encoder.Mode = babe.ModeText
	}
	return encoder, nil
}

func encodeToBabe(encoder *Encoder, inPath, outPath string, quality int, bwmode bool) error {
	info, err := os.Stat(inPath)
	if err != nil {
		return err
	}
	inSize := info.Size()

	in, err := os.Open(inPath)
	if err != nil {
		return err
	}
	defer in.Close()

	img, _, err := image.Decode(in)
	if err != nil {
		return err
	}

	var enc []byte
	finish := time.Duration(math.MaxInt64)
	if cliCPUProf != "" {
		f, err := os.Create(cliCPUProf)
		if err != nil {
			return err
		}
		defer f.Close()
		if err := pprof.StartCPUProfile(f); err != nil {
			return err
		}
		defer pprof.StopCPUProfile()
	}
	for range cliRuns {
		start := time.Now()
		enc, err = encoder.Encode(img, quality, bwmode)
		if err != nil {
			return err
		}
		finish = min(finish, time.Since(start))
	}

	out, err := os.Create(outPath)
	if err != nil {
		return err
	}
	defer out.Close()

	if _, err := out.Write(enc); err != nil {
		return err
	}

	encSize := int64(len(enc))
	ratio := float64(encSize) / float64(inSize)

	formatSize := func(size int64) string {
		if size < 1024*1024 {
			return fmt.Sprintf("%.2f KB", float64(size)/1024)
		}
		return fmt.Sprintf("%.2f MB", float64(size)/(1024*1024))
	}

	fmt.Printf("%s (%s) → %s (%s)\n",
		inPath,
		formatSize(inSize),
		outPath,
		formatSize(encSize),
	)
	fmt.Printf("quality=%d, ratio=%.3f, time=%s\n",
		quality,
		ratio,
		finish,
	)

	return nil
}

// -runs=N (measurements): encode and decode N times in the process,
// timing the fastest (the first run pays the cold start).
var cliRuns = 1

// -cpuprof=FILE (measurements): a CPU profile of the encoding runs.
var cliCPUProf string

// parseDecodeTuning reads -cpuprof=FILE and -runs=N.
func parseDecodeTuning(a string) bool {
	if v, ok := strings.CutPrefix(a, "-cpuprof="); ok {
		cliCPUProf = v
		return true
	}
	if v, ok := strings.CutPrefix(a, "-runs="); ok {
		cliRuns, _ = strconv.Atoi(v)
		cliRuns = max(1, cliRuns)
		return true
	}
	return false
}

func decodeBabe(inPath, outPath string, splitChannels, postfilter bool) error {
	pngEncoder := png.Encoder{CompressionLevel: png.DefaultCompression}

	in, err := os.Open(inPath)
	if err != nil {
		return err
	}
	defer in.Close()

	compData, err := io.ReadAll(in)
	if err != nil {
		return err
	}

	compSize := len(compData)

	var dec *image.RGBA
	finish := time.Duration(math.MaxInt64)
	if cliCPUProf != "" {
		f, err := os.Create(cliCPUProf + ".dec")
		if err != nil {
			return err
		}
		defer f.Close()
		if err := pprof.StartCPUProfile(f); err != nil {
			return err
		}
		defer pprof.StopCPUProfile()
	}
	for range cliRuns {
		start := time.Now()
		decoder := NewDecoder()
		dec, err = decoder.Decode(compData, postfilter)
		if err != nil {
			return err
		}
		finish = min(finish, time.Since(start))
	}
	var outImg image.Image = dec

	formatSize := func(size int64) string {
		if size < 1024*1024 {
			return fmt.Sprintf("%.2f KB", float64(size)/1024)
		}
		return fmt.Sprintf("%.2f MB", float64(size)/(1024*1024))
	}

	if !splitChannels {
		out, err := os.Create(outPath)
		if err != nil {
			return err
		}
		defer out.Close()

		if err := pngEncoder.Encode(out, outImg); err != nil {
			return err
		}

		info, err := out.Stat()
		if err != nil {
			return err
		}
		outSize := info.Size()
		ratio := float64(outSize) / float64(compSize)

		fmt.Printf("%s (%s) → %s (%s)\n",
			inPath,
			formatSize(int64(compSize)),
			outPath,
			formatSize(outSize),
		)
		fmt.Printf("ratio=%.3f, time=%s\n",
			ratio,
			finish,
		)

		return nil
	}

	base := strings.TrimSuffix(outPath, filepath.Ext(outPath))
	bounds := dec.Bounds()
	yImg := image.NewGray(bounds)
	cbImg := image.NewGray(bounds)
	crImg := image.NewGray(bounds)

	for y := bounds.Min.Y; y < bounds.Max.Y; y++ {
		for x := bounds.Min.X; x < bounds.Max.X; x++ {
			c := dec.At(x, y)
			yc := color.YCbCrModel.Convert(c).(color.YCbCr)
			yImg.SetGray(x, y, color.Gray{Y: yc.Y})
			cbImg.SetGray(x, y, color.Gray{Y: yc.Cb})
			crImg.SetGray(x, y, color.Gray{Y: yc.Cr})
		}
	}

	yFile, err := os.Create(base + "_Y.png")
	if err != nil {
		return err
	}
	if err := pngEncoder.Encode(yFile, yImg); err != nil {
		yFile.Close()
		return err
	}
	yFile.Close()

	cbFile, err := os.Create(base + "_Cb.png")
	if err != nil {
		return err
	}
	if err := pngEncoder.Encode(cbFile, cbImg); err != nil {
		cbFile.Close()
		return err
	}
	cbFile.Close()

	crFile, err := os.Create(base + "_Cr.png")
	if err != nil {
		return err
	}
	if err := pngEncoder.Encode(crFile, crImg); err != nil {
		crFile.Close()
		return err
	}
	crFile.Close()

	var totalOutSize int64

	info, err := os.Stat(base + "_Y.png")
	if err != nil {
		return err
	}
	totalOutSize += info.Size()

	info, err = os.Stat(base + "_Cb.png")
	if err != nil {
		return err
	}
	totalOutSize += info.Size()

	info, err = os.Stat(base + "_Cr.png")
	if err != nil {
		return err
	}
	totalOutSize += info.Size()

	ratio := float64(totalOutSize) / float64(compSize)

	fmt.Printf("%s (%s) → %s_Y.png,%s_Cb.png,%s_Cr.png (total %s)\n",
		inPath,
		formatSize(int64(compSize)),
		base,
		base,
		base,
		formatSize(totalOutSize),
	)
	fmt.Printf("ratio=%.3f, time=%s\n",
		ratio,
		finish,
	)

	return nil
}
