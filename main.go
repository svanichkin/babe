package main

import (
	"fmt"
	"image"
	"image/color"
	_ "image/gif"
	_ "image/jpeg"
	"image/png"
	"io"
	"os"
	"path/filepath"
	"regexp"
	"strconv"
	"strings"
	"time"
)

func main() {
	if len(os.Args) < 2 {
		fmt.Fprint(os.Stderr, "Usage:\n  babe <input-image> [quality] [bw] [-smooth [-thin] [-hybrid] [-minside=N] [-bsm3|-bsm2] [-optimize none|nolines|lines|8_4 4_2 ...]] [-glyphs-only] [-vertices] [-grain[=X]] [decoded.png]\n  babe <input.babe> [-smooth] [-glyphs-only] [-vertices] [-grain=X] [-postfilter]\n")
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
		postfilter, glyphsOnly, smooth, vertices := false, false, false, false
		for _, a := range options {
			switch a {
			case "-postfilter":
				postfilter = true
			case "-glyphs-only":
				glyphsOnly = true
			case "-smooth":
				smooth = true
			case "-vertices":
				vertices = true
			default:
				parseGrain(a)
			}
		}
		showVertices = vertices
		if err := decodeBabe(inputPath, base+".png", false, postfilter, glyphsOnly, smooth); err != nil {
			fmt.Fprintln(os.Stderr, "decode error:", err)
			os.Exit(1)
		}
		return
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
	bwmode, glyphsOnly, smooth, bsm2, bsm3, thin := false, false, false, false, false, false
	// -smooth searches no 1:2:1 splits unless -thin asks for them.
	fast := true
	vertices := false
	minSide := 0
	hybrid := false
	cchroma := false
	cctx := false
	hmask := false
	hcchroma := false
	hcompact := false
	cx, cxmask, cxpred := false, false, false
	csolid := 0.0
	grain := false
	decodeOutPath := ""
	var downscale []string
	optimizing := false
	for _, a := range options {
		if optimizing && (optimizeSpec.MatchString(a) || a == "none" || a == "lines" || a == "nolines") {
			downscale = append(downscale, a)
			continue
		}
		optimizing = false
		switch a {
		case "-optimize":
			optimizing = true
		case "-smooth":
			smooth = true
		case "-thin":
			// Ternary splits across sides of 4 need the full search.
			thin, fast = true, false
		case "-bsm2":
			bsm2 = true
		case "-bsm3":
			bsm3 = true
		case "-vertices":
			vertices = true
		case "-glyphs-only":
			glyphsOnly = true
		case "bw":
			bwmode = true
		default:
			if a == "-grain" || parseGrain(a) {
				grain = true
				continue
			}
			if a == "-hybrid" {
				hybrid = true
				continue
			}
			if a == "-cchroma" {
				cchroma = true
				continue
			}
			if a == "-hcompact" {
				hcompact = true
				continue
			}
			if a == "-hcchroma" {
				hcchroma = true
				continue
			}
			if a == "-hmask" {
				hmask = true
				continue
			}
			if a == "-cctx" {
				cctx = true
				continue
			}
			if a == "-cx" || a == "-cxmask" || a == "-cxpred" {
				cx = true
				cxmask = cxmask || a == "-cxmask"
				cxpred = cxpred || a == "-cxpred"
				continue
			}
			if v, ok := strings.CutPrefix(a, "-csolid="); ok {
				csolid, _ = strconv.ParseFloat(v, 64)
				continue
			}
			if v, ok := strings.CutPrefix(a, "-minside="); ok {
				minSide, _ = strconv.Atoi(v)
				continue
			}
			if strings.EqualFold(filepath.Ext(a), ".png") {
				decodeOutPath = a
			}
		}
	}
	outPath := base + ".babe"
	encoder, err := newCLIEncoder(smooth, bsm2, bsm3, downscale)
	if err == nil {
		// BSM4 codes luma and chroma as error-split trees of filled blocks,
		// drawn as gradients between their vertices.
		encoder.LumaSplit = smooth
		encoder.ChromaSplit = smooth
		// Chroma is coded in the luma tree: one pass, three values per leaf.
		encoder.JointSplit = smooth
		// -thin: also search ternary splits of thin blocks across sides of
		// 4 (one-pixel lines); slower.
		encoder.TernaryThin = thin
		// Textured leaves: two-tone masks of one- and two-pixel cells.
		encoder.BTCLeaves, encoder.BTCFine = true, true
		// No 1:2:1 splits (but with -thin).
		encoder.Fast = fast
		// -minside=N: no luma block side below N (2, 4, 8, 16 or 32).
		encoder.MinSide = minSide
		// -hybrid: noisy 8x8 blocks coded as glyphs without the search.
		encoder.Hybrid = hybrid
		// -cchroma (experimental, classic mode): one solid value per chroma
		// macroblock.
		encoder.ClassicChroma = cchroma
		// -csolid=c (experimental, classic mode and -hybrid cells): two-tone luma blocks must
		// save c·step² of squared error per bit.
		encoder.ClassicSolidLuma = csolid
		// -cctx (experimental, classic mode): context-coded streams.
		encoder.ClassicCtx = cctx
		// -hybrid also turns on -hmask (masks of the classic cells' blocks of
		// 4 and 8 at half resolution), -hcchroma and -hcompact.
		encoder.HybridHalfMask = hmask || hybrid
		// -hcchroma (experimental, -hybrid): one chroma value per classic
		// macroblock.
		encoder.HybridFlatChroma = hcchroma || hybrid
		// -hcompact (experimental, -hybrid): the cell map and stream lengths
		// coded compactly.
		encoder.HybridCompact = hcompact || hybrid
		// -cx (experimental, classic mode): context-coded blocks (BCX1);
		// -cxmask: mask bits in contexts of their neighbours; -cxpred:
		// values against the drawn pixels around the block.
		encoder.ClassicX, encoder.ClassicXMask, encoder.ClassicXPred = cx, cxmask, cxpred
		// -grain (or -grain=X, its strength): code a film grain model.
		encoder.FilmGrain = grain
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
		showVertices = vertices
		if err := decodeBabe(outPath, decodeOutPath, false, false, glyphsOnly, smooth); err != nil {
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
		if arg == "-smooth" || arg == "-glyphs-only" || arg == "-vertices" || arg == "-grain" || strings.HasPrefix(arg, "-grain=") || (decoding && arg == "-postfilter") || (!decoding && (arg == "-optimize" || arg == "-bsm2" || arg == "-bsm3" || arg == "-thin" || arg == "-hybrid" || arg == "-cchroma" || arg == "-cctx" || arg == "-hmask" || arg == "-hcchroma" || arg == "-hcompact" || arg == "-cx" || arg == "-cxmask" || arg == "-cxpred" || strings.HasPrefix(arg, "-csolid=") || strings.HasPrefix(arg, "-minside="))) {
			continue
		}
		return fmt.Errorf("unknown option %q", arg)
	}
	return nil
}

// optimizeSpec is one -optimize argument: N_M stores N x N glyph masks as
// M x M; N_M@E only when their fg/bg boundary is at most E pixel edges long.
// "none" keeps full masks without lines, "nolines" only drops lines and
// "lines" adds them to explicit sizes. Without -optimize, -smooth chooses a
// mask size or a straight boundary per glyph.
var optimizeSpec = regexp.MustCompile(`^(\d+)_(\d+)(?:@(\d+))?$`)

// newCLIEncoder configures the encoder. -smooth writes BSM4; -bsm3 selects
// BSM3 and -bsm2 the earlier BSM2 container, where -optimize applies.
func newCLIEncoder(smooth, bsm2, bsm3 bool, downscale []string) (*Encoder, error) {
	encoder := NewEncoder()
	encoder.SparseCorners = smooth
	encoder.LargeGradients = smooth
	if smooth {
		encoder.CornerMinSize = 5
	}
	if len(downscale) > 0 && !smooth {
		return nil, fmt.Errorf("-optimize requires -smooth")
	}
	if (bsm2 || bsm3) && !smooth {
		return nil, fmt.Errorf("-bsm2 and -bsm3 require -smooth")
	}
	if bsm2 && bsm3 {
		return nil, fmt.Errorf("choose one of -bsm2 and -bsm3")
	}
	encoder.LegacyBSM2, encoder.BSM3 = bsm2, bsm3
	// -smooth picks a mask size or a line per glyph unless -optimize sets it.
	encoder.GlyphDownscaleAuto = smooth
	encoder.PatternLines = smooth
	for _, spec := range downscale {
		switch spec {
		case "none":
			encoder.GlyphDownscaleAuto, encoder.PatternLines = false, false
			continue
		case "nolines":
			encoder.PatternLines = false
			continue
		case "lines":
			encoder.PatternLines = true
			continue
		}
		m := optimizeSpec.FindStringSubmatch(spec)
		n, _ := strconv.Atoi(m[1])
		low, _ := strconv.Atoi(m[2])
		if n == 16 {
			return nil, fmt.Errorf("-optimize %s: -smooth has no 16x16 glyphs (glyphs are 8x8 and 4x4; 16 and larger areas are gradients)", spec)
		}
		if !(n == 8 && (low == 4 || low == 2) || n == 4 && low == 2) {
			return nil, fmt.Errorf("-optimize %s: supported are 8_4, 8_2 and 4_2", spec)
		}
		encoder.GlyphDownscale[n] = uint8(low)
		if m[3] != "" {
			edge, _ := strconv.Atoi(m[3])
			if edge < 1 {
				return nil, fmt.Errorf("-optimize %s: boundary limit must be positive", spec)
			}
			encoder.GlyphDownscaleEdge[n] = edge
		}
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

	start := time.Now()
	enc, err := encoder.Encode(img, quality, bwmode)
	if err != nil {
		return err
	}
	finish := time.Since(start)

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

// showVertices marks the error-split luma junctions in green when decoding.
var showVertices bool

// parseGrain reads -grain=X, the decoded film grain's strength (temporary).
func parseGrain(a string) bool {
	v, ok := strings.CutPrefix(a, "-grain=")
	if !ok {
		return false
	}
	f, err := strconv.ParseFloat(v, 64)
	if err != nil || f < 0 {
		return false
	}
	SetFilmGrain(max(f, 1e-9))
	return true
}

func decodeBabe(inPath, outPath string, splitChannels, postfilter, glyphsOnly, smooth bool) error {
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

	start := time.Now()
	decoder := NewDecoder()
	decoder.GlyphsOnly = glyphsOnly
	decoder.Smooth = smooth
	decoder.ShowVertices = showVertices
	dec, err := decoder.Decode(compData, postfilter)
	if err != nil {
		return err
	}
	finish := time.Since(start)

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

		if err := pngEncoder.Encode(out, dec); err != nil {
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
