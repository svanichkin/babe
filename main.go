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

	"github.com/svanichkin/Babe/pkg/babe"
)

// cliUsage lists the command line's variants.
const cliUsage = `Usage:
  babe -s <image> [quality] [decoded.png]   code with Babe split (the error-split tree)
  babe -b <image> [quality] [decoded.png]   code with Babe block (blocks on a grid)
  babe -t <image> [quality] [decoded.png]   code with Babe text (Say's cells: a glyph and two colours)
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
		postfilter, glyphsOnly, vertices := false, false, false
		outPath := base + ".png"
		for _, a := range options {
			switch a {
			case "-postfilter":
				postfilter = true
			case "-glyphs-only":
				glyphsOnly = true
			case "-vertices":
				vertices = true
			default:
				if strings.EqualFold(filepath.Ext(a), ".png") {
					outPath = a
				} else if !parseDecodeTuning(a) {
					parseGrain(a)
				}
			}
		}
		showVertices = vertices
		if err := decodeBabe(inputPath, outPath, false, postfilter, glyphsOnly); err != nil {
			fmt.Fprintln(os.Stderr, "decode error:", err)
			os.Exit(1)
		}
		return
	}
	// Coding: the mode.
	switch mode {
	case "-s":
	case "-b":
		options = append(options, "-cplain")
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
	bwmode, glyphsOnly, thin := false, false, false
	split := mode == "-s"
	// split searches no 1:2:1 splits unless -thin asks for them.
	fast := true
	vertices := false
	minSide := 0
	curvesLevel := 0
	curveCells := 0
	stats := false
	curveOuter := false
	curveLost := 0.0
	curveLuma := false
	curveMin, curveCalm := 0.0, 0.0
	curveBudget := 0
	blendCurves := false
	var hybBlocks [2]int
	nohmask := false
	curveW := 0.0
	curveWL := 0
	hybrid := false
	cchroma := false
	cctx := false
	cmask := false
	cpred := false
	cglyph := false
	ctext := 0.0
	cchromaq := 0
	ctextdirect := false
	cplain := false
	h2ctx := false
	nohcchroma := false
	noblend := false
	segment := false
	noBTC := false
	noBTCFine := false
	cellMapOut := ""
	hybShare := 0.0
	palTest := false
	screenTol := 0
	textNN := false
	noTextNN := false
	textNNThreshold := 0
	var hybHF [4]float64
	denoise := 0.0
	hmask := false
	hcchroma := false
	hcompact := false
	csolid := 0.0
	grain := false
	decodeOutPath := ""
	for _, a := range options {
		switch a {
		case "-thin":
			// Ternary splits across sides of 4 need the full search.
			thin, fast = true, false
		case "-textnn":
			textNN = true
		case "-notextnn":
			noTextNN = true
		case "-vertices":
			vertices = true
		case "-glyphs-only":
			glyphsOnly = true
		case "bw":
			bwmode = true
		default:
			if value, ok := strings.CutPrefix(a, "-textnn="); ok {
				threshold, err := strconv.Atoi(value)
				if err != nil || threshold < 1 || threshold > 255 {
					fmt.Fprintln(os.Stderr, "-textnn threshold must be between 1 and 255")
					os.Exit(1)
				}
				textNN, textNNThreshold = true, threshold
				continue
			}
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
			if a == "-nohmask" {
				nohmask = true
				continue
			}
			if a == "-stats" {
				stats = true
				continue
			}
			if a == "-curveout" {
				curveOuter = true
				continue
			}
			if v, ok := strings.CutPrefix(a, "-curvemin="); ok {
				curveMin, _ = strconv.ParseFloat(v, 64)
				continue
			}
			if v, ok := strings.CutPrefix(a, "-curvecalm="); ok {
				curveCalm, _ = strconv.ParseFloat(v, 64)
				continue
			}
			if a == "-curves" {
				blendCurves = true
				continue
			}
			if v, ok := strings.CutPrefix(a, "-curvebudget="); ok {
				curveBudget, _ = strconv.Atoi(v)
				continue
			}
			if a == "-curveluma" {
				curveLuma = true
				continue
			}
			if v, ok := strings.CutPrefix(a, "-curvelost="); ok {
				curveLost, _ = strconv.ParseFloat(v, 64)
				continue
			}
			if a == "-hmask" {
				hmask = true
				continue
			}
			if a == "-denoise" || strings.HasPrefix(a, "-denoise=") {
				denoise = 2
				if v, ok := strings.CutPrefix(a, "-denoise="); ok {
					denoise, _ = strconv.ParseFloat(v, 64)
				}
				continue
			}
			if v, ok := strings.CutPrefix(a, "-hybhf="); ok {
				for i, f := range strings.Split(v, ",") {
					if i < 4 {
						hybHF[i], _ = strconv.ParseFloat(f, 64)
					}
				}
				if hybHF[2] == 0 {
					hybHF[2] = 1
				}
				continue
			}
			if v, ok := strings.CutPrefix(a, "-hybshare="); ok {
				hybShare, _ = strconv.ParseFloat(v, 64)
				continue
			}
			if v, ok := strings.CutPrefix(a, "-cellmap="); ok {
				cellMapOut = v
				continue
			}
			if v, ok := strings.CutPrefix(a, "-screen="); ok {
				// -screen=T or -screen=TY,TC (luma, chroma).
				f := strings.Split(v, ",")
				y, _ := strconv.Atoi(f[0])
				c := y
				if len(f) > 1 {
					c, _ = strconv.Atoi(f[1])
				}
				screenTol = (min(255, max(0, y)) | min(255, max(0, c))<<8) + 1
				continue
			}
			if a == "-paltest" {
				palTest = true
				continue
			}
			if a == "-nobtcfine" {
				noBTCFine = true
				continue
			}
			if a == "-nobtc" {
				noBTC = true
				continue
			}
			if a == "-segment" {
				segment = true
				continue
			}
			if a == "-noblend" {
				noblend = true
				continue
			}
			if a == "-nohcchroma" {
				nohcchroma = true
				continue
			}
			if a == "-h2ctx" {
				h2ctx = true
				continue
			}
			if a == "-cpred" {
				cpred = true
				continue
			}
			if a == "-cglyph" {
				cglyph = true
				continue
			}
			if v, ok := strings.CutPrefix(a, "-ctext="); ok {
				ctext, _ = strconv.ParseFloat(v, 64)
				continue
			}
			if a == "-ctextdirect" {
				ctextdirect = true
				continue
			}
			if a == "-cplain" {
				cplain = true
				continue
			}
			if v, ok := strings.CutPrefix(a, "-cchromaq="); ok {
				cchromaq, _ = strconv.Atoi(v)
				continue
			}
			if a == "-cmask" {
				cmask = true
				continue
			}
			if a == "-cctx" {
				cctx = true
				continue
			}
			if v, ok := strings.CutPrefix(a, "-csolid="); ok {
				csolid, _ = strconv.ParseFloat(v, 64)
				continue
			}
			if v, ok := strings.CutPrefix(a, "-hblock="); ok {
				// M[:S]: the glyph layer's macroblock and small block sides.
				ms, ss, _ := strings.Cut(v, ":")
				m, _ := strconv.Atoi(ms)
				s := m
				if ss != "" {
					s, _ = strconv.Atoi(ss)
				}
				if !ValidHybridBlocks(m, s) {
					fmt.Fprintln(os.Stderr, "-hblock: M of 2, 4 or 8, S dividing it")
					os.Exit(1)
				}
				hybBlocks = [2]int{m, s}
				continue
			}
			if v, ok := strings.CutPrefix(a, "-curvew="); ok {
				// W[:L]: the weight and the curves' level (default 4).
				ws, ls, _ := strings.Cut(v, ":")
				curveW, _ = strconv.ParseFloat(ws, 64)
				curveWL, _ = strconv.Atoi(ls)
				continue
			}
			if v, ok := strings.CutPrefix(a, "-curvecells="); ok {
				curveCells, _ = strconv.Atoi(v)
				continue
			}
			if parseDecodeTuning(a) {
				continue
			}
			if v, ok := strings.CutPrefix(a, "-curves="); ok {
				curvesLevel, _ = strconv.Atoi(v)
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
	// split marks the screen cells by the text network (below q93) unless
	// -notextnn asks for the cell rules alone.
	if split && !noTextNN {
		textNN = true
	}
	if noTextNN {
		textNN = false
	}
	if textNN && !split {
		fmt.Fprintln(os.Stderr, "-textnn requires -s")
		os.Exit(1)
	}
	outPath := base + ".babe"
	encoder, err := newCLIEncoder(split, mode == "-t")
	if err == nil {
		// BSM4 codes luma and chroma as error-split trees of filled blocks,
		// drawn as gradients between their vertices.
		encoder.LumaSplit = split
		encoder.ChromaSplit = split
		// Chroma is coded in the luma tree: one pass, three values per leaf.
		encoder.JointSplit = split
		// -thin: also search ternary splits of thin blocks across sides of
		// 4 (one-pixel lines); slower.
		encoder.TernaryThin = thin
		// Textured leaves: two-tone masks of one- and two-pixel cells.
		// -nobtc (measurements): no textured leaves.
		// -nobtcfine (measurements): no one-pixel cells.
		encoder.BTCLeaves, encoder.BTCFine = !noBTC, !noBTC && !noBTCFine
		// No 1:2:1 splits (but with -thin).
		encoder.Fast = fast
		// -minside=N: no luma block side below N (2, 4, 8, 16 or 32).
		encoder.MinSide = minSide
		// -curves=N (experimental, 1 to 4): edges coded as curves.
		encoder.Curves = curvesLevel
		// -curvecells=N (experimental): the cells the edge curves of level N
		// pass through are coded as glyphs (the hybrid's block layer).
		encoder.CurveCells = curveCells
		// -curvew=W (experimental): tree errors on edge curves weigh W times.
		encoder.CurveWeight, encoder.CurveWeightLevel = curveW, curveWL
		// -curveout: only the outer edge curves (for -curves, -curvecells,
		// -curvew).
		encoder.CurveOuter = curveOuter
		// -curvelost=T (experimental): curves only where the decoded image
		// lost at least T levels of the step across the edge.
		encoder.CurveLost = curveLost
		// -curveluma (experimental): curves in luma alone.
		encoder.CurveLuma = curveLuma
		// -curvemin=L, -curvecalm=D (experimental): only curves at least L
		// px long turning at most D degrees per 10 px.
		encoder.CurveMin, encoder.CurveCalm = curveMin, curveCalm
		// -curvebudget=B (experimental): the most valuable curves within B
		// bytes.
		encoder.CurveBudget = curveBudget
		// -hblock=M[:S]: the glyph layer's macroblock and small block sides.
		encoder.HybridBlocks = hybBlocks
		// -hybrid: noisy 8x8 blocks coded as glyphs without the search.
		encoder.Hybrid = hybrid
		// -cchroma (experimental, block mode): one solid value per chroma
		// macroblock.
		encoder.BlockChroma = cchroma
		// -csolid=c (experimental, block mode and -hybrid cells): two-tone luma blocks must
		// save c·step² of squared error per bit.
		encoder.BlockSolidLuma = csolid
		// -cctx (experimental, block mode): context-coded streams.
		encoder.BlockCtx = cctx
		// -cmask (experimental, block mode): context-coded masks.
		encoder.BlockMask = cmask
		// -cpred (experimental, block mode): block values predicted from
		// the decoded pixels around them.
		encoder.BlockPredict = cpred
		// -cglyph (experimental, block mode): two-tone 8x8 blocks as two
		// tiles of Say's glyphs.
		encoder.BlockGlyphs = cglyph
		// -cdown=f (experimental, block mode): coded at 1/f of the size,
		// enlarged back: cells f times larger.
		// -ctext=s (experimental, block mode): one frame of text cells
		// of about 4s x 8s pixels.
		encoder.TextCellScale = ctext
		// -ctextdirect (experimental): Say reads the cells from the picture,
		// nothing resampled.
		encoder.TextDirect = ctextdirect
		// -cchromaq=N (experimental, block mode): the chroma's step and
		// solid threshold of quality N when below the quality.
		encoder.BlockChromaQ = cchromaq
		// The block mode's quality is the ladder (text cells at q0-q42,
		// the block mode's q15-q99 above, steps about even in size);
		// -cplain: the block mode's own scale.
		encoder.BlockLadder = !cplain
		// -h2ctx (experimental): the hybrid's second values context coded.
		encoder.HybridCtxSecond = h2ctx
		// -hybhf=A,B[,P] (experimental): the hybrid's noise threshold from A
		// at q0 to B at q99, curved by P.
		encoder.HybridHF = hybHF
		// -hybshare=P (experimental): the hybrid's share of cells t^P from
		// QS to q99 instead of the noise threshold.
		encoder.HybridShare = hybShare
		// -paltest (measurements): the block cells' colours coded three
		// more ways, sizes on stderr (block/bsm4_paltest.go).
		encoder.PalTest = palTest
		// -screen=T (experimental): screen content all in block cells
		// coded by our cell colour coder within T of the source.
		encoder.ScreenTol = screenTol
		encoder.TextNN, encoder.TextNNThreshold = textNN, textNNThreshold
		// split blends its means along the quality scale (block/
		// bsm4_blend.go); -noblend: the plain modes as before.
		encoder.Blend = split && !noblend
		// -segment (experimental): blocks 256 to 16 for our coder on
		// screens instead of 64x64 tiles (block/bsm4_segment.go).
		encoder.Segment = segment
		// -cellmap=FILE: the cells' kinds and coders as a PNG (block/
		// bsm4_cellmapimg.go).
		encoder.CellMapOut = cellMapOut
		// -hybrid also turns on -hmask (masks of the block cells' blocks of
		// 4 and 8 at half resolution), -hcchroma and -hcompact.
		// -nohmask: full masks even so.
		encoder.HybridHalfMask = (hmask || hybrid || curveCells > 0) && !nohmask
		// -hcchroma (experimental, -hybrid): one chroma value per block
		// macroblock.
		encoder.HybridFlatChroma = (hcchroma || hybrid || curveCells > 0) && !nohcchroma
		// -hcompact (experimental, -hybrid): the cell map and stream lengths
		// coded compactly.
		encoder.HybridCompact = hcompact || hybrid || curveCells > 0
		// -grain (or -grain=X, its strength): film grain; with the blend its
		// grain, fading out by q66, otherwise a grain model at every quality.
		encoder.FilmGrain = grain && !encoder.Blend
		encoder.BlendGrain = grain && encoder.Blend
		// -curves: the blend's edge curves, below q15.
		encoder.BlendCurves = blendCurves
		// -denoise[=k] (experimental, with -grain): the source's noise taken
		// out before coding, the grain laid over every leaf.
		encoder.Denoise = denoise
	}
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	if stats {
		// -stats: what the file holds; sequential, so the counts add up.
		encoder.Parallel = false
		SetStats(true)
	}
	if err := encodeToBabe(encoder, inputPath, outPath, quality, bwmode); err != nil {
		fmt.Fprintln(os.Stderr, "encode error:", err)
		os.Exit(1)
	}
	if stats {
		SetStats(false)
		fmt.Print(StatsReport())
	}
	if decodeOutPath != "" {
		showVertices = vertices
		if err := decodeBabe(outPath, decodeOutPath, false, false, glyphsOnly); err != nil {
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
		if arg == "-glyphs-only" || arg == "-vertices" || arg == "-grain" || strings.HasPrefix(arg, "-grain=") || strings.HasPrefix(arg, "-cblur=") || strings.HasPrefix(arg, "-seam=") || strings.HasPrefix(arg, "-crvit=") || strings.HasPrefix(arg, "-crvband=") || arg == "-nograin" || arg == "-textnearest" || strings.HasPrefix(arg, "-runs=") || strings.HasPrefix(arg, "-cpuprof=") || arg == "-blockmap" || (decoding && arg == "-postfilter") || (!decoding && (arg == "-textnn" || arg == "-notextnn" || strings.HasPrefix(arg, "-textnn=") || arg == "-thin" || arg == "-hybrid" || arg == "-cchroma" || arg == "-cctx" || arg == "-cmask" || arg == "-cpred" || arg == "-cglyph" || strings.HasPrefix(arg, "-ctext=") || strings.HasPrefix(arg, "-cchromaq=") || arg == "-ctextdirect" || arg == "-cplain" || arg == "-h2ctx" || arg == "-nohcchroma" || arg == "-noblend" || arg == "-segment" || arg == "-nobtc" || arg == "-nobtcfine" || arg == "-paltest" || strings.HasPrefix(arg, "-screen=") || strings.HasPrefix(arg, "-cellmap=") || strings.HasPrefix(arg, "-hybhf=") || strings.HasPrefix(arg, "-hybshare=") || arg == "-denoise" || strings.HasPrefix(arg, "-denoise=") || arg == "-hmask" || arg == "-nohmask" || arg == "-stats" || arg == "-curveout" || arg == "-curveluma" || arg == "-hcchroma" || arg == "-hcompact" || strings.HasPrefix(arg, "-csolid=") || strings.HasPrefix(arg, "-minside=") || arg == "-curves" || strings.HasPrefix(arg, "-curves=") || strings.HasPrefix(arg, "-curvelost=") || strings.HasPrefix(arg, "-curvemin=") || strings.HasPrefix(arg, "-curvebudget=") || strings.HasPrefix(arg, "-curvecalm=") || strings.HasPrefix(arg, "-curvecells=") || strings.HasPrefix(arg, "-curvew=") || strings.HasPrefix(arg, "-hblock="))) {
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

// -cblur=N and -seam=N tune the decoding of split images: the radius of
// the chroma blur (0 by the level step, the default; -1 none) and the
// largest step smoothed as a seam around textured leaves and block cells
// (0 the default, four level steps up to 64; -1 none).
var cliChromaBlur, cliSeam, cliCurveIter, cliCurveBand int

// -nograin (measurements): the decoder lays no film grain, the file is the
// same. -runs=N (measurements): encode and decode N times in the process,
// timing the fastest (the first run pays the cold start).
var cliNoGrain bool

// -textnearest (experimental): text cells drawn by the nearest cell pixel.
var cliTextNearest bool
var cliRuns = 1

// -cpuprof=FILE (measurements): a CPU profile of the encoding runs.
var cliCPUProf string

// -blockmap: the decoded PNG is the image enlarged with its coded blocks
// framed by coder (block/bsm4_blockmap.go).
var cliBlockMap bool

// parseDecodeTuning reads -cblur=N and -seam=N.
func parseDecodeTuning(a string) bool {
	if a == "-nograin" {
		cliNoGrain = true
		return true
	}
	if a == "-textnearest" {
		cliTextNearest = true
		return true
	}
	if a == "-blockmap" {
		cliBlockMap = true
		return true
	}
	if v, ok := strings.CutPrefix(a, "-cpuprof="); ok {
		cliCPUProf = v
		return true
	}
	if v, ok := strings.CutPrefix(a, "-runs="); ok {
		cliRuns, _ = strconv.Atoi(v)
		cliRuns = max(1, cliRuns)
		return true
	}
	if v, ok := strings.CutPrefix(a, "-cblur="); ok {
		cliChromaBlur, _ = strconv.Atoi(v)
		return true
	}
	if v, ok := strings.CutPrefix(a, "-seam="); ok {
		cliSeam, _ = strconv.Atoi(v)
		return true
	}
	if v, ok := strings.CutPrefix(a, "-crvit="); ok {
		cliCurveIter, _ = strconv.Atoi(v)
		return true
	}
	if v, ok := strings.CutPrefix(a, "-crvband="); ok {
		cliCurveBand, _ = strconv.Atoi(v)
		return true
	}
	return false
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

func decodeBabe(inPath, outPath string, splitChannels, postfilter, glyphsOnly bool) error {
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
	var blockMapImg *image.RGBA
	for range cliRuns {
		start := time.Now()
		decoder := NewDecoder()
		decoder.GlyphsOnly = glyphsOnly
		decoder.ChromaBlur, decoder.Seam = cliChromaBlur, cliSeam
		decoder.CurveIter, decoder.CurveBand = cliCurveIter, cliCurveBand
		decoder.ShowVertices = showVertices
		decoder.NoGrain = cliNoGrain
		decoder.TextNearest = cliTextNearest
		decoder.BlockMap = cliBlockMap
		dec, err = decoder.Decode(compData, postfilter)
		if err != nil {
			return err
		}
		blockMapImg = decoder.BlockMapImg
		finish = min(finish, time.Since(start))
	}
	var outImg image.Image = dec
	if blockMapImg != nil {
		outImg = blockMapImg
	}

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
