package babe

import (
	"encoding/binary"
	"math"
	"runtime"
	"sync"
)

// Encoder-side search for BSP1: per tile, each node's best leaf is compared
// with splitting it, by squared error plus lambda times estimated bits.

// bspLambda maps quality to lambda: lambda = A * 2^(-q/B).
var bspLambdaA, bspLambdaB = 1500.0, 8.0

type bspParams struct {
	step, gstep   int
	lambda        float64
	maxDiff       float64 // error-split luma only
	optimizeSplit bool
	splitRate     float64
	quality       int
}

func bspParamsFor(q int, channel int) bspParams {
	ys, cs := quantStepsForQuality(q)
	step := ys
	if channel != 0 {
		step = cs
	}
	return bspParams{step: step, gstep: max(1, step/4), lambda: bspLambdaA * math.Pow(2, -float64(q)/bspLambdaB)}
}

// encodeBSP encodes the extracted planes as BSP1.
func (e *Encoder) encodeBSP(w, h, quality int, color bool) ([]byte, error) {
	if e.Blend {
		defer e.applyBlend(quality)()
		if quality >= 100 {
			// Lossless: our cells take everything; the tree at its top.
			e.lossless = true
			defer func() { e.lossless = false }()
		}
		quality = min(99, blendTreeQ(quality))
	}
	// BSP1 extends the low end of the scale (see bspQuality): sq drives
	// the split thresholds, qi the level steps.
	sq := bspQuality(quality)
	qi := int(math.Round(max(0, sq)))
	e.bspHyb = nil
	if e.blendGrain && e.isScreen(e.yPlane[:w*h], w, h) {
		// The blend's grain: none on screen content.
		e.FilmGrain = false
	}
	var flags byte
	if color {
		flags |= 1
	}
	// Luma an error-split tree (bit 3), with colour Cb and Cr in it (bits
	// 4 and 6: the joint tree); bit 5 the current split decisions.
	flags |= 8
	if color {
		flags |= 16 | 64
	}
	if !e.LegacySplit {
		flags |= 32
	}
	var hsteps [3]int
	for c := 0; c < 3; c++ {
		p := bspParamsFor(qi, c)
		hsteps[c] = p.step
		if bspSplitChan(flags, c) {
			hsteps[c] = bspSplitStepFor(p.step, c)
		}
	}
	bands := bspBands(w, h)
	// A single BSP1 layer chooses its bands after planning, by its
	// expected size (see bspCodeLayer).
	autoBands := flags&32 != 0 && bspParallelPlan
	var chans [3]*bspChannel
	var streams [][]byte
	// A single band codes every layer into one stream, saving the stream
	// ends and lengths that matter in small files.
	var shared *ctxEncoder
	if bands == 1 && !autoBands {
		shared = newCtxEncoder(nil)
	}
	// params returns the parameters of channel slot c.
	params := func(c int) bspParams {
		k := c % 3
		p := bspParamsFor(qi, k)
		if bspSplitChan(flags, k) {
			p.gstep = bspSplitStepFor(p.step, k)
			p.step = p.gstep
			p.lambda = bspSplitThresholdF(sq) // the split thresholds
			p.optimizeSplit = flags&32 != 0
			p.quality = quality
			p.splitRate = bspSplitRate * math.Pow(2, -max(0, sq-50)/15)
			p.maxDiff = bspSplitMaxDiffF(sq)
			if p.optimizeSplit && sq < 10 {
				p.maxDiff *= 0.9375 + 0.0625*max(0, sq)/10
			}
			if bspSplitK > 0 {
				// The plan's price of a bit follows the per-pixel limit:
				// K·DA², in squared error.
				p.splitRate = bspSplitK * p.maxDiff * p.maxDiff * math.Pow(2, -max(0, sq-50)/15) / p.lambda
			}
			if k > 0 {
				p.lambda *= bspSplitChroma
				p.maxDiff *= bspSplitChroma
			}
		}
		return p
	}
	var palBytes []byte
	var pals [3]*levelMap
	if bspPalette {
		flags |= 128
		use := paletteChans(flags, hsteps)
		planes := [3][]byte{e.yPlane[:w*h], e.cbPlane[:w*h], e.crPlane[:w*h]}
		any := false
		for k := 0; k < 3; k++ {
			if use[k] {
				off := fitPalettePar(planes[k], hsteps[k], e.Parallel)
				m := newPaletteMap(hsteps[k], off)
				pals[k] = &m
				palBytes = append(palBytes, packPalette(off)...)
				any = true
			}
		}
		if !any {
			flags &^= 128
		}
	}
	for _, c := range bspSlots(flags) {
		k := c % 3
		p := params(c)
		chans[c] = newBSPChannel(w, h, p.step, p.gstep, e.bspChans[c])
		chans[c].setSub(false, w, h)
		e.bspChans[c] = chans[c]
		e.setRef(chans[c], c, w, h)
		if c < 3 && pals[c] != nil {
			chans[c].lv = *pals[c]
		}
		plane := [][]byte{e.yPlane, e.cbPlane, e.crPlane}[k][:w*h]
		var joint []*bspJoint
		if c == 0 && flags&64 != 0 {
			// Joint chroma: Cb and Cr are coded in the luma tree.
			for k := 1; k <= 2; k++ {
				pk := params(k)
				half := halfChromaFor(params(1).gstep, e.Ref[1], w, h)
				cw, chh := chromaDims(w, h, half)
				chans[k] = newBSPChannel(cw, chh, pk.step, pk.gstep, e.bspChans[k])
				chans[k].setSub(half, w, h)
				e.bspChans[k] = chans[k]
				e.setRef(chans[k], k, w, h)
				if pals[k] != nil {
					chans[k].lv = *pals[k]
				}
				src := [][]byte{e.cbPlane, e.crPlane}[k-1][:w*h]
				e.bspSmooth[k] = grow(e.bspSmooth[k], w*h)
				smooth := e.bspSmooth[k][:w*h]
				boxSmoothPar(src, w, h, smooth, e.Parallel)
				joint = append(joint, &bspJoint{ch: chans[k], src: src, smooth: smooth, splitT: pk.lambda, splitD: pk.maxDiff})
			}
		}
		e.bspLuma = chans[0]
		layer, nb, err := e.bspCodeLayer(plane, w, h, bands, autoBands, p, chans[c], shared, joint)
		bands = nb
		if err != nil {
			return nil, err
		}
		streams = append(streams, layer...)
	}
	if shared != nil {
		streams = [][]byte{shared.finishShort()}
	}
	e.bspRec = e.bspRec[:0]
	for _, ch := range chans[:3] {
		if ch != nil {
			e.bspRec = append(e.bspRec, ch)
		}
	}
	// All stream sizes are known. In hybrid mode growing after appending
	// the block layer would copy almost the entire file once more.
	capacity := bspHeaderSize + len(palBytes) + 4*len(streams)
	capacity += binary.MaxVarintLen64 + len(e.bspHyb)
	for _, stream := range streams {
		capacity += len(stream)
	}
	out := make([]byte, bspHeaderSize, capacity)
	copy(out, splitMagic)
	binary.BigEndian.PutUint32(out[4:], uint32(w))
	binary.BigEndian.PutUint32(out[8:], uint32(h))
	out[12] = flags
	for c := 0; c < 3; c++ {
		p := bspParamsFor(qi, c)
		if bspSplitChan(flags, c) {
			p.gstep = bspSplitStepFor(p.step, c)
		}
		out[13+c], out[16+c] = byte(p.step), byte(p.gstep)
	}
	out[19] = byte(bands)
	out = append(out, palBytes...)
	statSection("header", bspHeaderSize)
	statSection("palettes", len(palBytes))
	// The block layer's length, shifted: its low bit once flagged edge
	// curves (removed), always 0.
	n0 := len(out)
	out = binary.AppendUvarint(out, uint64(len(e.bspHyb))<<1)
	statSection("lengths", len(out)-n0)
	out = append(out, e.bspHyb...)
	if len(e.bspHyb) > 0 {
		statSection("glyph layer (hybrid)", len(e.bspHyb))
	}
	if bands > 1 {
		for _, s := range streams {
			out = binary.BigEndian.AppendUint32(out, uint32(len(s)))
		}
		statSection("lengths", 4*len(streams))
	}
	for _, s := range streams {
		out = append(out, s...)
		statSection("tree streams", len(s))
	}
	binary.BigEndian.PutUint32(out[20:], bspChecksum(out))
	return out, nil
}

// bspTilesPerPlanner is the fewest tiles a concurrent planner gets.
const bspTilesPerPlanner = 4

// bspBandBytes is the expected stream per band when the encoder chooses
// the bands, bspBytesPerNode the bytes per kept plan node it expects
// (0.4-1.2 measured, about 0.6), bspMaxBands their most.
const (
	bspBandBytes    = 8000.0
	bspBytesPerNode = 0.6
	bspMaxBands     = 16
)

// bspCodeLayer chooses the tree of one layer plane, tile by tile, and codes
// it into ch, returning one stream per band.
// With shared (one band only), the layer is coded into shared and no
// streams are returned. With autoBands it chooses the number of bands after
// planning (at least bands); it returns the number used.
func (e *Encoder) bspCodeLayer(plane []byte, w, h, bands int, autoBands bool, p bspParams, ch *bspChannel, shared *ctxEncoder, joint []*bspJoint) ([][]byte, int, error) {
	tilesX, tilesY := (w+bspTile-1)/bspTile, (h+bspTile-1)/bspTile
	e.bspSmooth[0] = grow(e.bspSmooth[0], w*h)
	smooth := e.bspSmooth[0][:w*h]
	boxSmoothPar(plane, w, h, smooth, e.Parallel)
	// Hybrid: the noisy cells are coded first, by the block mode itself;
	// the tree pastes them.
	var masks []uint64
	if ch == e.bspLuma && (e.Hybrid || e.TextNN) {
		var m []uint64
		screenTol, screenCC := -1, false
		// The text network marks the cells below blendTop; from there (the
		// block cells on photos, screens up to lossless at q99) our
		// detector does: its cells stop at the letters, so screens top out
		// about 46 dB with it (GB82-SC q93) against 57.
		nq := p.quality
		if e.hybridQ > 0 {
			nq = e.hybridQ
		}
		useNN := e.TextNN && (!e.Blend || nq < blendTop)
		if e.lossless {
			// split q100: every cell ours, exact.
			screenTol, screenCC = 0, true
			m = allCells(w, h)
		} else if labelForce == 1 {
			// Labelling (TextNNCellCosts): every cell ours, the quality's
			// tolerance.
			hq := p.quality
			if e.hybridQ > 0 {
				hq = e.hybridQ
			}
			t := blendScreenTol(hq)
			screenTol, screenCC = t|t<<8, true
			m = allCells(w, h)
		} else if labelForce == 2 {
			// Labelling: no cells.
		} else if useNN {
			var err error
			m, err = e.neuralTextCells(plane, w, h)
			if err != nil {
				return nil, bands, err
			}
			// The network only marks the cells; our cell colour coder codes
			// them within the tolerance of the quality, as it does the
			// screen tiles (-screen=T sets it; without the blend exact).
			screenCC = true
			screenTol = e.ScreenTol - 1
			if screenTol < 0 {
				screenTol = 0
				if e.Blend {
					hq := p.quality
					if e.hybridQ > 0 {
						hq = e.hybridQ
					}
					t := blendScreenTol(hq)
					screenTol = t | t<<8
				}
			}
		} else if e.Hybrid {
			hq := p.quality
			if e.hybridQ > 0 {
				hq = e.hybridQ
			}
			hf := e.hybridHF
			if e.blendScreen && hq >= blendScreenQS && e.isScreen(plane, w, h) {
				// The blend's cells start at blendTop, on screen content at
				// blendScreenQS.
				hf[3] = blendScreenQS
			}
			// Our cell colour coder over all cells: -screen, or the blend's
			// screen content from blendScreenCC on.
			screenTol = e.ScreenTol - 1
			if screenTol < 0 && e.blendScreen && hq >= blendScreenCC && e.isScreen(plane, w, h) {
				t := blendScreenTol(hq)
				screenTol = t | t<<8
			}
			screenCC = screenTol >= 0 && e.isScreen(plane, w, h)
			if screenCC {
				// The screen-like tiles; photo-like ones stay with the tree.
				if screenTol == 0 {
					// Lossless: every cell, photo-like ones too.
					m = allCells(w, h)
				} else {
					m = e.cells(plane, w, h).tiles(screenTileFlat, screenTileFew)
				}
			} else if qs, sp := hf[3], e.HybridShare; sp != 0 && hf[2] > 0 {
				// The share of the cells, t^|P| on the way from QS to q99;
				// P < 0: the calmest cells first.
				if t := (float64(hq) - qs) / max(1, 99-qs); t > 0 {
					m = hybridMasksShare(plane, smooth, w, h, p.lambda, p.maxDiff, math.Pow(min(1, t), math.Abs(sp)), sp < 0, e.Parallel)
				}
			} else if hf := bspHybridAt(hq, hf); !math.IsInf(hf, 1) {
				m = hybridMasks(plane, smooth, w, h, p.lambda, p.maxDiff, hf, e.Parallel)
			}
		}
		for _, v := range m {
			if v != 0 {
				masks = m
				break
			}
		}
		if e.CellMapOut != "" && e.srcImg != nil {
			if err := writeCellMapPNG(e.CellMapOut, e.srcImg, e.cells(plane, w, h), masks); err != nil {
				return nil, bands, err
			}
		}
		if masks != nil {
			planes, recs := [][]byte{plane}, [][]byte{nil}
			for _, j := range joint {
				planes, recs = append(planes, j.src), append(recs, nil)
			}
			chs := []*bspChannel{ch}
			for _, j := range joint {
				chs = append(chs, j.ch)
			}
			for k, c := range chs {
				recs[k] = c.rec
				if c.sub != 0 {
					c.full = grow(c.full, w*h)
					recs[k] = c.full
				}
			}
			if screenCC {
				if len(recs) == 3 && e.srcImg != nil {
					// In RGB, exact: the colour transform's rounding
					// capped Y, Cb, Cr at ~47.9 dB.
					rgb := rgbPlanes(e.srcImg, w, h)
					out := [][]byte{make([]byte, w*h), make([]byte, w*h), make([]byte, w*h)}
					e.bspHyb = encodeCellColours(masks, rgb[:], out, w, h, screenTol&255, screenTol>>8&255, true, e.lossless, e.Parallel)
					cellsRGBToYCC(out, recs, masks, w, h)
				} else {
					e.bspHyb = encodeCellColours(masks, planes, recs, w, h, screenTol&255, screenTol>>8&255, false, e.lossless, e.Parallel)
				}
			} else {
				e.bspHyb = encodeHybridLayer(masks, planes, recs, w, h, p.quality, e.BlockSolidLuma, e.HybridHalfMask, e.HybridFlatChroma, e.HybridCompact, e.HybridCtxSecond, e.HybridBlocks, e.Parallel)
			}
			for _, c := range chs[1:] {
				if c.sub != 0 {
					downCells(c.rec, c.full, masks, w, h, c.w)
				}
			}
		}
	}
	var fgDone chan struct{}
	if ch == e.bspLuma && e.FilmGrain && bspFilmGrain > 0 {
		var csrc, csm [2][]byte
		for k, j := range joint {
			csrc[k], csm[k] = j.src, j.smooth
		}
		// Estimated beside the planning: the bands need it to start.
		fgDone = make(chan struct{})
		go func() {
			ch.fg = estimateFilmGrain(plane, smooth, csrc, csm, w, h, e.Parallel)
			if e.grainScale > 0 && e.grainScale < 1 {
				scaleGrain(&ch.fg, e.grainScale)
			}
			close(fgDone)
		}()
	}
	// Textured leaves at every quality: each leaf weighs its texture.
	btcOn := e.BTCLeaves && ch == e.bspLuma
	var plans []tilePlan
	var mvLists [][][2]int // video: each tile's shifts of the reference
	// ready[t] closes when tile t is planned: with parallel planning the
	// coding below follows the planners instead of waiting for all tiles.
	var ready []chan struct{}
	// The planners' arenas of kept plans, given back when the layer is
	// coded (this defer runs after the planners have ended: wg.Wait).
	var arenas []*planArena
	var arenasMu sync.Mutex
	defer func() { putPlanArenas(arenas) }()
	var wg sync.WaitGroup
	defer wg.Wait()
	if p.optimizeSplit && bspParallelPlan {
		// Plan every tile concurrently; coding below stays sequential.
		plans = make([]tilePlan, tilesX*tilesY)
		mvLists = make([][][2]int, tilesX*tilesY)
		workers := 1
		if e.Parallel {
			// At least bspTilesPerPlanner tiles a planner: a small frame's
			// tiles (a camera's 352 x 288: 30) on all the cores spent
			// about half the CPU waking and parking threads.
			// On all the cores (the fast ones alone were faster for a
			// small picture, slower for a large one).
			workers = max(1, min(runtime.NumCPU(), len(plans)/bspTilesPerPlanner))
			ready = make([]chan struct{}, len(plans))
			for t := range ready {
				ready[t] = make(chan struct{})
			}
		}
		// The tiles queued up front: the planners take them, no handing
		// over (each hand-over woke a thread).
		next := make(chan int, len(plans))
		work := func() {
			pc := newBSPCoder(&symCoder{}, ch, 0, h)
			pc.src, pc.smooth, pc.splitT, pc.splitD, pc.splitRate = plane, smooth, p.lambda, p.maxDiff, p.splitRate
			pc.optimizeSplit = true
			pc.ternSide8 = !e.TernaryThin
			pc.dirQ = dirQBucket(p.quality)
			pc.dirLimit, pc.dirMinArea = bspDirLimit, bspDirMinArea
			pc.btcOn, pc.btcFine = btcOn, e.BTCFine
			pc.fast = e.Fast
			pc.smallK = smallSplitKAt(p.quality)
			pc.copyOffMin = copyOffMinAt(p.quality)
			if ch == e.bspLuma {
				// As the band flag below (luma only).
				pc.minSide = minSideOf(minSideCode(e.MinSide))
			}
			for _, j := range joint {
				pc.joint = append(pc.joint, j)
			}
			pc.usePlan(getBSPPlan())
			pc.planArena = getPlanArena()
			arenasMu.Lock()
			arenas = append(arenas, pc.planArena)
			arenasMu.Unlock()
			for t := range next {
				tx, ty := (t%tilesX)*bspTile, (t/tilesX)*bspTile
				pc.splitPlan.cur++
				pc.tileX, pc.tileY = tx, ty
				pc.noisyCells = 0
				if masks != nil {
					pc.noisyCells = masks[t]
				}
				pc.preparePlanStats(tx, ty)
				pc.planSplit(tx, ty, bspTile, bspTile, 0, 0)
				plans[t] = pc.keepPlan(tx, ty)
				if len(pc.planMVs) > 0 {
					mvLists[t] = append([][2]int(nil), pc.planMVs...)
				}
				if ready != nil {
					close(ready[t])
				}
			}
			pc.releasePlan()
			pc.releaseModels()
		}
		if e.Parallel {
			for w := 0; w < workers; w++ {
				wg.Add(1)
				go func() {
					defer wg.Done()
					work()
				}()
			}
		}
		feed := func() {
			if autoBands {
				// Every eighth tile first: the sample the bands are
				// chosen by.
				for t := 0; t < len(plans); t += 8 {
					next <- t
				}
				for t := range plans {
					if t%8 != 0 {
						next <- t
					}
				}
			} else {
				// Video: the tiles to plan first, the ones copied whole
				// (Encoder.CopyOnly, next to nothing to do) after, so that
				// no long tile is left to the end.
				stands := func(t int) bool { return t < len(ch.copyOnly) && ch.copyOnly[t] }
				for t := range plans {
					if !stands(t) {
						next <- t
					}
				}
				for t := range plans {
					if stands(t) {
						next <- t
					}
				}
			}
			close(next)
		}
		switch {
		case !e.Parallel:
			feed()
			work()
		case ready != nil:
			feed() // queued: no waiting
		default:
			feed()
			wg.Wait()
		}
	}
	if fgDone != nil {
		<-fgDone
	}
	if autoBands && plans != nil {
		// Bands parse in parallel but each starts its models afresh (about
		// 100 bytes): one band per bspBandBytes of the expected stream,
		// at about bspBytesPerNode per kept plan node, and at least the
		// one per half megapixel that filling the leaves wants. Every
		// eighth tile (planned first) stands for the image, so the coding
		// still follows the planners.
		k, nodes := 0, 0
		for t := 0; t < len(plans); t += 8 {
			if ready != nil {
				<-ready[t]
			}
			k, nodes = k+1, nodes+len(plans[t])
		}
		if ready == nil {
			wg.Wait()
		}
		rows := (h + bspTile - 1) / bspTile
		want := int(float64(nodes) * float64(len(plans)) / float64(k) * bspBytesPerNode / bspBandBytes)
		bands = max(1, min(rows, min(bspMaxBands, max(bands, want))))
	}
	streams := make([][]byte, bands)
	errs := make([]error, bands)
	bandCoders := make([]*bspCoder, bands)
	runParallel(bands, e.Parallel, func(b int) {
		r0, r1 := bspBandRows(h, bands, b)
		enc := shared
		if enc == nil {
			enc = newCtxEncoder(nil)
		}
		cd := newBSPCoder(&symCoder{e: enc}, ch, r0*bspTile, min(h, r1*bspTile))
		cd.keepBlocks = e.splitVideo
		bandCoders[b] = cd
		if ch == e.bspLuma {
			applyPrior(cd.m, ch.lv.step)
			if bspTrainHook != nil {
				defer bspTrainHook(ch.lv.step, cd.m)
			}
		}
		cd.src, cd.smooth, cd.splitT, cd.splitD = plane, smooth, p.lambda, p.maxDiff
		cd.optimizeSplit = p.optimizeSplit
		cd.ternSide8 = !e.TernaryThin
		cd.dirQ = dirQBucket(p.quality)
		cd.dirLimit, cd.dirMinArea = bspDirLimit, bspDirMinArea
		cd.splitRate = p.splitRate
		cd.tilePlans, cd.tileMVLists = plans, mvLists
		cd.grainOn = bspGrain > 0 && ch == e.bspLuma
		for _, j := range joint {
			jc := *j
			jc.lastIdx = jc.ch.lv.kmax / 2
			cd.joint = append(cd.joint, &jc)
		}
		if ch == e.bspLuma {
			// Every band says whether there is grain; the first holds the
			// model.
			cd.fgOn = cd.sc.codeFilmGrainOn(ch.fg.on)
			cd.btcOn = cd.sc.direct(uint32(b2i(btcOn)), 1) != 0
			cd.minSide = minSideOf(cd.sc.direct(minSideCode(e.MinSide), minSideBits))
			cd.noisyMasks = masks
			cd.btcFine = e.BTCFine
			cd.fast = e.Fast
			if cd.fgOn && b == 0 {
				g := ch.fg
				cd.sc.codeFilmGrainParams(&g)
			}
		}
		for ty := r0; ty < r1; ty++ {
			for tx := 0; tx < tilesX; tx++ {
				if ready != nil {
					<-ready[ty*tilesX+tx]
				}
				if err := cd.codeTile(tx*bspTile, ty*bspTile); err != nil {
					errs[b] = err
					return
				}
			}
		}
		cd.releasePlan()
		cd.releaseModels()
		if shared == nil {
			streams[b] = enc.finishShort()
		}
	})
	for _, err := range errs {
		if err != nil {
			return nil, 0, err
		}
	}
	if e.splitVideo {
		// The leaves as the decoder gathers them (unpackBSP): the
		// reference drawn from the coder's planes, not decoded.
		ch.blocks = ch.blocks[:0]
		for _, cd := range bandCoders {
			ch.blocks = append(ch.blocks, cd.blocks...)
		}
		for k := range joint {
			jc := bandCoders[0].joint[k].ch
			jc.blocks = jc.blocks[:0]
			for _, cd := range bandCoders {
				jc.blocks = append(jc.blocks, cd.joint[k].blocks...)
			}
		}
	}
	if shared != nil {
		return nil, bands, nil
	}
	return streams, bands, nil
}

// setRef gives channel slot c the reference plane of a frame of video
// (Encoder.Ref).
func (e *Encoder) setRef(ch *bspChannel, c, w, h int) {
	var ref []byte
	n := ch.w * ch.h
	if c < 3 && len(e.Ref[c]) >= n {
		ref = e.Ref[c]
	}
	ch.startFrame(ref, n, e.refHalf, c == 1 || c == 2)
	if ref != nil && ch.sub != 0 {
		// The planning compares the source with it at the luma's size.
		ch.refUp = grow(ch.refUp, w*h)
		for y := 0; y < h; y++ {
			r, row := ref[(y>>1)*ch.w:], ch.refUp[y*w:y*w+w]
			for x := range row {
				row[x] = r[x>>1]
			}
		}
	}
	ch.copyOnly = nil
	if ref != nil {
		ch.copyOnly = e.CopyOnly
	}
}
