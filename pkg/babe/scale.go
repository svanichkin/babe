package babe

// BlockKnobs are the block mode's parameters at one quality: what its
// scale sets (blockScale), or what Encoder.BlockKnobs sets by hand
// (measurements: cmd/blockscale).
type BlockKnobs struct {
	Macro       int   // macroblock side: 8, 4 or 2 (the small blocks half of it)
	YStep       int   // luma quantization step, 1-32
	CStep       int   // chroma quantization step, 1-32
	Spread      int32 // level spread (8.8) below which a macroblock is coded whole
	LumaSmooth  int   // 2x2 luma blocks within this range averaged first (0: none)
	ChromaSolid int   // chroma solid threshold (8.8 fixed point, 256: all solid)
}

// legacyKnobs are the block mode's parameters at quality q (0-99) by its
// first empirical curve (profileForQuality), as the smooth and hybrid
// modes still take them.
func legacyKnobs(q int) BlockKnobs {
	fp := profileForQuality(q)
	k := BlockKnobs{Macro: 8, Spread: allowedMacroSpreadForQuality(q)}
	switch {
	case fp >= 75*256:
		k.Macro = 2
	case fp >= 40*256:
		k.Macro = 4
	}
	k.YStep, k.CStep = quantStepsForQuality(q)
	if q == 0 {
		k.Spread = 256 * 256
	}
	if fp < 35*256 {
		rem := 35*256 - fp
		k.LumaSmooth = int(int64(rem) * int64(rem) * 255 / (35 * 35 * 256 * 256))
	}
	k.ChromaSolid = max(0, (40*256-fp)/40)
	return k
}

// blockScale is the block mode's parameters at quality q (0-99):
// blockScaleTable (scale_table.go).
func blockScale(q int) BlockKnobs {
	return blockScaleTable[max(0, min(99, q))]
}

// scaleSpread is the macroblock spread of the picture being coded by
// the block scale (-1: by the quality, as the split and hybrid modes).
var scaleSpread int32 = -1
