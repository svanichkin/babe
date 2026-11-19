package classic

// ClassicKnobs are the classic mode's parameters at one quality: what its
// scale sets (classicScale), or what Encoder.ClassicKnobs sets by hand
// (measurements: cmd/classicscale).
type ClassicKnobs struct {
	Macro       int   // macroblock side: 8, 4 or 2 (the small blocks half of it)
	YStep       int   // luma quantization step, 1-32
	CStep       int   // chroma quantization step, 1-32
	Spread      int32 // level spread (8.8) below which a macroblock is coded whole
	LumaSmooth  int   // 2x2 luma blocks within this range averaged first (0: none)
	ChromaSolid int   // chroma solid threshold (8.8 fixed point, 256: all solid)
}

// legacyKnobs are the classic mode's parameters at quality q (0-99) by its
// first empirical curve (profileForQuality), as the smooth and hybrid
// modes still take them.
func legacyKnobs(q int) ClassicKnobs {
	fp := profileForQuality(q)
	k := ClassicKnobs{Macro: 8, Spread: allowedMacroSpreadForQuality(q)}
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

// classicScale is the classic mode's parameters at quality q (0-99):
// classicScaleTable (scale_table.go).
func classicScale(q int) ClassicKnobs {
	return classicScaleTable[max(0, min(99, q))]
}

// classicSpread is the macroblock spread of the picture being coded by
// the classic scale (-1: by the quality, as the smooth and hybrid modes).
var classicSpread int32 = -1
