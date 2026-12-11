package babe

// Stream methods of the block payload. methodCtxBits: block video's
// macroblock sizes and block types by models carried from picture to
// picture (container.go). methodCtxDelta and methodCtxMask (the retired
// Encoder.BlockCtx and BlockMask) keep their numbers: block video's atlas
// lists the methods by them; payloads using them are refused.
const (
	methodCtxBits  = 20
	methodCtxDelta = 21
	methodCtxMask  = 22
	methodPalette  = 24 // the retired cell palettes
)

// deltaCtx is the context of a delta: the magnitude class of the one before.
func deltaCtx(prev int) int {
	switch {
	case prev == 0:
		return 0
	case prev < 4:
		return 1
	case prev < 16:
		return 2
	}
	return 3
}
