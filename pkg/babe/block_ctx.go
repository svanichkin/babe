package babe

// Stream methods of the block payload. methodCtxBits: block video's
// macroblock sizes and block types by models carried from picture to
// picture (container.go). methodRetired: a retired method's place in
// block video's atlas list (atlasMethods), refused.
const (
	methodCtxBits = 20
	methodRetired = 21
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
