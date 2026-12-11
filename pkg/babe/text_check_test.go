package babe

// Expected is the frame the encoder believes the decoder shows after its
// last frame: its palette at the indices it sent (checks only, Babe's).
func (e *TextVideoEncoder) Expected(cols, rows int) *TextFrame {
	n := cols * rows
	fc, bc := make([]paletteColor, n), make([]paletteColor, n)
	for i := 0; i < n; i++ {
		f, b := expandPaletteEntry(e.lastPalette[e.sentFg[i]]), expandPaletteEntry(e.lastPalette[e.sentBg[i]])
		fc[i] = paletteColor{byte(f[0]), byte(f[1]), byte(f[2])}
		bc[i] = paletteColor{byte(b[0]), byte(b[1]), byte(b[2])}
	}
	return newTextFrame(e.sentGlyphs, fc, bc, cols, rows)
}
