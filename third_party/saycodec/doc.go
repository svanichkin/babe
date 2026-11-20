// Package codec is the terminal video codec of Say (github.com/svanichkin/say,
// codec/: codec.go, box*.go, rangecoder.go, frames.go), copied here to measure it on
// Babe's images: cells of 4x8 pixels, each a glyph (6 bits) and foreground
// and background indices into a palette of up to 256 colours (Y 6 bits, Cb
// and Cr 5 bits each), range coded. zz_check.go is
// Babe's only (checks only).
package codec
