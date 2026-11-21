// Package bt holds what the tests' tools share: the encoder as the CLI's
// -smooth sets it and PNG loading.
package bt

import (
	"image"
	"image/draw"
	"image/png"
	"os"

	"github.com/svanichkin/Babe/classic"
)

// Enc returns an encoder set as -smooth.
func Enc() *classic.Encoder {
	e := classic.NewEncoder()
	e.ClassicLadder = true
	e.SparseCorners, e.LargeGradients, e.CornerMinSize = true, true, 5
	e.GlyphDownscaleAuto, e.PatternLines = true, true
	e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
	e.Fast, e.BTCLeaves, e.BTCFine = true, true, true
	e.TextNN, e.Blend = true, true
	return e
}

// Dec returns a decoder set as -smooth.
func Dec() *classic.Decoder {
	d := classic.NewDecoder()
	d.Smooth = true
	return d
}

// Load reads the PNG p as RGBA.
func Load(p string) *image.RGBA {
	f, err := os.Open(p)
	if err != nil {
		panic(err)
	}
	im, err := png.Decode(f)
	f.Close()
	if err != nil {
		panic(err)
	}
	r := image.NewRGBA(image.Rect(0, 0, im.Bounds().Dx(), im.Bounds().Dy()))
	draw.Draw(r, r.Rect, im, im.Bounds().Min, draw.Src)
	return r
}
