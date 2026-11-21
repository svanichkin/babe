// Package bt holds what the tests' tools share: the encoder as the CLI's
// split sets it and PNG loading.
package bt

import (
	"image"
	"image/draw"
	"image/png"
	"os"

	"github.com/svanichkin/Babe/pkg/babe"
)

// Enc returns an encoder set as split.
func Enc() *babe.Encoder {
	e := babe.NewEncoder()
	e.BlockLadder = true
	e.Mode = babe.ModeSplit
	e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
	e.Fast, e.BTCLeaves, e.BTCFine = true, true, true
	e.TextNN, e.Blend = true, true
	return e
}

// Dec returns a decoder set as split.
func Dec() *babe.Decoder {
	d := babe.NewDecoder()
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
