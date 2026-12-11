package main

import (
	"image"

	"github.com/svanichkin/babe/pkg/babe"
)

type Encoder = babe.Encoder
type Decoder = babe.Decoder

func NewEncoder() *Encoder {
	return babe.NewEncoder()
}

func NewDecoder() *Decoder {
	return babe.NewDecoder()
}

func Encode(img image.Image, quality int, bwmode bool) ([]byte, error) {
	return babe.Encode(img, quality, bwmode)
}

func Decode(compData []byte, postfilter bool) (image.Image, error) {
	return babe.Decode(compData, postfilter)
}
