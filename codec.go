package main

import (
	"image"

	"github.com/svanichkin/Babe/pkg/babe"
)

type Encoder = babe.Encoder
type Decoder = babe.Decoder

func NewEncoder() *Encoder {
	return babe.NewEncoder()
}

// SetFilmGrain sets the strength of the decoded film grain (0: none).
func SetFilmGrain(v float64) { babe.SetFilmGrain(v) }

// SetStats turns the file statistics on (-stats).
func SetStats(on bool) { babe.SetStats(on) }

// StatsReport is the statistics of the last encoding.
func StatsReport() string { return babe.Stats() }

// ValidHybridBlocks reports whether -hblock=M[:S] can be coded.
func ValidHybridBlocks(macro, small int) bool { return babe.ValidHybridBlocks(macro, small) }

func NewDecoder() *Decoder {
	return babe.NewDecoder()
}

func Encode(img image.Image, quality int, bwmode bool) ([]byte, error) {
	return babe.Encode(img, quality, bwmode)
}

func Decode(compData []byte, postfilter bool) (image.Image, error) {
	return babe.Decode(compData, postfilter)
}
