package main

import (
	"image"

	"github.com/svanichkin/Babe/classic"
)

type Encoder = classic.Encoder
type Decoder = classic.Decoder

func NewEncoder() *Encoder {
	return classic.NewEncoder()
}

// SetFilmGrain sets the strength of the decoded film grain (0: none).
func SetFilmGrain(v float64) { classic.SetFilmGrain(v) }

// SetStats turns the file statistics on (-stats).
func SetStats(on bool) { classic.SetStats(on) }

// StatsReport is the statistics of the last encoding.
func StatsReport() string { return classic.Stats() }

// ValidHybridBlocks reports whether -hblock=M[:S] can be coded.
func ValidHybridBlocks(macro, small int) bool { return classic.ValidHybridBlocks(macro, small) }

func NewDecoder() *Decoder {
	return classic.NewDecoder()
}

func Encode(img image.Image, quality int, bwmode bool) ([]byte, error) {
	return classic.Encode(img, quality, bwmode)
}

func Decode(compData []byte, postfilter bool) (image.Image, error) {
	return classic.Decode(compData, postfilter)
}
