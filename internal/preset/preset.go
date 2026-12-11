// Package preset sets an encoder as the command line's modes are.
package preset

import "github.com/svanichkin/babe/pkg/babe"

// Encoder is an encoder of the mode.
func Encoder(mode babe.Mode) *babe.Encoder {
	e := babe.NewEncoder()
	e.Mode = mode
	if mode == babe.ModeSplit {
		e.Blend = true
	}
	e.BTCLeaves, e.BTCFine, e.Fast = true, true, true
	return e
}
