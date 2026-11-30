// Package preset sets an encoder as the command line's modes are.
package preset

import "github.com/svanichkin/Babe/pkg/babe"

// Encoder is an encoder of the mode.
func Encoder(mode babe.Mode) *babe.Encoder {
	e := babe.NewEncoder()
	e.Mode = mode
	if mode == babe.ModeSplit {
		e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
		e.TextNN, e.Blend = true, true
	}
	e.BTCLeaves, e.BTCFine, e.Fast = true, true, true
	return e
}
