//go:build !darwin

package babe

import "runtime"

// fastCPUs is how many of the cores are the fast ones: all, where they are
// not told apart.
func fastCPUs() int { return runtime.NumCPU() }
