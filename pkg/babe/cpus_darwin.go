//go:build darwin

package babe

import (
	"runtime"
	"sync"
	"syscall"
)

// fastCPUs is how many of the cores are the fast ones (Apple silicon's
// performance cores, hw.perflevel0); all where that is not told.
var fastCPUs = sync.OnceValue(func() int {
	if n, err := syscall.SysctlUint32("hw.perflevel0.logicalcpu"); err == nil && n > 0 {
		return min(int(n), runtime.NumCPU())
	}
	return runtime.NumCPU()
})
