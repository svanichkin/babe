//go:build !(arm64 || amd64) || purego

package babe

func upRow(dst, near, far []byte, cw int) { upRowGo(dst, near, far, cw, 0, cw) }
