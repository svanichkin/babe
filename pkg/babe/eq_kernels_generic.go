//go:build !(arm64 || amd64) || purego

package babe

func eqRowsSIMD(y, co, cg, dst []byte) { eqRowsGo(y, co, cg, dst, 0) }
