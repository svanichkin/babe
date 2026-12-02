//go:build !(arm64 || amd64) || purego

package babe

func lin3(a, b, c, o0, o1, o2 []byte, k *[6]int16) { lin3Go(a, b, c, o0, o1, o2, k, 0) }
