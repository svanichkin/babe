//go:build !(arm64 || amd64) || purego

package classic

func vsum(rows [][]byte, wts []uint16, dst []uint16) { vsumGo(rows, wts, dst, 0) }

func interleave3(o, a, b, c []byte) { interleave3Go(o, a, b, c, 0) }
