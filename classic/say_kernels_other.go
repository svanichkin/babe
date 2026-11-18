//go:build !arm64 || purego

package classic

func lerp2(r0, r1 []uint16, o []byte, w0, w1 uint32) { lerp2Go(r0, r1, o, w0, w1, 0) }

func lerp3(r0, r1, r2 []uint16, o []byte, w0, w1, w2 uint32) {
	lerp3Go(r0, r1, r2, o, w0, w1, w2, 0)
}
