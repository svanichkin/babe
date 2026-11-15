//go:build !(arm64 || amd64) || purego

package classic

func planes2rgba(y, cb, cr, dst []byte) { planes2rgbaGo(y, cb, cr, dst, 0) }

func ycc2rgba(y, cb, cr, dst []byte) { ycc2rgbaGo(y, cb, cr, dst, 0) }

func rgba2ycc(pix, y, cb, cr []byte) { rgba2yccGo(pix, y, cb, cr, 0) }

func dup2(a, b, sa, sb []byte) { dup2Go(a, b, sa, sb, 0) }
