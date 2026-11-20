//go:build !(arm64 || amd64) || purego

package textmap

func predict(m *Model, in *[Inputs]int8) int32 { return predictGo(m, in) }

func cellStats(p *[64]byte) (lo, hi, sum int) { return cellStatsGo(p) }
