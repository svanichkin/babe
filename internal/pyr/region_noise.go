package pyr

import "image"

// The camera noise estimate is local and independent for Y, Cb and Cr.
// It only affects decisions; both peers keep the actual reconstructed pixels.
const noiseTile = 16

type cameraNoise struct {
	stride int
	levels [][3]uint16 // peak-to-peak allowance, Q4
}

func (n *cameraNoise) observe(cur, prev pixels) {
	if n.levels == nil {
		n.stride = (cur.w + noiseTile - 1) / noiseTile
		n.levels = make([][3]uint16, n.stride*((cur.h+noiseTile-1)/noiseTile))
	}
	for y := 0; y < cur.h; y += noiseTile {
		for x := 0; x < cur.w; x += noiseTile {
			v := &n.levels[y/noiseTile*n.stride+x/noiseTile]
			for k := range cur.p {
				total, count := 0, 0
				for yy := y; yy < min(y+noiseTile, cur.h); yy += 2 {
					for xx := x; xx+1 < min(x+noiseTile, cur.w); xx += 2 {
						i, j := yy*cur.stride+xx, yy*prev.stride+xx
						a := int(cur.p[k][i]) - int(prev.p[k][j])
						b := int(cur.p[k][i+1]) - int(prev.p[k][j+1])
						// Common brightness changes cancel; clip contributions from moving edges.
						total += min(abs(a-b), 24)
						count++
					}
				}
				if count == 0 {
					continue
				}
				target := min(24*16, (total*42+count/2)/count)
				v[k] = uint16((7*int(v[k]) + target + 4) / 8)
			}
		}
	}
}

type noiseRange [3]int

func (n *cameraNoise) at(x, y int) noiseRange {
	if n.levels == nil {
		return noiseRange{}
	}
	v := n.levels[y/noiseTile*n.stride+x/noiseTile]
	return noiseRange{int(v[0]+8) / 16, int(v[1]+8) / 16, int(v[2]+8) / 16}
}

// Use the quietest constituent tile for dictionary comparisons spanning
// multiple estimates, so a noisy neighbour cannot hide movement elsewhere.
func (n *cameraNoise) region(r image.Rectangle) noiseRange {
	if n.levels == nil || r.Empty() {
		return noiseRange{}
	}
	v := n.at(r.Min.X, r.Min.Y)
	for y := r.Min.Y / noiseTile; y <= (r.Max.Y-1)/noiseTile; y++ {
		for x := r.Min.X / noiseTile; x <= (r.Max.X-1)/noiseTile; x++ {
			cell := n.at(x*noiseTile, y*noiseTile)
			for k := range v {
				v[k] = min(v[k], cell[k])
			}
		}
	}
	return v
}

// Allow larger individual fluctuations only while the local signed bias
// and absolute error are both small. Opposite moving edges may cancel the
// bias, but still contribute to absolute error.
func noiseFloor(a, b pixels, x, y, w, h, k, t, peak int) int {
	if peak <= t {
		return t
	}
	bias, total := 0, 0
	for j := y; j < y+h; j++ {
		l := a.p[k][j*a.stride+x:][:w]
		r := b.p[k][j*b.stride+x:][:w]
		for i, v := range l {
			d := int(v) - int(r[i])
			total += abs(d)
			bias += d
		}
	}
	count := w * h
	if abs(bias) > max(t, peak/3+1)*count || total > max(t, peak/2+1)*count {
		return t
	}
	return peak
}

// Record the largest significant component at each pixel. The camera-to-camera
// comparison uses raw samples; a comparison to the decoded canvas also
// accounts for rounding the stored sample to a quantization step.
func (n *cameraNoise) differences(a, b pixels, t, rounding int, mask []byte) {
	for y := 0; y < a.h; y += 4 {
		for x := 0; x < a.w; x += 4 {
			w, h := min(4, a.w-x), min(4, a.h-y)
			floor := n.at(x, y)
			for k, peak := range floor {
				if peak >= 4 {
					peak += rounding
				}
				floor[k] = noiseFloor(a, b, x, y, w, h, k, t, peak)
			}
			for yy := y; yy < y+h; yy++ {
				for xx := x; xx < x+w; xx++ {
					err := 0
					for k, f := range floor {
						d := delta(a.p[k][yy*a.stride+xx], b.p[k][yy*b.stride+xx])
						if d > f {
							err = max(err, d)
						}
					}
					mask[yy*a.w+xx] = byte(err)
				}
			}
		}
	}
}

func (v noiseRange) matches(a, b pixels, t int) bool {
	if max(v[0], v[1], v[2]) <= t {
		return matches(a, b, t)
	}
	for y := 0; y < a.h; y += 4 {
		for x := 0; x < a.w; x += 4 {
			w, h := min(4, a.w-x), min(4, a.h-y)
			for k, peak := range v {
				// Keep the ordinary local MAE and peak check for quiet channels.
				sum, worst := 0, 0
				for j := y; j < y+h; j++ {
					left := a.p[k][j*a.stride+x:][:w]
					right := b.p[k][j*b.stride+x:][:w]
					for i, val := range left {
						err := delta(val, right[i])
						sum += err
						worst = max(worst, err)
					}
				}
				if worst <= max(8, 2*t) && sum <= t*w*h {
					continue
				}
				if worst > peak || noiseFloor(a, b, x, y, w, h, k, t, peak) == t {
					return false
				}
			}
		}
	}
	return true
}
