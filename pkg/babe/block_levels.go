package babe

// A block picture, or block video's keyframe or atlas (Encoder.encodeOwn), at
// the low qualities:
//
// The luma's layout and values apart: a block has two tones where they are
// photoTones apart, and the values go by a step of 8. Before, one step
// (32 at q0-q2, 16 at q3) did both: it spared the layout but left the skin
// and the sky nine levels of luma.
//
// The chroma's levels from the picture (the user's eye: block "as if 16
// colours", text's palette built from the picture looking right). The chroma
// lies narrow around 128, and even steps of 16 leave it few levels a channel;
// the levels are instead fitted to the picture's chroma (Lloyd's algorithm
// over its macroblocks' means, as many levels as the even step would use),
// the blocks' values the nearest of them.
//
// The values go in the stream as before (the decoder reads values, not
// levels): no change of format.

// photoTones are the least contrasts of a block's two tones at q0, q1, ...:
// above them the values' step's.
var photoTones = [...]int{48, 40, 34, 29, 24, 19, 15, 12, 11, 10, 10, 9, 9}

// photoKnobs are a picture's parameters at quality q (k: the block scale's)
// and the least contrast of its luma's two tones.
func photoKnobs(q int, k blockKnobs) (blockKnobs, int) {
	if q >= len(photoTones) {
		return k, 0
	}
	k.YStep, k.CStep = min(k.YStep, 8), min(k.CStep, 16)
	k.ChromaSolid = min(k.ChromaSolid, 176)
	return k, photoTones[q]
}

// quantTabBase: a quantization "step" from it names a table of levels
// (quantTabs: Cb's and Cr's of the picture being coded, under
// codecStateMu), the value's nearest level by value.
const quantTabBase = 1 << 12

var quantTabs [2][256]uint8

// blockLevelsFrom is the least even chroma step whose levels are fitted to
// the picture.
const blockLevelsFrom = 16

// blockLevels fits the levels of a plane's blocks (their sums, area pixels
// each) at the even step into t: the value's nearest level.
func blockLevels(sums []uint16, area, step int, t *[256]uint8) {
	var hist [256]int
	for _, s := range sums {
		hist[(int(s)+area/2)/area]++
	}
	// The even step's levels the picture uses: the start and their count.
	var used [256]bool
	var lv []int
	for v, n := range hist {
		if n > 0 {
			q := int(quantizeLevel(uint8(v), step))
			if !used[q] {
				used[q] = true
				lv = append(lv, q)
			}
		}
	}
	if len(lv) == 0 {
		for v := range t {
			t[v] = quantizeLevel(uint8(v), step)
		}
		return
	}
	sortInts(lv)
	// Lloyd: each value to its nearest level, each level to its values' mean.
	for range 12 {
		sum := make([]int, len(lv))
		cnt := make([]int, len(lv))
		k := 0
		for v, n := range hist {
			for k+1 < len(lv) && (v-lv[k]) > (lv[k+1]-v) {
				k++
			}
			if n > 0 {
				sum[k] += v * n
				cnt[k] += n
			}
		}
		next := lv[:0:0]
		for i := range lv {
			if cnt[i] > 0 {
				l := (sum[i] + cnt[i]/2) / cnt[i]
				if len(next) == 0 || next[len(next)-1] != l {
					next = append(next, l)
				}
			}
		}
		same := len(next) == len(lv)
		for i := 0; same && i < len(lv); i++ {
			same = next[i] == lv[i]
		}
		lv = next
		if same {
			break
		}
	}
	k := 0
	for v := range t {
		for k+1 < len(lv) && (v-lv[k]) > (lv[k+1]-v) {
			k++
		}
		t[v] = uint8(lv[k])
	}
}

func sortInts(a []int) {
	for i := 1; i < len(a); i++ {
		for j := i; j > 0 && a[j] < a[j-1]; j-- {
			a[j], a[j-1] = a[j-1], a[j]
		}
	}
}
