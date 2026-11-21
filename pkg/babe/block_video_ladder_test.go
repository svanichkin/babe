package babe

import "testing"

func TestBlockVideoLadderSettings(t *testing.T) {
	cases := []struct{ q, block, hold, drop int }{
		{-1, 0, 50, 0}, {0, 0, 50, 0}, {15, 0, 20, 0},
		{30, 15, 35, 0}, {50, 40, 35, 15}, {100, 95, 10, 0}, {101, 95, 10, 0},
	}
	for _, c := range cases {
		block, hold, drop := BlockVideoLadder(c.q)
		if block != c.block || hold != c.hold || drop != c.drop {
			t.Errorf("q%d: got (%d, %d, %d), want (%d, %d, %d)", c.q, block, hold, drop, c.block, c.hold, c.drop)
		}
	}
}

func TestBlockVideoChangeThreshold(t *testing.T) {
	previous := BlockVideoChangeThreshold(0)
	if previous != 20 || BlockVideoChangeThreshold(100) != 2 {
		t.Fatal("unexpected endpoint thresholds")
	}
	for q := 1; q <= 100; q++ {
		current := BlockVideoChangeThreshold(q)
		if current > previous {
			t.Fatalf("q%d threshold increased from %g to %g", q, previous, current)
		}
		previous = current
	}
}
