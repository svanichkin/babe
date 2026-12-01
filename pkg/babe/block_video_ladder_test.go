package babe

import "testing"

func TestBlockVideoLadderSettings(t *testing.T) {
	cases := []struct{ q, block, limit, drop int }{
		{-1, 0, 30, 0}, {0, 0, 30, 0}, {15, 30, 20, 15},
		{30, 30, 10, 15}, {50, 40, 6, 15}, {100, 95, 2, 0}, {101, 95, 2, 0},
	}
	for _, c := range cases {
		block, limit, drop := BlockVideoLadder(c.q)
		if block != c.block || limit != c.limit || drop != c.drop {
			t.Errorf("q%d: got (%d, %d, %d), want (%d, %d, %d)", c.q, block, limit, drop, c.block, c.limit, c.drop)
		}
	}
}

func TestBlockVideoChangeThreshold(t *testing.T) {
	if BlockVideoChangeThreshold(0) != 30 || BlockVideoChangeThreshold(100) != 2 {
		t.Fatal("unexpected endpoint thresholds")
	}
}
