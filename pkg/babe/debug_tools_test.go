package babe

import (
	"bytes"
	"image"
	"os"
	"path/filepath"
	"strings"
	"testing"
)

// splitDebugEncoder is the split mode as the command line sets it.
func splitDebugEncoder() *Encoder {
	e := NewEncoder()
	e.Mode = ModeSplit
	e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
	e.TextNN, e.Blend = true, true
	e.BTCLeaves, e.BTCFine, e.Fast = true, true, true
	return e
}

// textTestImage is a screenshot-like picture: flat panels and strokes.
func textTestImage(w, h int) *image.RGBA {
	img := splitTestImage(w, h)
	for y := 0; y < h; y++ {
		for x := 0; x < w/2; x++ {
			o := img.PixOffset(x, y)
			v := byte(245)
			if y%9 < 6 && x%7 != 0 && (x+y)%3 == 0 {
				v = 20
			}
			img.Pix[o], img.Pix[o+1], img.Pix[o+2] = v, v, v
		}
	}
	return img
}

// TestDebugTools runs the measurement switches of the encoder and decoder:
// each must leave the file as it is without them.
func TestDebugTools(t *testing.T) {
	img := textTestImage(128, 96)
	plain, err := splitDebugEncoder().Encode(img, 40, false)
	if err != nil {
		t.Fatal(err)
	}
	plain = bytes.Clone(plain)

	// Statistics, the palette test, the cell map, the plan and copy logs.
	SetStats(true)
	planned := 0
	PlanLog = func(*PlanSample) { planned++ }
	defer func() { SetStats(false); PlanLog = nil }()
	e := splitDebugEncoder()
	e.Parallel = false // statistics need sequential coding
	e.PalTest = true
	e.Hybrid = true
	e.CellMapOut = filepath.Join(t.TempDir(), "cells.png")
	stdout := os.Stdout
	os.Stdout, _ = os.Open(os.DevNull) // the palette test prints
	got, err := e.Encode(img, 40, false)
	os.Stdout = stdout
	if err != nil {
		t.Fatal(err)
	}
	if !strings.Contains(Stats(), "total") || len(StatBits()) == 0 {
		t.Fatal("no statistics")
	}
	SetStats(false)
	if _, err := os.Stat(e.CellMapOut); err != nil {
		t.Fatalf("cell map: %v", err)
	}
	_ = got
	if again, _ := splitDebugEncoder().Encode(img, 40, false); !bytes.Equal(again, plain) {
		t.Fatal("the switches changed later files")
	}

	// The decoder's block map and vertex view.
	d := NewDecoder()
	d.BlockMap = true
	if _, err := d.Decode(plain, true); err != nil || d.BlockMapImg == nil {
		t.Fatalf("block map: %v", err)
	}
	d = NewDecoder()
	d.ShowVertices, d.NoGrain = true, true
	if _, err := d.Decode(plain, true); err != nil {
		t.Fatalf("vertices: %v", err)
	}

	// The text detector's training labels.
	for _, ours := range []bool{true, false} {
		if _, err := TextNNCellCosts(img, 40, ours); err != nil {
			t.Fatalf("TextNNCellCosts(%v): %v", ours, err)
		}
	}
}

// TestCopyLogAndCells covers split video's copy log and the block mode's
// cell list and statistics.
func TestCopyLogAndCells(t *testing.T) {
	copies := 0
	CopyLog = func(w, h int, mv, pred [2]int, nb, off int, sameLeft, sameTop bool) { copies++ }
	defer func() { CopyLog = nil }()
	enc, dec := splitSourceTestEncoder()
	for f := 0; f < 5; f++ {
		b, _, _, _, err := enc.Encode(sceneFrame(f, 96, 64, image.YCbCrSubsampleRatio444), 30)
		if err != nil {
			t.Fatal(err)
		}
		if _, _, _, _, _, err := dec.Decode(b); err != nil {
			t.Fatal(err)
		}
	}
	if copies == 0 {
		t.Fatal("no copies logged")
	}

	// Block mode: the luma cells of a picture, and its cell statistics
	// written and read back.
	be := NewEncoder()
	be.Cells = NewCellStats()
	data, err := be.Encode(textTestImage(64, 48), 50, false)
	if err != nil {
		t.Fatal(err)
	}
	cells, err := LumaCells(bytes.Clone(data))
	if err != nil || len(cells) == 0 {
		t.Fatalf("LumaCells: %d, %v", len(cells), err)
	}
	if _, err := LumaCells([]byte{1, 2, 3}); err == nil {
		t.Fatal("LumaCells accepted garbage")
	}
	var buf bytes.Buffer
	if _, err := be.Cells.WriteTo(&buf); err != nil {
		t.Fatal(err)
	}
	back := NewCellStatsSync()
	if _, err := back.ReadFrom(&buf); err != nil {
		t.Fatal(err)
	}
}
