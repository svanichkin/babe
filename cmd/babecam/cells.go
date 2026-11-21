package main

import (
	"log"
	"os"
	"path/filepath"
	"time"

	"github.com/svanichkin/Babe/pkg/babe"
)

// cells counts the block mode's cells of every frame BabeCam codes
// (babe.CellStats): the table goes on from ~/Pictures/BabeCam/cells.txt
// and is written back there every cellsEvery (the user's frames' folder:
// the table stays local, only a final palette goes into the repository).
var cells = startCells()

const cellsEvery = 15 * time.Second

func cellsPath() string {
	home, err := os.UserHomeDir()
	if err != nil {
		return ""
	}
	return filepath.Join(home, "Pictures", "BabeCam", "cells.txt")
}

func startCells() *babe.CellStats {
	s := babe.NewCellStats()
	p := cellsPath()
	if p == "" {
		return s
	}
	if f, err := os.Open(p); err == nil {
		if _, err := s.ReadFrom(f); err != nil {
			log.Printf("cells: %v", err)
		}
		f.Close()
	}
	go func() {
		for range time.Tick(cellsEvery) {
			if err := saveCells(s, p); err != nil {
				log.Printf("cells: %v", err)
			}
		}
	}()
	return s
}

// saveCells writes the table to p through a file beside it.
func saveCells(s *babe.CellStats, p string) error {
	if err := os.MkdirAll(filepath.Dir(p), 0o755); err != nil {
		return err
	}
	tmp := p + ".tmp"
	f, err := os.Create(tmp)
	if err != nil {
		return err
	}
	if _, err := s.WriteTo(f); err != nil {
		f.Close()
		return err
	}
	if err := f.Close(); err != nil {
		return err
	}
	return os.Rename(tmp, p)
}

// countCells makes e count its cells, and code with the cells' palette
// (experimental: its files are not counted).
func countCells(e *babe.Encoder) *babe.Encoder {
	e.Cells = cells
	e.BlockPalette = true
	return e
}
