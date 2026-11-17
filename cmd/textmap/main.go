// Inspect and benchmark the learned 8x8 text/graphics routing map.
package main

import (
	"encoding/json"
	"flag"
	"fmt"
	"github.com/svanichkin/Babe/internal/textmap"
	"image"
	"image/draw"
	_ "image/jpeg"
	"image/png"
	"os"
	"runtime"
	"time"
)

func check(e error) {
	if e != nil {
		panic(e)
	}
}
func save(path string, im image.Image) {
	f, e := os.Create(path)
	check(e)
	check(png.Encode(f, im))
	check(f.Close())
}
func main() {
	path := flag.String("input", "text.png", "input image")
	out := flag.String("out", "textmap", "prefix for scores, mask and overlay PNGs (empty: none)")
	threshold := flag.Int("threshold", 160, "text/graphics score threshold, 1..255")
	n := flag.Int("n", 30, "iterations per round")
	rounds := flag.Int("rounds", 3, "at least three rounds")
	size := flag.String("size", "", "optional WIDTHxHEIGHT resize before timing")
	flag.Parse()
	if *n < 1 || *rounds < 3 || *threshold < 1 || *threshold > 255 {
		panic("invalid benchmark options")
	}
	runtime.GOMAXPROCS(1)
	f, e := os.Open(*path)
	check(e)
	src, _, e := image.Decode(f)
	check(e)
	check(f.Close())
	b := src.Bounds()
	w, h := b.Dx(), b.Dy()
	im := image.NewRGBA(image.Rect(0, 0, w, h))
	draw.Draw(im, im.Bounds(), src, b.Min, draw.Src)
	if *size != "" {
		var nw, nh int
		if _, e := fmt.Sscanf(*size, "%dx%d", &nw, &nh); e != nil || nw < 1 || nh < 1 {
			panic("invalid size")
		}
		z := image.NewRGBA(image.Rect(0, 0, nw, nh))
		for y := 0; y < nh; y++ {
			for x := 0; x < nw; x++ {
				z.SetRGBA(x, y, im.RGBAAt(x*w/nw, y*h/nh))
			}
		}
		im, w, h = z, nw, nh
	}
	yplane := make([]byte, w*h)
	for i := range yplane {
		o := (i/w)*im.Stride + 4*(i%w)
		yplane[i] = byte((19595*int(im.Pix[o]) + 38470*int(im.Pix[o+1]) + 7471*int(im.Pix[o+2]) + 32768) >> 16)
	}
	if native, ok := src.(*image.YCbCr); ok && *size == "" {
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				yplane[y*w+x] = native.Y[native.YOffset(b.Min.X+x, b.Min.Y+y)]
			}
		}
	}
	var d textmap.Detector
	m, e := d.RGBX(im.Pix, w, h, im.Stride)
	check(e)
	var timings []map[string]float64
	for r := 0; r < *rounds; r++ {
		t := time.Now()
		for i := 0; i < *n; i++ {
			m, e = d.RGBX(im.Pix, w, h, im.Stride)
			check(e)
		}
		rgb := float64(time.Since(t)) / 1e6 / float64(*n)
		t = time.Now()
		for i := 0; i < *n; i++ {
			m, e = d.Luma(yplane, w, h, w)
			check(e)
		}
		lum := float64(time.Since(t)) / 1e6 / float64(*n)
		timings = append(timings, map[string]float64{"rgbx_ms": rgb, "luma_ms": lum})
	}
	selected := 0
	for _, s := range m.Scores {
		if int(s) >= *threshold {
			selected++
		}
	}
	check(json.NewEncoder(os.Stdout).Encode(map[string]any{"input": *path, "width": w, "height": h, "map_width": m.Width, "map_height": m.Height, "threshold": *threshold, "cells": len(m.Scores), "selected": selected, "skipped": m.Skipped, "rounds": timings, "iterations": *n, "procs": runtime.GOMAXPROCS(0), "go": runtime.Version(), "arch": runtime.GOARCH}))
	if *out == "" {
		return
	}
	score := image.NewGray(image.Rect(0, 0, m.Width, m.Height))
	copy(score.Pix, m.Scores)
	mask := image.NewGray(im.Bounds())
	overlay := image.NewRGBA(im.Bounds())
	copy(overlay.Pix, im.Pix)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			if int(m.Scores[(y/8)*m.Width+x/8]) < *threshold {
				continue
			}
			mask.Pix[y*mask.Stride+x] = 255
			o := y*overlay.Stride + 4*x
			overlay.Pix[o] = byte((int(overlay.Pix[o]) + 2*255) / 3)
			overlay.Pix[o+1] /= 3
			overlay.Pix[o+2] /= 3
		}
	}
	save(*out+"-scores.png", score)
	save(*out+"-mask.png", mask)
	save(*out+"-overlay.png", overlay)
}
