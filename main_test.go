package main

import (
	"bytes"
	"image"
	"image/color"
	"image/png"
	"math/rand"
	"os"
	"path/filepath"
	"strings"
	"testing"
)

// writePNG writes a w x h picture (noise when noisy, else a gradient;
// transparent when clear) to a PNG in dir and returns its path.
func writePNG(t *testing.T, dir, name string, w, h int, noisy, clear bool) string {
	t.Helper()
	img := image.NewNRGBA(image.Rect(0, 0, w, h))
	rng := rand.New(rand.NewSource(1))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			v := uint8(x*255/max(1, w-1)/2 + y*255/max(1, h-1)/2)
			if noisy {
				v = uint8(rng.Intn(256))
			}
			a := uint8(255)
			if clear {
				a = 128
			}
			img.Set(x, y, color.NRGBA{v, 255 - v, v / 2, a})
		}
	}
	var buf bytes.Buffer
	if err := png.Encode(&buf, img); err != nil {
		t.Fatal(err)
	}
	p := filepath.Join(dir, name)
	if err := os.WriteFile(p, buf.Bytes(), 0o666); err != nil {
		t.Fatal(err)
	}
	return p
}

// cli runs the command line and returns its exit code, output and errors.
func cli(args ...string) (int, string, string) {
	var out, errs bytes.Buffer
	code := run(args, &out, &errs)
	return code, out.String(), errs.String()
}

func TestCLIModes(t *testing.T) {
	dir := t.TempDir()
	pic := writePNG(t, dir, "pic.png", 64, 48, false, false)
	for _, c := range []struct {
		args []string
		bw   bool
	}{
		{[]string{"-s", pic}, false},
		{[]string{"-b", pic, "30"}, false},
		{[]string{"-t", pic, "50", "bw"}, true},
		{[]string{"-s", pic, "100"}, false},
		{[]string{"-b", pic, "bw", "OUT.PNG"}, true},
	} {
		code, out, errs := cli(c.args...)
		if code != 0 || errs != "" || !strings.Contains(out, "pic.babe") {
			t.Fatalf("%v: %d %q %q", c.args, code, out, errs)
		}
		data, err := os.ReadFile(filepath.Join(dir, "pic.babe"))
		if err != nil || len(data) == 0 {
			t.Fatalf("%v: no file: %v", c.args, err)
		}
	}
	// Coding, then decoding into the PNG given; decoding a file alone, to
	// its own name and to one given.
	decoded := filepath.Join(dir, "decoded.png")
	if code, _, errs := cli("-b", pic, "60", decoded); code != 0 || errs != "" {
		t.Fatal(code, errs)
	}
	if _, err := os.Stat(decoded); err != nil {
		t.Fatal(err)
	}
	babeFile := filepath.Join(dir, "pic.babe")
	if code, out, _ := cli(babeFile); code != 0 || !strings.Contains(out, "pic.png") {
		t.Fatal(code, out)
	}
	if code, out, _ := cli(babeFile, "skipped", decoded); code != 0 || !strings.Contains(out, "decoded.png") {
		t.Fatal(code, out)
	}
	f, err := os.Open(decoded)
	if err != nil {
		t.Fatal(err)
	}
	defer f.Close()
	img, err := png.Decode(f)
	if err != nil || img.Bounds().Dx() != 64 || img.Bounds().Dy() != 48 {
		t.Fatalf("decoded %v: %v", img.Bounds(), err)
	}
}

func TestCLIErrors(t *testing.T) {
	dir := t.TempDir()
	pic := writePNG(t, dir, "pic.png", 32, 24, false, false)
	clear := writePNG(t, dir, "clear.png", 32, 24, false, true)
	garbage := filepath.Join(dir, "garbage.png")
	os.WriteFile(garbage, []byte("not a picture"), 0o666)
	badBabe := filepath.Join(dir, "bad.babe")
	os.WriteFile(badBabe, []byte("not a babe file"), 0o666)
	// pic2.babe a directory: the file cannot be written there.
	pic2 := writePNG(t, dir, "pic2.png", 32, 24, false, false)
	os.Mkdir(filepath.Join(dir, "pic2.babe"), 0o777)
	missing := filepath.Join(dir, "missing", "x.png")
	for _, c := range []struct {
		args []string
		want string
	}{
		{nil, "Usage"},
		{[]string{"-s"}, "Usage"},
		{[]string{pic}, "Usage"},
		{[]string{"-s", pic, "-postfilter"}, "unknown option"},
		{[]string{"-b", pic, "high"}, "integer"},
		{[]string{"-b", pic, "101"}, "between"},
		{[]string{"-b", pic, "-1"}, "unknown option"},
		{[]string{"-b", filepath.Join(dir, "none.png")}, "encode error"},
		{[]string{"-b", garbage}, "encode error"},
		{[]string{"-b", clear, "100"}, "encode error"},
		{[]string{"-b", pic2}, "encode error"},
		{[]string{"-b", pic, missing}, "decode error"},
		{[]string{filepath.Join(dir, "none.babe")}, "decode error"},
		{[]string{badBabe}, "decode error"},
	} {
		code, _, errs := cli(c.args...)
		if code != 1 || !strings.Contains(errs, c.want) {
			t.Fatalf("%v: %d %q, want %q", c.args, code, errs, c.want)
		}
	}
}

// TestCLILarge codes a picture whose PNG is over a megabyte: sizes in MB.
func TestCLILarge(t *testing.T) {
	dir := t.TempDir()
	pic := writePNG(t, dir, "big.png", 700, 600, true, false)
	if code, out, errs := cli("-b", pic, "10"); code != 0 || !strings.Contains(out, "MB") {
		t.Fatal(code, out, errs)
	}
}

// TestMain runs main with its exit taken: the code of a run.
func TestMainExit(t *testing.T) {
	defer func(a []string, e func(int)) { os.Args, exit = a, e }(os.Args, exit)
	got := -1
	exit = func(code int) { got = code }
	os.Args = []string{"babe"}
	main()
	if got != 1 {
		t.Fatalf("exit %d", got)
	}
}
