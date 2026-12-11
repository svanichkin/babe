// Command compareimages codes one picture by Babe's three modes and by JPEG
// (Go's), WebP (cwebp) and AVIF (avifenc) at the same size: each at its
// highest quality whose file fits -bytes. It writes each file, a lossless PNG
// of what each decodes to (for a page; JPEG's file is its own preview) and a
// Markdown table: the bytes, the setting, RGB PSNR.
//
//	compareimages -input dataset/gb82/girl-lossless.png -out samples -bytes 6000
package main

import (
	"bytes"
	"flag"
	"fmt"
	"image"
	"image/draw"
	"image/jpeg"
	"image/png"
	"math"
	"os"
	"os/exec"
	"path/filepath"

	"github.com/svanichkin/babe/internal/preset"
	"github.com/svanichkin/babe/pkg/babe"
)

// codec codes the picture at a quality (0-100): its file and the picture
// decoded.
type codec struct {
	name, id, ext string
	code          func(img *image.RGBA, q int) ([]byte, image.Image, error)
}

func main() {
	input := flag.String("input", "", "source picture (PNG or JPEG)")
	output := flag.String("out", ".", "output directory")
	target := flag.Int("bytes", 6000, "the size every codec fits")
	flag.Parse()
	if *input == "" || *target <= 0 {
		fmt.Fprintln(os.Stderr, "specify -input and -bytes")
		os.Exit(2)
	}
	if err := run(*input, *output, *target); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}

func babeCodec(name, id string, mode babe.Mode) codec {
	e, d := preset.Encoder(mode), babe.NewDecoder()
	return codec{name, id, "babe", func(img *image.RGBA, q int) ([]byte, image.Image, error) {
		b, err := e.Encode(img, q, false)
		if err != nil {
			return nil, nil, err
		}
		im, err := d.Decode(b, false)
		return b, im, err
	}}
}

// tool codes by an external encoder (cwebp, avifenc) through files and
// decodes by its decoder to PNG.
func tool(name, id, ext string, enc func(q int, in, out string) []string, dec func(in, out string) []string) codec {
	return codec{name, id, ext, func(img *image.RGBA, q int) ([]byte, image.Image, error) {
		dir, err := os.MkdirTemp("", "compareimages")
		if err != nil {
			return nil, nil, err
		}
		defer os.RemoveAll(dir)
		in, out, back := filepath.Join(dir, "in.png"), filepath.Join(dir, "out."+ext), filepath.Join(dir, "back.png")
		if err := writePNG(in, img); err != nil {
			return nil, nil, err
		}
		for _, args := range [][]string{enc(q, in, out), dec(out, back)} {
			if b, err := exec.Command(args[0], args[1:]...).CombinedOutput(); err != nil {
				return nil, nil, fmt.Errorf("%s: %v: %s", args[0], err, b)
			}
		}
		b, err := os.ReadFile(out)
		if err != nil {
			return nil, nil, err
		}
		f, err := os.Open(back)
		if err != nil {
			return nil, nil, err
		}
		defer f.Close()
		im, err := png.Decode(f)
		return b, im, err
	}}
}

func codecs() []codec {
	return []codec{
		babeCodec("Babe split", "split", babe.ModeSplit),
		babeCodec("Babe block", "block", babe.ModeBlock),
		babeCodec("Babe text", "text", babe.ModeText),
		{"JPEG (Go)", "jpeg", "jpg", func(img *image.RGBA, q int) ([]byte, image.Image, error) {
			var buf bytes.Buffer
			if err := jpeg.Encode(&buf, img, &jpeg.Options{Quality: max(1, q)}); err != nil {
				return nil, nil, err
			}
			im, err := jpeg.Decode(bytes.NewReader(buf.Bytes()))
			return buf.Bytes(), im, err
		}},
		tool("WebP (cwebp, method 4)", "webp", "webp",
			func(q int, in, out string) []string { return []string{"cwebp", "-quiet", "-m", "4", "-q", fmt.Sprint(q), in, "-o", out} },
			func(in, out string) []string { return []string{"dwebp", "-quiet", in, "-o", out} }),
		tool("AVIF (avifenc, speed 6)", "avif", "avif",
			func(q int, in, out string) []string {
				return []string{"avifenc", "-s", "6", "-q", fmt.Sprint(q), "-y", "420", in, out}
			},
			func(in, out string) []string { return []string{"avifdec", in, out} }),
	}
}

func run(input, output string, target int) error {
	f, err := os.Open(input)
	if err != nil {
		return err
	}
	src, _, err := image.Decode(f)
	f.Close()
	if err != nil {
		return err
	}
	b := src.Bounds()
	img := image.NewRGBA(image.Rect(0, 0, b.Dx(), b.Dy()))
	draw.Draw(img, img.Bounds(), src, b.Min, draw.Src)
	if err := os.MkdirAll(output, 0755); err != nil {
		return err
	}
	fmt.Printf("| Codec | Setting | Bytes | RGB PSNR |\n|---|---:|---:|---:|\n")
	for _, c := range codecs() {
		// The highest quality whose file fits (the lowest when none does).
		var best []byte
		var bestIm image.Image
		bestQ := -1
		lo, hi := 0, 100
		for lo <= hi {
			q := (lo + hi) / 2
			data, im, err := c.code(img, q)
			if err != nil {
				return fmt.Errorf("%s q%d: %w", c.name, q, err)
			}
			if len(data) <= target {
				best, bestIm, bestQ, lo = data, im, q, q+1
			} else {
				hi = q - 1
			}
		}
		if bestQ < 0 {
			if best, bestIm, err = c.code(img, 0); err != nil {
				return err
			}
			bestQ = 0
		}
		name := filepath.Join(output, c.id+"."+c.ext)
		if err := os.WriteFile(name, best, 0644); err != nil {
			return err
		}
		if c.ext != "jpg" {
			if err := writePNG(filepath.Join(output, c.id+".png"), bestIm); err != nil {
				return err
			}
		}
		over := ""
		if len(best) > target {
			over = " (its smallest)"
		}
		if c.id == "jpeg" {
			bestQ = max(1, bestQ) // Go's JPEG goes no lower
		}
		fmt.Printf("| %s | q%d | %d%s | %.2f dB |\n", c.name, bestQ, len(best), over, psnr(img, bestIm))
	}
	return nil
}

func writePNG(name string, im image.Image) error {
	f, err := os.Create(name)
	if err != nil {
		return err
	}
	if err := png.Encode(f, im); err != nil {
		f.Close()
		return err
	}
	return f.Close()
}

// psnr is measured against the input, over all RGB samples.
func psnr(src *image.RGBA, decoded image.Image) float64 {
	got := image.NewRGBA(src.Bounds())
	draw.Draw(got, got.Bounds(), decoded, decoded.Bounds().Min, draw.Src)
	var squared uint64
	for i := 0; i < len(src.Pix); i += 4 {
		for c := 0; c < 3; c++ {
			delta := int(src.Pix[i+c]) - int(got.Pix[i+c])
			squared += uint64(delta * delta)
		}
	}
	if squared == 0 {
		return math.Inf(1)
	}
	mse := float64(squared) / float64(src.Bounds().Dx()*src.Bounds().Dy()*3)
	return 10 * math.Log10(255*255/mse)
}
