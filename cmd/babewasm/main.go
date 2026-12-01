//go:build js && wasm

// Command babewasm is Babe in a browser (site/worker.js):
// babeEncode(rgba, w, h, mode, quality) and babeDecode(file); video:
// babeVideoOpen, babeVideoFrame, babeVideoClose (video.go).
package main

import (
	"fmt"
	"image"
	"syscall/js"

	"github.com/svanichkin/Babe/internal/preset"
	"github.com/svanichkin/Babe/pkg/babe"
)

var (
	encoders = map[babe.Mode]*babe.Encoder{}
	decoder  = babe.NewDecoder()
)

// call runs f; its result, or {error}.
func call(f func() (any, error)) (out any) {
	defer func() {
		if r := recover(); r != nil {
			out = map[string]any{"error": fmt.Sprint(r)}
		}
	}()
	v, err := f()
	if err != nil {
		return map[string]any{"error": err.Error()}
	}
	return v
}

func bytesOf(v js.Value) []byte {
	b := make([]byte, v.Length())
	js.CopyBytesToGo(b, v)
	return b
}

func toJS(b []byte) js.Value {
	a := js.Global().Get("Uint8Array").New(len(b))
	js.CopyBytesToJS(a, b)
	return a
}

func main() {
	js.Global().Set("babeEncode", js.FuncOf(func(_ js.Value, a []js.Value) any {
		return call(func() (any, error) {
			w, h, mode := a[1].Int(), a[2].Int(), babe.Mode(a[3].Int())
			e := encoders[mode]
			if e == nil {
				e = preset.Encoder(mode)
				encoders[mode] = e
			}
			im := &image.RGBA{Pix: bytesOf(a[0]), Stride: 4 * w, Rect: image.Rect(0, 0, w, h)}
			b, err := e.Encode(im, a[4].Int(), false)
			if err != nil {
				return nil, err
			}
			return map[string]any{"data": toJS(b)}, nil
		})
	}))
	js.Global().Set("babeDecode", js.FuncOf(func(_ js.Value, a []js.Value) any {
		return call(func() (any, error) {
			im, err := decoder.Decode(bytesOf(a[0]), false)
			if err != nil {
				return nil, err
			}
			w, h := im.Rect.Dx(), im.Rect.Dy()
			if im.Stride != 4*w {
				return nil, fmt.Errorf("stride %d", im.Stride)
			}
			return map[string]any{"data": toJS(im.Pix[:4*w*h]), "width": w, "height": h}, nil
		})
	}))
	videoFuncs()
	js.Global().Get("babeReady").Invoke()
	select {}
}
