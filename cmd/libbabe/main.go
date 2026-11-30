// Command libbabe is Babe as a C library (babe.h): built with
// -buildmode=c-shared by scripts/build-lib.sh.
package main

/*
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
*/
import "C"

import (
	"errors"
	"fmt"
	"image"
	"math"
	"sync"
	"unsafe"

	"github.com/svanichkin/Babe/pkg/babe"
)

// version is set by the build (-ldflags "-X main.version=...").
var version = "dev"

var cVersion = C.CString(version)

const (
	maxPixels = 1 << 26 // the codec's limit
	modes     = 3
)

// encoders holds a pool for each mode, decoders one: their buffers are reused.
var (
	encoders [modes]sync.Pool
	decoders sync.Pool
)

func init() {
	for m := range modes {
		encoders[m].New = func() any { return newEncoder(babe.Mode(m)) }
	}
	decoders.New = func() any { return babe.NewDecoder() }
}

// newEncoder is an encoder set as the command line's modes are.
func newEncoder(mode babe.Mode) *babe.Encoder {
	e := babe.NewEncoder()
	e.Mode = mode
	if mode == babe.ModeSplit {
		e.LumaSplit, e.ChromaSplit, e.JointSplit = true, true, true
		e.TextNN, e.Blend = true, true
	}
	e.BTCLeaves, e.BTCFine, e.Fast = true, true, true
	return e
}

func main() {}

// fail hands err over as a C string and is the call's result.
func fail(cerr **C.char, err error) C.int {
	if cerr != nil {
		*cerr = C.CString(err.Error())
	}
	return 1
}

// guard turns a panic into an error.
func guard(err *error) {
	if r := recover(); r != nil {
		*err = fmt.Errorf("babe: %v", r)
	}
}

// cBytes is b copied to C's memory.
func cBytes(b []byte) (unsafe.Pointer, error) {
	p := C.malloc(C.size_t(max(1, len(b))))
	if p == nil {
		return nil, errors.New("babe: out of memory")
	}
	copy(unsafe.Slice((*byte)(p), len(b)), b)
	return p, nil
}

//export babe_encode
func babe_encode(rgba *C.uint8_t, width, height, stride, mode, quality, grey C.int, out **C.uint8_t, outSize *C.size_t, cerr **C.char) C.int {
	if cerr != nil {
		*cerr = nil
	}
	if out == nil || outSize == nil {
		return fail(cerr, errors.New("babe: out and out_size must not be NULL"))
	}
	*out, *outSize = nil, 0
	p, n, err := encode(unsafe.Pointer(rgba), int(width), int(height), int(stride), int(mode), int(quality), grey != 0)
	if err != nil {
		return fail(cerr, err)
	}
	*out, *outSize = (*C.uint8_t)(p), C.size_t(n)
	return 0
}

func encode(rgba unsafe.Pointer, w, h, stride, mode, quality int, grey bool) (p unsafe.Pointer, n int, err error) {
	defer guard(&err)
	if rgba == nil || w <= 0 || h <= 0 || w > maxPixels || h > maxPixels || w*h > maxPixels {
		return nil, 0, fmt.Errorf("babe: invalid picture %dx%d", w, h)
	}
	if stride == 0 {
		stride = 4 * w
	}
	if stride < 4*w {
		return nil, 0, fmt.Errorf("babe: stride %d under %d", stride, 4*w)
	}
	if mode < 0 || mode >= modes {
		return nil, 0, fmt.Errorf("babe: invalid mode %d", mode)
	}
	if quality < 0 || quality > 100 {
		return nil, 0, fmt.Errorf("babe: invalid quality %d", quality)
	}
	src := unsafe.Slice((*byte)(rgba), (h-1)*stride+4*w)
	pix := make([]byte, 4*w*h)
	opaque := true
	for y := range h {
		row := pix[4*w*y : 4*w*(y+1)]
		copy(row, src[y*stride:])
		for x := 3; opaque && x < len(row); x += 4 {
			opaque = row[x] == 255
		}
	}
	var img image.Image = &image.RGBA{Pix: pix, Stride: 4 * w, Rect: image.Rect(0, 0, w, h)}
	if !opaque {
		img = &image.NRGBA{Pix: pix, Stride: 4 * w, Rect: image.Rect(0, 0, w, h)}
	}
	e := encoders[mode].Get().(*babe.Encoder)
	b, err := e.Encode(img, quality, grey)
	if err != nil {
		return nil, 0, err
	}
	if p, err = cBytes(b); err != nil {
		return nil, 0, err
	}
	n = len(b)
	encoders[mode].Put(e) // not after an error or a panic
	return p, n, nil
}

//export babe_decode
func babe_decode(data *C.uint8_t, size C.size_t, rgba **C.uint8_t, width, height *C.int, cerr **C.char) C.int {
	if cerr != nil {
		*cerr = nil
	}
	if rgba == nil || width == nil || height == nil {
		return fail(cerr, errors.New("babe: rgba, width and height must not be NULL"))
	}
	*rgba, *width, *height = nil, 0, 0
	if data == nil || size == 0 || uint64(size) > math.MaxInt32 {
		return fail(cerr, errors.New("babe: invalid file size"))
	}
	p, w, h, err := decode(unsafe.Slice((*byte)(unsafe.Pointer(data)), int(size)))
	if err != nil {
		return fail(cerr, err)
	}
	*rgba, *width, *height = (*C.uint8_t)(p), C.int(w), C.int(h)
	return 0
}

func decode(data []byte) (p unsafe.Pointer, w, h int, err error) {
	defer guard(&err)
	d := decoders.Get().(*babe.Decoder)
	im, err := d.Decode(data, false)
	if err != nil {
		return nil, 0, 0, err
	}
	w, h = im.Rect.Dx(), im.Rect.Dy()
	pix := im.Pix
	if im.Stride != 4*w {
		pix = make([]byte, 4*w*h)
		for y := range h {
			copy(pix[4*w*y:4*w*(y+1)], im.Pix[y*im.Stride:])
		}
	}
	if p, err = cBytes(pix[:4*w*h]); err != nil {
		return nil, 0, 0, err
	}
	decoders.Put(d)
	return p, w, h, nil
}

//export babe_free
func babe_free(p unsafe.Pointer) { C.free(p) }

//export babe_version
func babe_version() *C.char { return cVersion }
