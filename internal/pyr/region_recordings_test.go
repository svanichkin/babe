package pyr

import (
	"bufio"
	"encoding/binary"
	"flag"
	"image"
	"io"
	"math"
	"os"
	"path/filepath"
	"slices"
	"testing"
	"time"
)

var recordingMap = flag.Bool("pyr-map", true, "include temperature map rendering in the region recording benchmark")

// Run with -bench '^BenchmarkRegionRecordings$' -benchtime=1x.
// Each iteration starts with empty caches and reads one complete recording.
func BenchmarkRegionRecordings(b *testing.B) {
	for _, name := range []string{"call1", "call2"} {
		b.Run(name, func(b *testing.B) {
			file, err := os.Open(filepath.Join("..", "..", "dataset", "video", name+".frames"))
			if os.IsNotExist(err) {
				b.Skip("recording unavailable")
			}
			if err != nil {
				b.Fatal(err)
			}
			defer file.Close()
			var frames, wire, changed, cached, texture, samples int64
			var mapped, groupedSavings int64
			var squared float64
			var latency []time.Duration
			var elapsed, mapTime time.Duration
			for n := 0; n < b.N; n++ {
				if _, err := file.Seek(0, io.SeekStart); err != nil {
					b.Fatal(err)
				}
				in := bufio.NewReader(file)
				var enc RegionEncoder
				var dec RegionDecoder
				var frame *image.YCbCr
				var raw []byte
				for {
					var header [4]byte
					if _, err := io.ReadFull(in, header[:]); err == io.EOF {
						break
					} else if err != nil {
						b.Fatal(err)
					}
					w, h := int(binary.LittleEndian.Uint16(header[:2])), int(binary.LittleEndian.Uint16(header[2:]))
					if !dimensions(w, h) {
						b.Fatalf("invalid frame size %dx%d", w, h)
					}
					if frame == nil || frame.Rect.Dx() != w || frame.Rect.Dy() != h {
						frame = image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
						raw = make([]byte, 3*w*h)
					}
					if _, err := io.ReadFull(in, raw); err != nil {
						b.Fatal(err)
					}
					for i := range frame.Y {
						frame.Y[i], frame.Cb[i], frame.Cr[i] = raw[3*i], raw[3*i+1], raw[3*i+2]
					}
					started := time.Now()
					packet, err := enc.Encode(frame, 100)
					if err != nil {
						b.Fatal(err)
					}
					if len(packet) > 0 {
						ack, err := dec.Decode(packet)
						if err != nil {
							b.Fatal(err)
						}
						enc.Acknowledge(ack)
						wire += int64(len(packet) + 1 + len(ack))
					}
					mapStart := time.Now()
					if *recordingMap {
						enc.TemperatureMap()
						mapped += int64(enc.Stats.MapCoveredPixels)
					}
					finished := time.Now()
					mapTime += finished.Sub(mapStart)
					frameTime := finished.Sub(started)
					elapsed += frameTime
					latency = append(latency, frameTime)
					if !matches(planes(enc.Picture()), planes(dec.Picture()), 0) {
						b.Fatalf("frame %d differs between peers", frames)
					}
					for i, v := range frame.Y {
						d := float64(v) - float64(dec.Picture().Y[i])
						squared += d * d
					}
					p := enc.Stats.Payload
					groupedSavings += int64(p.AddressSavings)
					changed += int64(p.UpdatedPixels)
					cached += int64(p.DictionaryUpdates())
					texture += int64(p.CachedUpdates + p.ShapeUpdates)
					frames++
					samples += int64(w * h)
				}
			}
			if frames == 0 || changed == 0 {
				b.Fatal("recording has no updates")
			}
			slices.Sort(latency)
			b.ReportMetric(float64(elapsed)/1e6/float64(frames), "ms/frame")
			b.ReportMetric(float64(latency[(len(latency)*95-1)/100])/1e6, "ms/frame-p95")
			b.ReportMetric(float64(latency[(len(latency)*99-1)/100])/1e6, "ms/frame-p99")
			if *recordingMap {
				b.ReportMetric(100*float64(mapped)/float64(samples), "%frame-cache-map")
				b.ReportMetric(float64(mapTime)/1e6/float64(frames), "ms/map")
			}
			b.ReportMetric(float64(groupedSavings)/float64(frames), "grouped-B/frame")
			b.ReportMetric(float64(wire)*30/(1024*float64(frames)), "KiB/s@30fps")
			b.ReportMetric(100*float64(cached)/float64(changed), "%updated-from-cache")
			b.ReportMetric(100*float64(texture)/float64(changed), "%updated-from-textures")
			b.ReportMetric(10*math.Log10(255*255*float64(samples)/squared), "dB-Y")
		})
	}
}
