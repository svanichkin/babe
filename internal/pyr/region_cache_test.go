package pyr

import (
	"image"
	"image/color"
	"math/rand/v2"
	"testing"
)

func cacheFrame(w, h, ox, oy int) *image.YCbCr {
	im := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			i := y*w + x
			im.Y[i], im.Cb[i], im.Cr[i] = byte(70+(x+y)%12), 120, 135
			if x >= ox && x < ox+13 && y >= oy && y < oy+11 {
				im.Y[i], im.Cb[i], im.Cr[i] = byte(180+(x+y)%30), 155, 170
			}
		}
	}
	return im
}

func TestRegionCacheTracksCameraPan(t *testing.T) {
	var enc RegionEncoder
	var dec RegionDecoder
	bounds := image.Rect(0, 0, 97, 71)
	scene := image.NewYCbCr(image.Rect(0, 0, 160, 128), image.YCbCrSubsampleRatio444)
	random := rand.New(rand.NewPCG(1, 2))
	for i := range scene.Y {
		scene.Y[i], scene.Cb[i], scene.Cr[i] = byte(random.Uint32()), 126, 139
	}
	encode := func(frame *image.YCbCr) int {
		t.Helper()
		packet, err := enc.Encode(frame, 100)
		if err != nil {
			t.Fatal(err)
		}
		if len(packet) > 0 {
			ack, err := dec.Decode(packet)
			if err != nil {
				t.Fatal(err)
			}
			enc.Acknowledge(ack)
		}
		if !matches(planes(enc.Picture()), planes(dec.Picture()), 0) ||
			!matches(planes(copyFrame(nil, frame)), planes(dec.Picture()), 4) {
			t.Fatal("pan reconstruction is out of tolerance")
		}
		return len(packet)
	}
	start := image.Pt(30, 28)
	for range thermalFrames {
		encode(scene.SubImage(bounds.Add(start)).(*image.YCbCr))
	}
	var id uint64
	for _, s := range enc.slots {
		if s.ack && s.rect() == bounds {
			id = s.id
		}
	}
	if id == 0 {
		t.Fatal("no acknowledged background")
	}
	for _, offset := range []image.Point{image.Pt(13, -9), image.Pt(27, -15), image.Pt(15, -2)} {
		before := enc.Stats.Uses
		size := encode(scene.SubImage(bounds.Add(start).Sub(offset)).(*image.YCbCr))
		s := enc.slots[id%regionSlots]
		if s.at != offset || s.id != id || !s.visible || enc.Stats.Uses <= before {
			t.Fatalf("offset %v: cached region at %v, id %d, visible %v, uses %d", offset, s.at, s.id, s.visible, enc.Stats.Uses)
		}
		if size >= 2*bounds.Dx()*bounds.Dy()/3 {
			t.Fatalf("pan sent %d bytes; expected a cache reference and the exposed edges", size)
		}
		heat := enc.TemperatureMap()
		green := color.RGBA{G: 220, A: 255}
		if heat.RGBAAt(50, 30) != green {
			t.Fatal("cache overlay does not follow the translated footprint")
		}
	}
	blank := image.NewYCbCr(bounds, image.YCbCrSubsampleRatio444)
	encode(blank)
	if enc.slots[id%regionSlots].visible {
		t.Fatal("obsolete region still appears on the heat map")
	}
	for range cacheTTL {
		encode(blank)
	}
	if enc.slots[id%regionSlots].id == id || enc.Stats.Expired == 0 {
		t.Fatal("obsolete region did not expire")
	}
}

func TestRegionCacheCountsReplacementAtCapacity(t *testing.T) {
	bounds := image.Rect(0, 0, 16, 16)
	enc := RegionEncoder{bounds: bounds, pending: make(map[uint64][]uint64)}
	for i := range enc.slots {
		if slotCapacity(i) == 4096 {
			enc.slots[i].id = uint64(regionSlots + i)
			enc.Stats.Entries++
		}
	}
	before := enc.Stats.Entries
	enc.serial = 1
	im := image.NewYCbCr(bounds, image.YCbCrSubsampleRatio444)
	b := enc.save(nil, bounds, planes(im))
	if enc.Stats.Entries != before || enc.Stats.Replaced != 1 || len(b) != enc.Stats.Payload.Definitions {
		t.Fatalf("incorrect replacement accounting: %+v", enc.Stats)
	}
}

func TestRegionCacheMergesColdNeighborsAfterAck(t *testing.T) {
	var enc RegionEncoder
	var dec RegionDecoder
	im := cacheFrame(131, 85, -20, -20)
	w := im.Rect.Dx()
	active := copyFrame(nil, im)
	for y := 0; y < im.Rect.Dy(); y++ {
		for x := 51; x < 80; x++ {
			active.Y[y*w+x] += 80
		}
	}
	step := func(frame *image.YCbCr) []byte {
		t.Helper()
		packet, err := enc.Encode(frame, 100)
		if err != nil {
			t.Fatal(err)
		}
		var ack []byte
		if len(packet) != 0 {
			ack, err = dec.Decode(packet)
			if err != nil {
				t.Fatal(err)
			}
		}
		if !matches(planes(enc.Picture()), planes(dec.Picture()), 0) {
			t.Fatal("merged cache changed the decoded picture")
		}
		return ack
	}
	enc.DisableCache = true
	enc.Acknowledge(step(im))
	enc.DisableCache = false
	for i := range thermalFrames {
		frame := im
		if i%2 != 0 {
			frame = active
		}
		enc.Acknowledge(step(frame))
	}
	if enc.Stats.Entries < 2 {
		t.Fatalf("got %d entries while the cold regions were separated", enc.Stats.Entries)
	}
	for range thermalFrames + 40 {
		ack := step(im)
		if enc.merge.id == 0 {
			enc.Acknowledge(ack)
			continue
		}
		merged := enc.merge
		for _, id := range merged.children {
			if enc.slots[id%regionSlots].id != id {
				t.Fatal("old ID retired before the acknowledgement")
			}
		}
		enc.Acknowledge(ack)
		slot := enc.slots[merged.id%regionSlots]
		if enc.Stats.Merged != 1 || !slot.ack || slot.rect() != im.Rect {
			t.Fatalf("merge not committed: %+v", enc.Stats)
		}
		for _, id := range merged.children {
			if enc.slots[id%regionSlots].id == id {
				t.Fatal("merged child still occupies a slot")
			}
		}
		return
	}
	t.Fatal("stable neighbors were never merged")
}

func TestRegionLearnsRepeatingHotUpdates(t *testing.T) {
	var enc RegionEncoder
	var dec RegionDecoder
	base := cacheFrame(97, 71, -20, -20)
	moving := cacheFrame(97, 71, 41, 22)
	step := func(im *image.YCbCr) int {
		t.Helper()
		packet, err := enc.Encode(im, 100)
		if err != nil {
			t.Fatal(err)
		}
		ack, err := dec.Decode(packet)
		if err != nil {
			t.Fatal(err)
		}
		enc.Acknowledge(ack)
		if !matches(planes(enc.Picture()), planes(dec.Picture()), 0) {
			t.Fatal("decoder diverged")
		}
		return len(packet)
	}
	step(base)
	first := step(moving)
	if enc.Stats.Learned != 0 {
		t.Fatal("first observation created a shared prototype")
	}
	step(base)
	step(moving)
	if enc.Stats.Learned == 0 {
		t.Fatal("recurring hot variation was never promoted")
	}
	step(base)
	repeated := step(moving)
	p := enc.Stats.Payload
	if p.References == 0 || p.Pixels != 0 || repeated >= first {
		t.Fatalf("first packet %d, repeat %d, payload %+v", first, repeated, p)
	}
	t.Logf("hot update: %d bytes first, %d bytes after acknowledgement", first, repeated)
}

func TestRegionQ100SkipsSmallCameraNoise(t *testing.T) {
	var enc RegionEncoder
	var dec RegionDecoder
	im := image.NewYCbCr(image.Rect(0, 0, 49, 37), image.YCbCrSubsampleRatio444)
	for i := range im.Y {
		im.Y[i], im.Cb[i], im.Cr[i] = 100, 120, 140
	}
	b, err := enc.Encode(im, 100)
	if err != nil {
		t.Fatal(err)
	}
	ack, err := dec.Decode(b)
	if err != nil {
		t.Fatal(err)
	}
	enc.Acknowledge(ack)
	for i := range 2 * thermalFrames {
		for j := range im.Y {
			im.Y[j] = byte(98 + (i+j)%5)
		}
		b, err := enc.Encode(im, 100)
		if err != nil || len(b) != 0 {
			t.Fatalf("small noise sent %d bytes at frame %d: %v", len(b), i, err)
		}
	}
}

func TestColdRectanglesRejectsScanlineStrips(t *testing.T) {
	const w, h = 97, 71
	want := image.Rect(13, 19, 38, 49)
	mask := make([]byte, w*h)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			if y < 6 || image.Pt(x, y).In(want) {
				mask[y*w+x] = 1
			}
		}
	}
	got := coldRectangles(mask, w, h)
	if len(got) != 1 || got[0] != want {
		t.Fatalf("got %v, want [%v]", got, want)
	}
}

func TestRegionThermalMapIgnoresIsolatedNoise(t *testing.T) {
	const w, h = 37, 23
	im := cacheFrame(w, h, -20, -20)
	noisy := copyFrame(nil, im)
	specks := [...]image.Point{image.Pt(0, 0), image.Pt(17, 4), image.Pt(w-1, h-1)}
	for _, p := range specks {
		noisy.Y[p.Y*w+p.X] += 40
	}
	motion := image.Rect(9, 11, 13, 14)
	for y := motion.Min.Y; y < motion.Max.Y; y++ {
		for x := motion.Min.X; x < motion.Max.X; x++ {
			noisy.Y[y*w+x] += 40
		}
	}
	enc := RegionEncoder{DisableCache: true}
	step := func(frame *image.YCbCr) {
		t.Helper()
		if _, err := enc.Encode(frame, 100); err != nil {
			t.Fatal(err)
		}
	}
	for i := range thermalFrames {
		if i%2 == 0 {
			step(im)
		} else {
			step(noisy)
		}
	}
	heat := enc.TemperatureMap()
	for _, p := range specks {
		if heat.RGBAAt(p.X, p.Y).R != 0 {
			t.Fatalf("isolated camera noise at %v heated the map", p)
		}
	}
	if got := enc.Stats.ColdPixels; got != w*h-motion.Dx()*motion.Dy() {
		t.Fatalf("unexpected cold pixel count: %d", got)
	}
	if heat.RGBAAt(10, 12).R != 255 {
		t.Fatal("coherent motion did not heat the map")
	}
	for range thermalFrames {
		step(noisy)
	}
	if enc.TemperatureMap().RGBAAt(10, 12).R != 0 || enc.Stats.ColdPixels != w*h {
		t.Fatal("old motion did not leave the thermal window")
	}
}

func TestRegionSchedulesColdAndHotUpdates(t *testing.T) {
	const w, h = 53, 41
	im := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
	for i := range im.Y {
		im.Y[i], im.Cb[i], im.Cr[i] = 100, 120, 140
	}
	var enc RegionEncoder
	var dec RegionDecoder
	step := func(frame *image.YCbCr) {
		t.Helper()
		b, err := enc.Encode(frame, 20)
		if err != nil {
			t.Fatal(err)
		}
		if len(b) == 0 {
			return
		}
		ack, err := dec.Decode(b)
		if err != nil {
			t.Fatal(err)
		}
		enc.Acknowledge(ack)
	}
	for range thermalFrames {
		step(im)
	}
	if enc.Stats.Entries == 0 {
		t.Fatal("cold background not cached")
	}
	const cold = 7*w + 3
	minor := copyFrame(nil, im)
	minor.Y[cold] += 14
	step(minor)
	step(im)
	for range coldUpdateDelay - 1 {
		step(minor)
		if dec.Picture().Y[cold] != 100 {
			t.Fatal("small cold update sent before it persisted")
		}
	}
	step(minor)
	if dec.Picture().Y[cold] != 120 {
		t.Fatal("persistent cold update did not reach the receiver")
	}
	moving := copyFrame(nil, minor)
	for y := 20; y < 25; y++ {
		for x := 22; x < 27; x++ {
			moving.Y[y*w+x] = 120
		}
	}
	const abrupt = 9*w + 43
	moving.Y[abrupt] = 160
	step(moving)
	if dec.Picture().Y[22*w+24] != 120 || dec.Picture().Y[abrupt] != 160 {
		t.Fatal("motion or large difference was delayed")
	}
}

func TestRegionCacheReusesNoisyPanWithoutResidual(t *testing.T) {
	bounds := image.Rect(0, 0, 109, 83)
	scene := image.NewYCbCr(image.Rect(0, 0, 150, 120), image.YCbCrSubsampleRatio444)
	random := rand.New(rand.NewPCG(91, 33))
	src := planes(scene)
	for _, plane := range src.p {
		for i := range plane {
			plane[i] = byte(16 + random.IntN(224))
		}
	}
	frame := func(at image.Point) *image.YCbCr {
		im := copyFrame(nil, scene.SubImage(bounds.Add(at)).(*image.YCbCr))
		for _, plane := range planes(im).p {
			for i := range plane {
				plane[i] = byte(int(plane[i]) + random.IntN(3) - 1)
			}
		}
		return im
	}
	var cached, plain RegionEncoder
	plain.DisableCache = true
	var cachedDecoder, plainDecoder RegionDecoder
	encode := func(enc *RegionEncoder, dec *RegionDecoder, im *image.YCbCr) int {
		t.Helper()
		b, err := enc.Encode(im, 100)
		if err != nil {
			t.Fatal(err)
		}
		payload := enc.Stats.Payload
		if len(b) > 0 {
			ack, err := dec.Decode(b)
			if err != nil {
				t.Fatal(err)
			}
			enc.Acknowledge(ack)
			accounted := regionHeader + payload.Pixels + payload.References +
				payload.Definitions + payload.Moves + payload.Refinements - payload.PackingSavings
			if len(b) != accounted {
				t.Fatalf("packet is %d bytes, accounted for %d", len(b), accounted)
			}
		}
		if !matches(planes(enc.Picture()), planes(dec.Picture()), 0) ||
			!matches(planes(im), planes(dec.Picture()), 4) {
			t.Fatal("noisy pan reconstruction is out of tolerance")
		}
		return len(b)
	}
	start := image.Pt(18, 18)
	for range thermalFrames {
		im := frame(start)
		encode(&cached, &cachedDecoder, im)
		encode(&plain, &plainDecoder, im)
	}
	im := frame(start.Add(image.Pt(11, -9)))
	a := encode(&cached, &cachedDecoder, im)
	b := encode(&plain, &plainDecoder, im)
	p := cached.Stats.Payload
	if p.ReferencedPixels < bounds.Dx()*bounds.Dy()/2 || a >= 3*bounds.Dx()*bounds.Dy()/2 {
		t.Fatalf("cached packet %d, baseline %d, payload %+v", a, b, p)
	}
	t.Logf("q100 noisy pan: %d bytes cached, %d without cache", a, b)
}

func TestRegionCacheReusesAcknowledgedColdArea(t *testing.T) {
	var enc RegionEncoder
	var dec RegionDecoder
	background := cacheFrame(64, 48, -20, -20)
	for i := 0; i < thermalFrames; i++ {
		packet, err := enc.Encode(background, 100)
		if err != nil {
			t.Fatal(err)
		}
		if len(packet) == 0 {
			continue
		}
		ack, err := dec.Decode(packet)
		if err != nil {
			t.Fatal(err)
		}
		enc.Acknowledge(ack)
	}
	if enc.Stats.Entries == 0 {
		t.Fatal("stable full-resolution area was not cached")
	}
	object := cacheFrame(64, 48, 9, 13)
	changed, err := enc.Encode(object, 100)
	if err != nil {
		t.Fatal(err)
	}
	ack, err := dec.Decode(changed)
	if err != nil {
		t.Fatal(err)
	}
	enc.Acknowledge(ack)
	before := enc.Stats.Uses
	returned, err := enc.Encode(background, 100)
	if err != nil {
		t.Fatal(err)
	}
	if _, err := dec.Decode(returned); err != nil {
		t.Fatal(err)
	}
	if enc.Stats.Uses <= before {
		t.Fatal("returned background did not use the cache")
	}
	if len(returned) >= len(changed) {
		t.Fatalf("cached return is not smaller: return=%d changed=%d", len(returned), len(changed))
	}
}

func TestThermalHierarchyRetainsAndReusesHotRegion(t *testing.T) {
	base := cacheFrame(95, 69, -20, -20)
	active := copyFrame(nil, base)
	zone := image.Rect(29, 17, 52, 34)
	for y := zone.Min.Y; y < zone.Max.Y; y++ {
		for x := zone.Min.X; x < zone.Max.X; x++ {
			active.Y[y*active.YStride+x] = byte(160 + (x*7+y*3)%75)
		}
	}
	var enc RegionEncoder
	var dec RegionDecoder
	frame := func(im *image.YCbCr) {
		t.Helper()
		b, err := enc.Encode(im, 100)
		if err != nil {
			t.Fatal(err)
		}
		if len(b) > 0 {
			ack, err := dec.Decode(b)
			if err != nil {
				t.Fatal(err)
			}
			enc.Acknowledge(ack)
		}
		if !matches(planes(enc.Picture()), planes(dec.Picture()), 0) {
			t.Fatal("decoder diverged")
		}
	}
	var leaf *thermalRegion
	saves := 0
	for i := 0; i < 2*thermalFrames; i++ {
		if i%2 == 0 {
			frame(base)
		} else {
			frame(active)
		}
		if i < thermalFrames {
			continue
		}
		n := enc.tree
		for n.children[0] != nil {
			if zone.Min.In(n.children[0].r) {
				n = n.children[0]
			} else {
				n = n.children[1]
			}
		}
		if n.r != zone || !n.hot {
			t.Fatalf("hot leaf %v, expected %v", n.r, zone)
		}
		if leaf == nil {
			leaf = n
			saves = enc.Stats.Saves
		}
		if leaf != n {
			t.Fatal("stable heat-map leaf was recreated")
		}
		if enc.Stats.Payload.HotReferencedPixels < zone.Dx()*zone.Dy() || enc.Stats.Payload.Pixels != 0 {
			t.Fatalf("repeated hot pose: %+v", enc.Stats.Payload)
		}
	}
	if enc.Stats.Saves != saves {
		t.Fatalf("%d redundant saves", enc.Stats.Saves-saves)
	}
	for range thermalFrames + 8 {
		frame(base)
	}
	if enc.tree.hot || enc.tree.children[0] != nil {
		t.Fatal("cooled children did not coalesce")
	}
}

func TestRegionNoisyStaticBlinkAndSlowChange(t *testing.T) {
	const w, h = 96, 64
	im := image.NewYCbCr(image.Rect(0, 0, w, h), image.YCbCrSubsampleRatio444)
	rng := rand.New(rand.NewPCG(387, 11))
	var enc RegionEncoder
	var dec RegionDecoder
	eye := image.Rect(31, 22, 44, 25)
	drift := image.Rect(54, 39, 72, 54)
	frame := func(closed bool, offset int) int {
		t.Helper()
		for y := 0; y < h; y++ {
			for x := 0; x < w; x++ {
				v := 100
				if closed && image.Pt(x, y).In(eye) {
					v -= 48
				}
				if image.Pt(x, y).In(drift) {
					v += offset
				}
				i := y*w + x
				im.Y[i] = byte(v + rng.IntN(17) - 8)
				im.Cb[i] = byte(128 + rng.IntN(9) - 4)
				im.Cr[i] = 128
			}
		}
		b, err := enc.Encode(im, 100)
		if err != nil {
			t.Fatal(err)
		}
		if len(b) > 0 {
			ack, err := dec.Decode(b)
			if err != nil {
				t.Fatal(err)
			}
			enc.Acknowledge(ack)
		}
		if !matches(planes(enc.Picture()), planes(dec.Picture()), 0) {
			t.Fatal("decoder diverged")
		}
		return len(b)
	}
	for range thermalFrames {
		frame(false, 0)
	}
	before := enc.Stats.Learned
	var sent int
	for range thermalFrames {
		sent += frame(false, 0)
	}
	if sent > 512 || enc.Stats.Learned != before {
		t.Fatalf("static camera noise: %d bytes, %d new variants", sent, enc.Stats.Learned-before)
	}
	frame(true, 0)
	if dec.Picture().Y[23*w+37] > 66 {
		t.Fatal("blink was missed")
	}
	frame(false, 0)
	if dec.Picture().Y[23*w+37] < 85 {
		t.Fatal("reopening was missed")
	}
	for offset := 1; offset <= 32; offset++ {
		frame(false, offset)
	}
	if dec.Picture().Y[46*w+62] < 117 {
		t.Fatal("slow change was missed")
	}
}

func TestRegionDictionaryIgnoresLocalCameraNoise(t *testing.T) {
	r := image.Rect(0, 0, 16, 16)
	e := RegionEncoder{bounds: r, quality: 100, cameraNoise: cameraNoise{stride: 1, levels: [][3]uint16{{20 * 16, 0, 0}}}}
	im := image.NewYCbCr(r, image.YCbCrSubsampleRatio444)
	for i := range im.Y {
		im.Y[i] = 100
	}
	e.saveVariant(nil, r, planes(im))
	im.Y[5*16+5] += 16
	if b := e.saveVariant(nil, r, planes(im)); len(b) != 0 {
		t.Fatal("isolated noise became a dictionary variant")
	}
	for y := 4; y < 8; y++ {
		for x := 4; x < 8; x++ {
			im.Y[y*16+x] = 116
		}
	}
	if b := e.saveVariant(nil, r, planes(im)); len(b) == 0 {
		t.Fatal("coherent change was lost")
	}
}
