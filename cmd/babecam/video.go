package main

import (
	"bufio"
	"bytes"
	"encoding/binary"
	"errors"
	"fmt"
	"image"
	"io"
	"math"
	"os/exec"
	"strings"
	"sync"
	"time"
)

// Video codecs through ffmpeg, set up as for a call: no B-frames and no
// lookahead (each frame leaves the encoder at once), a keyframe every
// videoGOP frames, 4:2:0. One ffmpeg encodes the camera's frames, a second
// decodes the stream; the bytes between them are counted (IVF's frame
// headers not). A change of quality or size starts a new stream.
const videoGOP = 300

func videoCodecs() []codec {
	crf := func(q, hi int) string { return fmt.Sprint(int(math.Round(float64(hi) * float64(100-q) / 100))) }
	g := fmt.Sprint(videoGOP)
	return []codec{
		&videoCodec{label: "H.264 video (x264 veryfast)", format: "h264", opts: func(q int) []string {
			return []string{"-c:v", "libx264", "-preset", "veryfast", "-tune", "zerolatency", "-crf", crf(q, 51), "-g", g}
		}},
		&videoCodec{label: "H.265 video (x265 veryfast)", format: "hevc", opts: func(q int) []string {
			return []string{"-c:v", "libx265", "-preset", "veryfast", "-tune", "zerolatency", "-crf", crf(q, 51), "-g", g, "-x265-params", "log-level=none"}
		}},
		&videoCodec{label: "VP8 video (libvpx realtime)", format: "ivf", opts: func(q int) []string {
			return []string{"-c:v", "libvpx", "-deadline", "realtime", "-cpu-used", "8", "-lag-in-frames", "0", "-qmin", "0", "-crf", fmt.Sprint(4 + int(math.Round(59*float64(100-q)/100))), "-b:v", "50M", "-g", g}
		}},
		&videoCodec{label: "VP9 video (libvpx realtime)", format: "ivf", opts: func(q int) []string {
			return []string{"-c:v", "libvpx-vp9", "-deadline", "realtime", "-cpu-used", "8", "-row-mt", "1", "-lag-in-frames", "0", "-crf", crf(q, 63), "-b:v", "0", "-g", g}
		}},
		&videoCodec{label: "AV1 video (SVT-AV1 preset 10)", format: "ivf", opts: func(q int) []string {
			return []string{"-c:v", "libsvtav1", "-preset", "10", "-crf", fmt.Sprint(1 + int(math.Round(62*float64(100-q)/100))), "-g", g, "-svtav1-params", "pred-struct=1:rtc=1:svt-log-level=1"}
		}},
		&videoCodec{label: "H.264 video (VideoToolbox, hardware)", format: "h264", opts: func(q int) []string {
			return []string{"-c:v", "h264_videotoolbox", "-realtime", "1", "-allow_sw", "0", "-q:v", fmt.Sprint(max(1, q)), "-g", g}
		}},
		&videoCodec{label: "HEVC video (VideoToolbox, hardware)", format: "hevc", opts: func(q int) []string {
			return []string{"-c:v", "hevc_videotoolbox", "-realtime", "1", "-allow_sw", "0", "-q:v", fmt.Sprint(max(1, q)), "-g", g}
		}},
	}
}

type videoCodec struct {
	label, format string // format: ffmpeg's muxer, h264, hevc or ivf
	opts          func(q int) []string
	s             *videoStream
	shown         int               // the decoded frames already returned
	shownNo       int               // through a simulated path: the number of the frame shown (-1: none)
	written       int               // the frames given to the encoder
	srcs          [videoKeep][]byte // the luma of the last frames given, by number
}

// videoKeep is how many source frames are kept to measure the decoded ones
// against (the coders hold up to about 8; a simulated path delays frames by
// up to some seconds).
const videoKeep = 256

// source is the luma of the frame the last returned picture was made of
// (nil: no longer kept).
func (c *videoCodec) source() []byte {
	if c.s != nil && c.s.path != nil {
		if c.shownNo < 0 || c.written-c.shownNo >= videoKeep {
			return nil
		}
		return c.srcs[c.shownNo%videoKeep]
	}
	if c.shown <= 0 || c.written-c.shown >= videoKeep {
		return nil
	}
	return c.srcs[(c.shown-1)%videoKeep]
}

func (c *videoCodec) name() string { return c.label }

// netStatus is the simulated path and the stream, "" without one.
func (c *videoCodec) netStatus() string {
	if c.s == nil || c.s.path == nil {
		return ""
	}
	return c.s.status()
}

// stop ends the stream (another codec was picked).
func (c *videoCodec) stop() {
	if c.s != nil {
		c.s.stop()
		c.s = nil
	}
}

func (c *videoCodec) run(frame *image.YCbCr, rgba *image.RGBA, q int) (*image.RGBA, int, error) {
	w, h := rgba.Rect.Dx(), rgba.Rect.Dy()
	if c.s == nil || c.s.w != w || c.s.h != h || c.s.q != q || c.s.sc != netChoice {
		c.stop()
		s, err := startVideo(c.format, c.opts(q), w, h, q, netChoice)
		if err != nil {
			return nil, 0, err
		}
		c.s, c.shown, c.shownNo, c.written = s, 0, -1, 0
	}
	s := c.s
	// The frame goes to the encoder through the writer; while the encoder
	// still takes an earlier one, it is dropped (never a wait here).
	select {
	case b := <-s.free:
		copy(b, rgba.Pix[:4*w*h])
		s.feed <- b
		k := c.written % videoKeep
		c.srcs[k] = append(c.srcs[k][:0], frame.Y[:w*h]...)
		c.written++
	default:
	}
	// The newest decoded frame: wait a little for one more than shown. The
	// coders hold a few frames; until the first is out there is nothing to
	// show (nil), the frames go on. A stream that gives no frame for
	// videoStall fails and starts again on the next frame.
	timer := time.NewTimer(100 * time.Millisecond)
	defer timer.Stop()
	for {
		s.mu.Lock()
		im, n, err, last, no, fed := s.latest, s.decoded, s.err, s.lastOut, s.latestNo, s.fed
		s.mu.Unlock()
		// Through a simulated path frames may not come for a while (an
		// outage, a lost keyframe until the next): the stream is stuck only
		// when the decoder took more than a keyframe interval of frames
		// and gave none.
		if err == nil && time.Since(last) > videoStall && (s.path == nil || fed > videoGOP+30) {
			err = errors.New("no frame from the decoder")
		}
		if err != nil {
			err = s.fail(err)
			c.stop()
			return nil, 0, err
		}
		if n > c.shown {
			c.shown, c.shownNo = n, no
			return im, s.takeBytes(), nil
		}
		select {
		case <-s.tick:
		case <-timer.C:
			if im == nil {
				return nil, s.takeBytes(), nil
			}
			c.shownNo = no
			return im, s.takeBytes(), nil
		}
	}
}

// videoStall is how long a stream may give no frame before it is restarted.
const videoStall = 4 * time.Second

type videoStream struct {
	w, h, q  int
	enc, dec *exec.Cmd
	in       io.WriteCloser
	encLog   lockedBuffer
	decLog   lockedBuffer
	tick     chan struct{}
	feed     chan []byte   // frames for the writer
	free     chan []byte   // the writer's buffers, free
	done     chan struct{} // closed by stop

	mu      sync.Mutex
	bytes   int // encoded, not yet reported
	latest  *image.RGBA
	decoded int
	lastOut time.Time // the last decoded frame (or the start)
	err     error

	// through a simulated path (sc: netScenarios, 0 none)
	sc        int
	path      *netPath
	start     time.Time
	units     chan netUnit // sent, on their way to the receiver
	seq       int          // datagrams sent
	frames    int          // frames sent
	sentUnits int
	lostUnits int
	given     []givenFrame  // frames given to the decoder, not yet out
	fed       int           // frames given to the decoder since the last out
	latestNo  int           // the number of the frame latest (-1: none)
	latestAt  time.Duration // when it was sent
}

// netUnit is a datagram of the stream: a frame (no: its number) or the
// stream's headers alone (no -1).
type netUnit struct {
	at, sentAt time.Duration
	seq, no    int
	data       []byte
}

type givenFrame struct {
	no     int
	sentAt time.Duration
}

// videoFrameGap ends a frame of a raw stream: the encoder writes a frame at
// once, the next a frame interval later.
const videoFrameGap = 5 * time.Millisecond

func startVideo(format string, opts []string, w, h, q, sc int) (*videoStream, error) {
	ff, err := lookTool("ffmpeg")
	if err != nil {
		return nil, err
	}
	s := &videoStream{w: w, h: h, q: q, tick: make(chan struct{}, 1),
		feed: make(chan []byte, 1), free: make(chan []byte, 2), done: make(chan struct{}), lastOut: time.Now(), latestNo: -1}
	if sc > 0 {
		s.sc, s.path, s.start, s.units = sc, newNetPath(&netScenarios[sc]), time.Now(), make(chan netUnit, 4096)
	}
	for range 2 {
		s.free <- make([]byte, 4*w*h)
	}
	encArgs := []string{"-hide_banner", "-loglevel", "error", "-nostdin",
		"-f", "rawvideo", "-pix_fmt", "rgba", "-s", fmt.Sprintf("%dx%d", w, h), "-r", "30", "-i", "pipe:0",
		"-pix_fmt", "yuv420p", "-bf", "0"}
	encArgs = append(encArgs, opts...)
	encArgs = append(encArgs, "-flush_packets", "1", "-f", format, "pipe:1")
	s.enc = exec.Command(ff, encArgs...)
	s.dec = exec.Command(ff, "-hide_banner", "-loglevel", "error", "-nostdin",
		"-flags", "low_delay", "-probesize", "32", "-analyzeduration", "0", "-threads", "1",
		"-f", format, "-i", "pipe:0",
		// Each frame out as it is decoded (by default ffmpeg holds them to
		// pace a constant rate).
		"-fps_mode", "passthrough", "-f", "rawvideo", "-pix_fmt", "rgba", "pipe:1")
	s.enc.Stderr, s.dec.Stderr = &s.encLog, &s.decLog
	if s.in, err = s.enc.StdinPipe(); err != nil {
		return nil, err
	}
	encOut, err := s.enc.StdoutPipe()
	if err != nil {
		return nil, err
	}
	decIn, err := s.dec.StdinPipe()
	if err != nil {
		return nil, err
	}
	decOut, err := s.dec.StdoutPipe()
	if err != nil {
		return nil, err
	}
	if err := s.enc.Start(); err != nil {
		return nil, err
	}
	if err := s.dec.Start(); err != nil {
		s.enc.Process.Kill()
		s.enc.Wait()
		return nil, err
	}
	go func() {
		// The writer: a stuck encoder holds it, not the camera's loop.
		for {
			select {
			case <-s.done:
				return
			case b := <-s.feed:
				_, err := s.in.Write(b)
				s.free <- b
				if err != nil {
					s.setErr(err, "encoder input")
					return
				}
			}
		}
	}()
	go func() {
		var err error
		if s.path != nil {
			err = s.relayNet(encOut, decIn, format)
		} else {
			err = s.relay(encOut, decIn, format == "ivf")
		}
		decIn.Close()
		s.setErr(err, "encoder")
	}()
	go func() {
		err := s.readFrames(decOut)
		s.setErr(err, "decoder")
	}()
	return s, nil
}

// relay passes the stream from the encoder to the decoder, counting its
// bytes (an IVF stream's: the frames' payloads only).
func (s *videoStream) relay(r io.Reader, w io.Writer, ivf bool) error {
	br := bufio.NewReaderSize(r, 1<<16)
	if !ivf {
		buf := make([]byte, 1<<16)
		for {
			n, err := br.Read(buf)
			if n > 0 {
				s.addBytes(n)
				if _, e := w.Write(buf[:n]); e != nil {
					return e
				}
			}
			if err != nil {
				return err
			}
		}
	}
	var hdr [32]byte
	if _, err := io.ReadFull(br, hdr[:]); err != nil {
		return err
	}
	if _, err := w.Write(hdr[:]); err != nil {
		return err
	}
	var buf []byte
	for {
		if _, err := io.ReadFull(br, hdr[:12]); err != nil {
			return err
		}
		n := int(binary.LittleEndian.Uint32(hdr[:4]))
		if cap(buf) < 12+n {
			buf = make([]byte, 12+n)
		}
		buf = buf[:12+n]
		copy(buf, hdr[:12])
		if _, err := io.ReadFull(br, buf[12:]); err != nil {
			return err
		}
		s.addBytes(n)
		if _, err := w.Write(buf); err != nil {
			return err
		}
	}
}

// relayNet passes the stream through the simulated path: each frame (an
// IVF frame; in a raw stream what the encoder writes at once) a datagram.
// The receiver gives them to the decoder in order of their numbers, waiting
// up to sayReorderWait for a missing one, as Say's; the encoder hears
// nothing back (no keyframe on request: a loss shows until the next
// keyframe).
func (s *videoStream) relayNet(r io.Reader, w io.Writer, format string) error {
	if format == "ivf" {
		br := bufio.NewReaderSize(r, 1<<16)
		var hdr [32]byte
		if _, err := io.ReadFull(br, hdr[:]); err != nil {
			return err
		}
		if _, err := w.Write(hdr[:]); err != nil { // the file header: not a datagram
			return err
		}
		go s.deliver(w)
		for {
			if _, err := io.ReadFull(br, hdr[:12]); err != nil {
				return err
			}
			n := int(binary.LittleEndian.Uint32(hdr[:4]))
			buf := make([]byte, 12+n)
			copy(buf, hdr[:12])
			if _, err := io.ReadFull(br, buf[12:]); err != nil {
				return err
			}
			s.addBytes(n)
			s.pass(buf, n, true)
		}
	}
	go s.deliver(w)
	type chunk struct {
		b   []byte
		err error
	}
	chunks := make(chan chunk, 64)
	go func() {
		for {
			b := make([]byte, 1<<16)
			n, err := r.Read(b)
			chunks <- chunk{b[:n], err}
			if err != nil {
				return
			}
		}
	}()
	var unit []byte
	gap := time.NewTimer(time.Hour)
	defer gap.Stop()
	for {
		select {
		case <-s.done:
			return nil
		case c := <-chunks:
			if len(c.b) > 0 {
				s.addBytes(len(c.b))
				unit = append(unit, c.b...)
				gap.Reset(videoFrameGap)
			}
			if c.err != nil {
				return c.err
			}
		case <-gap.C:
			if len(unit) > 0 {
				s.pass(unit, len(unit), hasVCL(unit, format))
				unit = nil
			}
		}
	}
}

// hasVCL says whether a piece of an H.264 or HEVC stream holds a picture's
// slice (not only headers).
func hasVCL(b []byte, format string) bool {
	for i := 0; i+3 < len(b); i++ {
		if b[i] != 0 || b[i+1] != 0 || b[i+2] != 1 {
			continue
		}
		h := b[i+3]
		if format == "hevc" && h>>1&0x3f < 32 || format != "hevc" && h&0x1f >= 1 && h&0x1f <= 5 {
			return true
		}
		i += 2
	}
	return false
}

// pass sends a datagram of the stream (n bytes counted; frame: it holds a
// picture) on its way.
func (s *videoStream) pass(b []byte, n int, frame bool) {
	now := time.Since(s.start)
	no := -1
	if frame {
		no = s.frames
		s.frames++
	}
	at, ok := s.path.send(now, n)
	s.mu.Lock()
	s.sentUnits++
	if !ok {
		s.lostUnits++
	}
	s.mu.Unlock()
	u := netUnit{at: at, sentAt: now, seq: s.seq, no: no, data: b}
	s.seq++
	if ok {
		select {
		case s.units <- u:
		case <-s.done:
		}
	}
}

// deliver is the receiver: the datagrams that arrived go to the decoder in
// order of their numbers, a missing one waited for up to sayReorderWait.
func (s *videoStream) deliver(w io.Writer) {
	var pending []netUnit
	last := -1
	tick := time.NewTicker(2 * time.Millisecond)
	defer tick.Stop()
	for {
		select {
		case <-s.done:
			return
		case u := <-s.units:
			pending = append(pending, u)
		case <-tick.C:
		}
		now := time.Since(s.start)
		for {
			next, have, oldest := 0, false, time.Duration(0)
			for k, u := range pending {
				if u.at > now {
					continue
				}
				if !have || u.seq < pending[next].seq {
					next = k
				}
				if !have || u.at < oldest {
					oldest = u.at
				}
				have = true
			}
			if !have {
				break
			}
			u := pending[next]
			if u.seq > last+1 && now-oldest < sayReorderWait {
				break // wait a little for the missing one
			}
			pending = append(pending[:next], pending[next+1:]...)
			if u.seq <= last {
				continue // its turn has passed
			}
			last = u.seq
			if _, err := w.Write(u.data); err != nil {
				s.setErr(err, "decoder input")
				return
			}
			if u.no >= 0 {
				s.mu.Lock()
				s.given = append(s.given, givenFrame{no: u.no, sentAt: u.sentAt})
				if len(s.given) > videoKeep {
					s.given = s.given[1:]
				}
				s.fed++
				s.mu.Unlock()
			}
		}
	}
}

// status is the simulated path and the stream, for the window.
func (s *videoStream) status() string {
	now := time.Since(s.start)
	s.mu.Lock()
	sent, lost, shown, at := s.sentUnits, s.lostUnits, s.latestNo >= 0, s.latestAt
	s.mu.Unlock()
	return fmt.Sprintf("%s · кадров %d, потеряно %d (обратной связи нет: потеря видна до ключевого кадра, он раз в %d с)",
		pathLine(s.path, now, shown, now-at), sent, lost, videoGOP/30)
}

// readFrames takes the decoder's RGBA frames, each into a new image (the
// window may still be showing the one before).
func (s *videoStream) readFrames(r io.Reader) error {
	br := bufio.NewReaderSize(r, 4*s.w*s.h)
	for {
		im := image.NewRGBA(image.Rect(0, 0, s.w, s.h))
		if _, err := io.ReadFull(br, im.Pix); err != nil {
			return err
		}
		s.mu.Lock()
		s.latest = im
		s.decoded++
		if len(s.given) > 0 {
			s.latestNo, s.latestAt = s.given[0].no, s.given[0].sentAt
			s.given = s.given[1:]
		}
		s.fed = 0
		s.lastOut = time.Now()
		s.mu.Unlock()
		select {
		case s.tick <- struct{}{}:
		default:
		}
	}
}

func (s *videoStream) addBytes(n int) {
	s.mu.Lock()
	s.bytes += n
	s.mu.Unlock()
}

func (s *videoStream) takeBytes() int {
	s.mu.Lock()
	defer s.mu.Unlock()
	n := s.bytes
	s.bytes = 0
	return n
}

func (s *videoStream) setErr(err error, who string) {
	if err == nil || errors.Is(err, io.EOF) || errors.Is(err, io.ErrUnexpectedEOF) {
		err = fmt.Errorf("%s stopped", who)
	}
	s.mu.Lock()
	if s.err == nil {
		s.err = err
	}
	s.mu.Unlock()
	select {
	case s.tick <- struct{}{}:
	default:
	}
}

// fail is err with what the ffmpegs said.
func (s *videoStream) fail(err error) error {
	msg := strings.TrimSpace(s.encLog.String() + " " + s.decLog.String())
	if msg != "" {
		return fmt.Errorf("%v: %s", err, msg)
	}
	return err
}

func (s *videoStream) stop() {
	close(s.done)
	for _, c := range []*exec.Cmd{s.enc, s.dec} {
		c.Process.Kill()
		go c.Wait()
	}
	s.in.Close()
}

// lockedBuffer is a bytes.Buffer safe for a writing process and a reader,
// keeping its last 4 KB.
type lockedBuffer struct {
	mu sync.Mutex
	b  bytes.Buffer
}

func (l *lockedBuffer) Write(p []byte) (int, error) {
	l.mu.Lock()
	defer l.mu.Unlock()
	l.b.Write(p)
	if l.b.Len() > 4096 {
		l.b.Next(l.b.Len() - 4096)
	}
	return len(p), nil
}

func (l *lockedBuffer) String() string {
	l.mu.Lock()
	defer l.mu.Unlock()
	return l.b.String()
}
