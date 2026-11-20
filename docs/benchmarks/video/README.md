# Video codecs on a recorded call

`call2_codecs.txt`: one point a line, `codec setting bytes-a-frame luma-PSNR encode-ms-a-frame`,
on the second recorded call (352x288, 300 frames at 30 fps; the frames are private and not here),
measured 2026-11-20 on an Apple M3:

- `babe`: Babe -smooth video as Say runs it (classic.NewVideoEncoder, serial), q10-70; CPU the
  least of 3 runs (scratchpad tool rd2, as rdcurves).
- `say`: Say's cell codec (4x8 cells), from the earlier measurement of the same call.
- `x264`, `x265`, `vp8`, `vp9`, `av1`: ffmpeg (`run_codecs.sh`), low delay as for a call (no
  B-frames: x264/x265 veryfast zerolatency, libvpx realtime cpu-used 8 without lag, SVT-AV1 preset
  10 low delay), one thread, 4:2:0 from the 4:4:4 frames; CPU of the whole ffmpeg run over 300.
  VideoToolbox H.264 (hardware) measured 20.5 dB at every rate: a misalignment in the measurement,
  left out.

PSNR is the luma's, averaged over the frames, against the source frames.

`call2_decode.txt`: `codec setting decode-ms-a-frame`, the same points' decoding CPU a frame, one
thread, least of 3: ffmpeg decoding to nothing (`run_decode.sh`, `time -p`: 10 ms a run, about
0.03 ms a frame; ffmpeg's start included), Babe's video decoder (planes, no RGB) at q10-70 by 5
(scratchpad tool bdec). Say's codec measured again with its decoding (dec.Decode only, no glyphs drawn), q10-100.

2026-11-20: Babe's three video codecs (smooth, classic, Say's cells) as
they are now are in call2_babe.json (ourvid.go.txt: bytes, luma PSNR,
coding and decoding CPU a frame); call2_codecs.txt keeps the others, with
VideoToolbox measured again by run_vt.sh (its frames paired by number:
ffmpeg's psnr filter paired them by time and gave 17-20 dB).
