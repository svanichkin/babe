#!/bin/bash
# xiphframes.sh NAME [W H] [N]: one of Xiph's video calls (public domain,
# media.xiph.org/video/derf: FourPeople_1280x720_60, Johnny_1280x720_60,
# KristenAndSara_1280x720_60, vidyo1_720p_60fps) as a frames file for
# cmd/videocurves and tests/video.sh: N frames (default 300) at 30 a second,
# scaled to W x H (default 352 x 198), YCbCr 4:4:4. Written to
# dataset/xiph/NAME.frames (the lossy WebM cached beside it).
set -e
cd "$(dirname "$0")/.."
export PATH=/opt/homebrew/bin:$PATH
name=$1 w=${2:-352} h=${3:-198} n=${4:-300}
dir=dataset/xiph
mkdir -p "$dir"
src=$dir/$name.webm
[ -f "$src" ] || curl -fsSL "https://media.xiph.org/video/derf/webm/$name.webm" -o "$src"
ffmpeg -v error -i "$src" -vf "fps=30,scale=$w:$h:flags=lanczos" -frames:v "$n" -pix_fmt yuv444p -f rawvideo - |
	python3 -c '
import struct, sys
w, h = int(sys.argv[1]), int(sys.argv[2])
n = w * h
inp, out = sys.stdin.buffer, sys.stdout.buffer
while True:
    f = inp.read(3 * n)
    if len(f) < 3 * n:
        break
    px = bytearray(3 * n)
    px[0::3], px[1::3], px[2::3] = f[:n], f[n:2 * n], f[2 * n:]
    out.write(struct.pack("<HH", w, h))
    out.write(px)
' "$w" "$h" > "$dir/$name.frames"
ls -la "$dir/$name.frames"
