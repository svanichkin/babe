#!/bin/bash
# frames.sh VIDEO W H OUT: a recorded call (dataset/video, private, never
# committed) as the tools' frames file: each frame uint16 w, h little
# endian, then w·h YCbCr 4:4:4 triples, full range (as JFIF), the video
# scaled to W x H by ffmpeg. call3 (480x320) made this way is the old
# call3.frames byte for byte.
#   call1: "Кино 09.11.2026 в 12.16.mov" 352 288
#   call2: "Кино 19.11.2026 в 13.00.mov" 352 288
#   call3: "Кино 22.11.2026 в 15.45.mov" 480 320
set -e
if [ $# -ne 4 ]; then
	echo "frames.sh VIDEO W H OUT" >&2
	exit 2
fi
export PATH=/opt/homebrew/bin:$PATH
ffmpeg -v error -i "$1" -vf "scale=$2:$3:out_range=full" -pix_fmt yuv444p -f rawvideo - |
	python3 -c '
import sys, struct
w, h = int(sys.argv[1]), int(sys.argv[2]); n = w * h
src, out = sys.stdin.buffer, open(sys.argv[3], "wb")
head = struct.pack("<HH", w, h)
frame = bytearray(3 * n)
count = 0
while True:
    p = src.read(3 * n)
    if len(p) < 3 * n:
        break
    frame[0::3], frame[1::3], frame[2::3] = p[:n], p[n:2*n], p[2*n:]
    out.write(head); out.write(frame); count += 1
print(sys.argv[3], w, h, count, "frames")
' "$2" "$3" "$4"
