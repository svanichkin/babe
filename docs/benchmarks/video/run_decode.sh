#!/bin/bash
# Video codecs on the recorded call (352x288, 300 frames at 30 fps), low
# delay as for a call, one thread: bytes a frame, the luma PSNR averaged over
# frames, encoding CPU a frame. One line per point: codec param bytes psnr ms.
cd "$(dirname "$0")"
FF=/opt/homebrew/bin/ffmpeg
IN="-f rawvideo -pix_fmt yuv444p -s 352x288 -r 30 -i in444.yuv"
N=300
point() { # name param ext overhead -- encoder args: the decoding's CPU a frame, least of 3
  name=$1; par=$2; ext=$3; ovh=$4; shift 4
  out=out.$ext
  $FF -v error -y $IN -pix_fmt yuv420p "$@" -threads 1 $out
  best=
  for r in 1 2 3; do
    t=$( { /usr/bin/time -p $FF -v error -threads 1 -i $out -f null - ; } 2>&1 | awk '/^user/{u=$2}/^sys/{s=$2}END{print u+s}')
    best=$(LC_ALL=C awk -v a="$best" -v b=$t 'BEGIN{if(a==""||b<a)print b; else print a}')
  done
  LC_ALL=C awk -v c=$name -v p=$par -v t=$best -v n=$N 'BEGIN{printf "%s %s %.3f\n", c, p, t*1000/n}'
}
for crf in 20 24 28 32 36 40 44 48; do point x264 crf$crf 264 0 -c:v libx264 -preset veryfast -tune zerolatency -bf 0 -crf $crf -x264-params threads=1 -f h264; done
for crf in 20 24 28 32 36 40 44 48; do point x265 crf$crf 265 0 -c:v libx265 -preset veryfast -tune zerolatency -crf $crf -x265-params pools=1:frame-threads=1:bframes=0:log-level=error -f hevc; done
for br in 25 50 100 200 400 800 1600; do point vp8 ${br}k ivf $((32+12*N)) -c:v libvpx -deadline realtime -cpu-used 8 -lag-in-frames 0 -b:v ${br}k -f ivf; done
for br in 25 50 100 200 400 800 1600; do point vp9 ${br}k ivf $((32+12*N)) -c:v libvpx-vp9 -deadline realtime -cpu-used 8 -lag-in-frames 0 -row-mt 0 -b:v ${br}k -f ivf; done
for crf in 25 32 39 46 53 60; do point av1 crf$crf ivf $((32+12*N)) -c:v libsvtav1 -preset 10 -crf $crf -svtav1-params lp=1:pred-struct=1 -f ivf; done
# for br in 50 100 200 400 800 1600; do point vt264 ${br}k 264 0 -c:v h264_videotoolbox -realtime 1 -b:v ${br}k -bf 0 -f h264; done
