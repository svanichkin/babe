#!/bin/bash
# VideoToolbox's H.264 (hardware) on the call: bytes, the luma PSNR with
# the frames paired by number (ffmpeg's psnr filter paired them by time and
# got 17-20 dB), coding and decoding CPU a frame.
cd "$(dirname "$0")"
FF=/opt/homebrew/bin/ffmpeg
N=300
for br in 50 100 200 400 800 1600; do
  t=$( { /usr/bin/time -p $FF -v error -y -f rawvideo -pix_fmt yuv444p -s 352x288 -r 30 -i in444.yuv -pix_fmt yuv420p -c:v h264_videotoolbox -realtime 1 -b:v ${br}k -bf 0 -f h264 vt.264; } 2>&1 | awk '/^user/{u=$2}/^sys/{s=$2}END{print u+s}')
  d=$( { /usr/bin/time -p $FF -v error -y -i vt.264 -f rawvideo -pix_fmt gray vt.gray; } 2>&1 | awk '/^user/{u=$2}/^sys/{s=$2}END{print u+s}')
  sz=$(stat -f%z vt.264)
  ps=$(python3 -c "
import math
W,H=352,288;n=W*H
a=open('src.gray','rb').read();b=open('vt.gray','rb').read()
k=min(len(a),len(b))//n;t=0
for i in range(k):
    x=a[i*n:(i+1)*n];y=b[i*n:(i+1)*n]
    se=sum((p-q)*(p-q) for p,q in zip(x,y))/n
    t+=10*math.log10(255*255/max(se,1e-9))
print('%.4f'%(t/k))")
  LC_ALL=C awk -v br=$br -v b=$sz -v ps=$ps -v t=$t -v d=$d -v n=$N 'BEGIN{printf "vt264 %sk %.1f %s %.3f %.3f\n", br, b/n, ps, t*1000/n, d*1000/n}'
done
