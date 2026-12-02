#!/bin/bash
# xiphstills.sh [W H]: one frame (the 150th) of each of Xiph's video calls
# (public domain), scaled to W x H (default 352 x 198), as PNGs in
# dataset/xiph/stills: the camera frames of README's first charts
# (tests/ladder.sh).
set -e
cd "$(dirname "$0")/.."
export PATH=/opt/homebrew/bin:$PATH
w=${1:-352} h=${2:-198}
dir=dataset/xiph
mkdir -p "$dir/stills"
for name in FourPeople_1280x720_60 Johnny_1280x720_60 KristenAndSara_1280x720_60 vidyo1_720p_60fps; do
	src=$dir/$name.webm
	[ -f "$src" ] || curl -fsSL "https://media.xiph.org/video/derf/webm/$name.webm" -o "$src"
	ffmpeg -v error -y -i "$src" -vf "select=eq(n\,150),scale=$w:$h:flags=lanczos" -frames:v 1 "$dir/stills/$name.png"
done
ls "$dir/stills"
