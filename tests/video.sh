#!/bin/bash
# video.sh FRAMES: Babe smooth video of head and new over recorded frames
# (tests/bin/*/video) compared: bytes a frame, PSNR and the hash of every
# packet and reconstructed plane. The frames are private: never committed.
cd "$(dirname "$0")/.."
bin=tests/bin
if [ $# -ne 1 ]; then
	echo "video.sh: a frames file needed" >&2
	exit 2
fi
tmp=$(mktemp -d)
"$bin/head/video" "$1" > "$tmp/head"
"$bin/new/video" "$1" > "$tmp/new"
cut -d' ' -f1-5 "$tmp/new"
if diff "$tmp/head" "$tmp/new"; then
	echo IDENTICAL
else
	echo DIFFERENT
fi
rm -r "$tmp"
