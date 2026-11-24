#!/bin/bash
# netsim.sh CODEC Q [SCENARIOS] [SEEDS] [CALLS]: BabeCam built from the working
# tree, run without its window (-netsim) through the simulated paths (the
# network menu's 1-5), each on every seed (NETSEED: the draw of losses and
# jitter) and call: per scenario the mean of kbit/s, frames sent, frozen or
# noise, behind, PSNR.
cd "$(dirname "$0")/.."
export PATH=/opt/homebrew/bin:$PATH
bin=tests/bin/babecam_sim
go build -o $bin ./cmd/babecam || exit 1
codec=${1:-split}; q=${2:-70}; scs=${3:-"1 2 3 4 5"}; seeds=${4:-"1 2 3"}; calls=${5:-"call1 call2"}
for s in $scs; do
	secs=60; [ $s = 5 ] && secs=30
	for c in $calls; do
		for seed in $seeds; do
			NETSEED=$seed $bin -netsim $s $codec $q dataset/video/$c.frames $secs | grep '^total'
		done
	done | python3 tests/netsum.py $s
done
