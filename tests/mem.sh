#!/bin/bash
# mem.sh PNG...: a 38.8 MP mosaic of the PNGs (tests/bin/*/bigmem), head
# (A) against new (B) in the order ORDER (default ABAB BABA AABB BBAA, 8
# runs a variant) at the qualities QS (default "90 95"), MODE=enc (default) or
# dec: size, time, peak RSS, heap in use at its peak. Ask before running.
cd "$(dirname "$0")/.."
bin=tests/bin
QS="${QS:-90 95}"
ORDER="${ORDER:-ABABBABAAABBBBAA}"
export MODE="${MODE:-enc}"
if [ $# -eq 0 ]; then
	echo "mem.sh: PNGs needed (as dataset/gb82/*.png)" >&2
	exit 2
fi
uptime
for q in $QS; do
	for ((k = 0; k < ${#ORDER}; k++)); do
		v=${ORDER:k:1}
		if [ "$v" = A ]; then echo -n "head "; b="$bin/head/bigmem"; else echo -n "new  "; b="$bin/new/bigmem"; fi
		Q=$q "$b" "$@"
	done
done
uptime
