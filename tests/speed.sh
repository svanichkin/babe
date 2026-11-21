#!/bin/bash
# speed.sh PNG...: head (A) against new (B) timed in the order ORDER,
# default ABAB BABA AABB BBAA (16 rounds, 8 a variant, each as often in
# every place of a four, so that load rising or falling favours neither).
# A round: tests/bin/*/speed, per quality (QS) the sum over the PNGs of the
# best of RUNS (default 5); DEC=1 times decoding; TOOL: another tool of
# tests/bin printing "q<Q> <ms> ms" lines (as tests/tmp's). Prints per
# quality the best round and the median of the rounds, then every round.
# Ask before running; look at the load (printed at the start and end).
cd "$(dirname "$0")/.."
bin=tests/bin
export QS="${QS:-20 60 90 95}" RUNS="${RUNS:-5}"
ORDER="${ORDER:-ABABBABAAABBBBAA}"
out=$(mktemp)
uptime
for ((k = 0; k < ${#ORDER}; k++)); do
	v=${ORDER:k:1}
	if [ "$v" = A ]; then b="$bin/head/${TOOL:-speed}"; else b="$bin/new/${TOOL:-speed}"; fi
	"$b" "$@" | while read -r q t _; do echo "$v $q $t"; done >> "$out"
done
uptime
awk -v qs="$QS" '{ a[$1" "$2] = a[$1" "$2] " " $3 }
END {
	n = split(qs, order, " ")
	for (i = 1; i <= n; i++) {
		q = "q" order[i]
		for (vi = 1; vi <= 2; vi++) {
			v = (vi == 1) ? "A" : "B"
			m = split(a[v" "q], x, " ")
			for (p = 1; p <= m; p++) for (r = p + 1; r <= m; r++) if (x[r] + 0 < x[p] + 0) { t = x[p]; x[p] = x[r]; x[r] = t }
			best[v] = x[1]; md[v] = (m % 2) ? x[(m + 1) / 2] : (x[m / 2] + x[m / 2 + 1]) / 2
		}
		printf "%-4s best %8.3f -> %8.3f ms (%+5.1f%%)   median %8.3f -> %8.3f ms (%+5.1f%%)\n", q, best["A"], best["B"], 100 * (best["B"] / best["A"] - 1), md["A"], md["B"], 100 * (md["B"] / md["A"] - 1)
		printf "     head:%s\n     new: %s\n", a["A "q], a["B "q]
	}
}' "$out"
rm "$out"
