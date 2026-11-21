#!/bin/bash
# same.sh [PNG...]: files and decoded pixels of head and new compared bit
# for bit (tests/bin, built by build.sh). Default: every PNG of
# dataset/kodak, dataset/gb82, dataset/gb82-sc at QS (default
# "10 30 50 70 90 95"). AMD64=1 runs the amd64 builds (Rosetta);
# CODEC=block compares the block mode (its ladder, with text cells below)
# instead of split.
cd "$(dirname "$0")/.."
bin=tests/bin
export QS="${QS:-10 30 50 70 90 95}"
suf= arch=arm64
[ "$AMD64" = 1 ] && suf=_amd64 arch=amd64
if [ $# -eq 0 ]; then
	set -- dataset/kodak/*.png dataset/gb82/*.png dataset/gb82-sc/*.png
fi
tmp=$(mktemp -d)
"$bin/head/hash$suf" "$@" > "$tmp/head"
"$bin/new/hash$suf" "$@" > "$tmp/new"
echo "$(wc -l < "$tmp/new" | tr -d ' ') files, ${CODEC:-split}, $arch, QS $QS"
if diff "$tmp/head" "$tmp/new"; then
	echo IDENTICAL
else
	echo DIFFERENT
fi
rm -r "$tmp"
