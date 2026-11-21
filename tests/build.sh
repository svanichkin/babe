#!/bin/bash
# build.sh [REF]: the tests' tools (tests/cmd/*, tests/tmp/*) built twice,
# for arm64 and amd64 (name_amd64, run under Rosetta):
#   tests/bin/new  - from the working tree, with what is not committed;
#   tests/bin/head - from REF (default HEAD) in the worktree tests/.wt.
# Both sides get the working tree's tests/, so the tools are the same and
# only the codec differs; OWN=1 builds REF with its own tests/ (when the
# working tree's no longer build against REF's codec, as after a rename).
set -e
cd "$(dirname "$0")/.."
root=$PWD
# REF is resolved here: in the worktree HEAD would be its own.
ref=$(git rev-parse --verify "${1:-HEAD}^{commit}")
export PATH=/opt/homebrew/bin:$PATH
wt=$root/tests/.wt
if [ ! -d "$wt" ]; then
	git worktree add -q --detach "$wt" "$ref"
fi
git -C "$wt" checkout -q -f --detach "$ref"
git -C "$wt" clean -qfd -- tests
if [ "$OWN" != 1 ]; then
	rsync -a --delete --exclude /bin --exclude /.wt "$root/tests/" "$wt/tests/"
fi

build() { # build SRC OUT
	mkdir -p "$2"
	for d in "$1"/tests/cmd/* "$1"/tests/tmp/*; do
		[ -f "$d/main.go" ] || continue
		rel=${d#"$1"/}
		name=$(basename "$d")
		case $rel in
		tests/tmp/*)
			# A temporary tool may need what only the new side has.
			if ! (cd "$1" && go build -o "$2/$name" "./$rel" && GOARCH=amd64 go build -o "$2/${name}_amd64" "./$rel") 2>/dev/null; then
				echo "skipped $rel for $(basename "$2")" >&2
				rm -f "$2/$name" "$2/${name}_amd64"
			fi
			continue
			;;
		esac
		(cd "$1" && go build -o "$2/$name" "./$rel")
		(cd "$1" && GOARCH=amd64 go build -o "$2/${name}_amd64" "./$rel")
	done
}
build "$root" "$root/tests/bin/new"
build "$wt" "$root/tests/bin/head"
echo "new: working tree; head: $(git -C "$wt" log --oneline -1)"
