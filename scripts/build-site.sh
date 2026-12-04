#!/bin/bash
# build-site.sh: the comparison page (site/) with Babe as WebAssembly, the
# other codecs (jSquash, pinned) and the GB82 pictures (CC0, pinned; from
# dataset/ if it is here), in dist/site. To look at it:
#   python3 -m http.server -d dist/site 8000   then http://localhost:8000
set -e
cd "$(dirname "$0")/.."
out=dist/site
cache=dist/site-cache
mkdir -p "$out/vendor" "$out/samples" "$cache"
cp site/index.html site/style.css site/app.js site/worker.js site/video.html site/video.js site/video-worker.js site/netpath.js site/charts.html site/charts.js site/charts-data.js "$out/"

CGO_ENABLED=0 GOOS=js GOARCH=wasm go build -trimpath -ldflags "-s -w" -o "$out/babe.wasm" ./cmd/babewasm
cp "$(go env GOROOT)/lib/wasm/wasm_exec.js" "$out/vendor/"

# The other codecs: their single-thread builds and licences.
printf 'Babe itself: AGPL-3.0 or commercial, https://github.com/svanichkin/Babe\n' > "$out/vendor/LICENSES.txt"
for p in jpeg@1.6.0 webp@1.5.0 avif@2.1.1 jxl@1.3.0; do
	name=${p%@*}
	ver=${p#*@}
	tgz=$cache/$name-$ver.tgz
	[ -f "$tgz" ] || curl -fsSL "https://registry.npmjs.org/@jsquash/$name/-/$name-$ver.tgz" -o "$tgz"
	mkdir -p "$cache/$name"
	tar xzf "$tgz" -C "$cache/$name"
	src=$cache/$name/package
	enc=${name}_enc dec=${name}_dec
	[ "$name" = jpeg ] && enc=mozjpeg_enc dec=mozjpeg_dec
	mkdir -p "$out/vendor/$name/codec/enc" "$out/vendor/$name/codec/dec"
	cp "$src/meta.js" "$out/vendor/$name/"
	cp "$src/codec/enc/$enc.js" "$src/codec/enc/$enc.wasm" "$out/vendor/$name/codec/enc/"
	cp "$src/codec/dec/$dec.js" "$src/codec/dec/$dec.wasm" "$out/vendor/$name/codec/dec/"
	{
		printf '\n\n===== @jsquash/%s %s\n\n' "$name" "$ver"
		cat "$src"/LICENSE*
		cat "$src"/codec/LICENSE* 2>/dev/null || true
	} >> "$out/vendor/LICENSES.txt"
done
{
	printf '\n\n===== Go (babe.wasm, wasm_exec.js)\n\n'
	golicense=$(go env GOROOT)/LICENSE
	[ -f "$golicense" ] || golicense=$(go env GOROOT)/../LICENSE # Homebrew's place
	cat "$golicense"
	printf '\n\n===== github.com/klauspost/compress (babe.wasm)\n\n'
	go mod download github.com/klauspost/compress
	cat "$(go list -m -f '{{.Dir}}' github.com/klauspost/compress)/LICENSE"
} >> "$out/vendor/LICENSES.txt"

# Pictures.
set_at=https://raw.githubusercontent.com/gianni-rosato/gb82-image-set/502f9f94cb73d1ad5c89ce06fe6b100d0a27df8f
list=
get() { # get LOCAL REMOTE NAME
	if [ -f "dataset/$1" ]; then
		cp "dataset/$1" "$out/samples/$3.png"
	elif [ ! -f "$out/samples/$3.png" ]; then
		curl -fsSL "$set_at/$2" -o "$out/samples/$3.png"
	fi
	list="$list,\"$3.png\""
}
for n in flowers city dog girl guitar house night sand waves sunset nyc; do
	get "gb82/$n-lossless.png" "png/$n-lossless.png" "$n"
done
for n in graph gui windows95; do
	get "gb82-sc/$n.png" "sc-png/$n.png" "$n"
done
# Video calls for the video page: Xiph's (public domain), their lossy WebM
# and first frame.
derf=https://media.xiph.org/video/derf
mkdir -p "$out/videos"
videos=
for n in FourPeople_1280x720_60:FourPeople Johnny_1280x720_60:Johnny KristenAndSara_1280x720_60:KristenAndSara vidyo1_720p_60fps:vidyo1; do
	f=${n%%:*} name=${n#*:}
	[ -f "$cache/$f.webm" ] || curl -fsSL "$derf/webm/$f.webm" -o "$cache/$f.webm"
	[ -f "$cache/$f.jpg" ] || curl -fsSL "$derf/thumbnails/$f-0001.jpg" -o "$cache/$f.jpg"
	cp "$cache/$f.webm" "$cache/$f.jpg" "$out/videos/"
	videos="$videos,{\"name\":\"$name\",\"file\":\"$f.webm\",\"poster\":\"$f.jpg\"}"
done
ver=${VERSION:-$(git rev-parse --short HEAD)}
printf '{"version":"%s","samples":[%s],"videos":[%s]}\n' "$ver" "${list#,}" "${videos#,}" > "$out/site.json"
du -sh "$out"
