#!/bin/sh
# build-lib.sh: Babe as a C library (cmd/libbabe) for this machine, in
# dist/lib: libbabe.so (Linux), libbabe.dylib (macOS, arm64 and amd64 in
# one) or babe.dll (Windows), babe.h and the licences; then the C test is
# built against it and run. VERSION=... is what babe_version says.
set -e
cd "$(dirname "$0")/.."
export CGO_ENABLED=1
mkdir -p dist/lib dist/lib-build/arm64 dist/lib-build/amd64
build() { # build OUT LINKERFLAGS
	go build -trimpath -buildmode=c-shared -ldflags "-s -w -X main.version=${VERSION:-dev} $2" -o "$1" ./cmd/libbabe
}
os=$(go env GOOS)
case $os in
darwin)
	name="-extldflags=-Wl,-install_name,@rpath/libbabe.dylib"
	GOARCH=arm64 CC="clang -arch arm64" build dist/lib-build/arm64/libbabe.dylib "$name"
	GOARCH=amd64 CC="clang -arch x86_64" build dist/lib-build/amd64/libbabe.dylib "$name"
	lipo -create -output dist/lib/libbabe.dylib dist/lib-build/arm64/libbabe.dylib dist/lib-build/amd64/libbabe.dylib
	codesign -s - -f dist/lib/libbabe.dylib
	;;
windows)
	build dist/lib-build/babe.dll
	cp dist/lib-build/babe.dll dist/lib/
	;;
*)
	build dist/lib-build/libbabe.so "-extldflags=-Wl,-soname,libbabe.so"
	cp dist/lib-build/libbabe.so dist/lib/
	;;
esac
cp cmd/libbabe/babe.h LICENSE COMMERCIAL.md dist/lib/
# The licences of what is linked in.
go mod download github.com/klauspost/compress
golicense=$(go env GOROOT)/LICENSE
[ -f "$golicense" ] || golicense=$(go env GOROOT)/../LICENSE # Homebrew's place
{
	printf 'Go runtime and standard library\n\n'
	cat "$golicense"
	printf '\n\ngithub.com/klauspost/compress\n\n'
	cat "$(go list -m -f '{{.Dir}}' github.com/klauspost/compress)/LICENSE"
} > dist/lib/THIRD_PARTY_LICENSES
if [ "$os" = windows ]; then
	gcc -Wall -Wextra -Idist/lib -o dist/lib-build/test.exe cmd/libbabe/test/test.c dist/lib/babe.dll
	cp dist/lib/babe.dll dist/lib-build/
	dist/lib-build/test.exe
else
	cc -Wall -Wextra -Idist/lib -o dist/lib-build/test cmd/libbabe/test/test.c -Ldist/lib -lbabe "-Wl,-rpath,$PWD/dist/lib"
	dist/lib-build/test
fi
ls -l dist/lib
