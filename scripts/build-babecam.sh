#!/bin/sh
set -eu

if [ "$(uname -s)" != Darwin ]; then
  printf '%s\n' 'BabeCam currently requires macOS.' >&2
  exit 1
fi
root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
app="${1:-$root/dist/BabeCam.app}"
mkdir -p "$app/Contents/MacOS"
cat > "$app/Contents/Info.plist" <<'PLIST'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
  <key>CFBundleName</key><string>Babe Camera</string>
  <key>CFBundleDisplayName</key><string>Babe Camera</string>
  <key>CFBundleIdentifier</key><string>com.svanichkin.babe.camera</string>
  <key>CFBundleExecutable</key><string>BabeCam</string>
  <key>CFBundlePackageType</key><string>APPL</string>
  <key>CFBundleShortVersionString</key><string>0.1</string>
  <key>NSHighResolutionCapable</key><true/>
  <key>NSCameraUsageDescription</key><string>Babe Camera uses your camera to show video compressed and decoded by Babe.</string>
</dict></plist>
PLIST
(cd "$root" && CGO_ENABLED=1 go build -o "$app/Contents/MacOS/BabeCam" ./cmd/babecam)
codesign --force --sign - "$app"
printf 'Built %s\n' "$app"
