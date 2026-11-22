#!/bin/bash
# restart-babecam.sh: quits BabeCam (dist/) if it runs and opens it again.
cd "$(dirname "$0")/.."
osascript -e 'quit app "BabeCam"' 2>/dev/null
for i in $(seq 1 20); do
	pgrep -f "dist/BabeCam.app/Contents/MacOS/BabeCam" >/dev/null || break
	sleep 0.25
done
pid=$(pgrep -f "dist/BabeCam.app/Contents/MacOS/BabeCam")
[ -n "$pid" ] && kill $pid && sleep 0.5
open dist/BabeCam.app
sleep 1
pgrep -lf "dist/BabeCam.app/Contents/MacOS/BabeCam"
