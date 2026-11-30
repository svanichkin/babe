#!/bin/bash
# site.command: the comparison page built and opened in the browser (a double
# click in Finder will do). Ctrl-C or closing the window ends it.
set -e
cd "$(dirname "$0")/.."
export PATH=/opt/homebrew/bin:/usr/local/bin:$PATH
bash scripts/build-site.sh
port=${PORT:-8123}
(sleep 1; open "http://localhost:$port/") &
echo "http://localhost:$port/ — Ctrl-C ends it"
exec python3 -m http.server --bind 127.0.0.1 -d dist/site "$port"
