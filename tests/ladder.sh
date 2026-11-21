#!/bin/bash
# ladder.sh OUT.csv W H PNG...: the block mode on its ladder (with text cells),
# the split mode and Go's JPEG at every quality q0-q100 (cmd/laddercurves:
# each PNG as a camera's 4:2:0 frame; bytes, luma PSNR and SSIM, times of
# RUNS rounds, default 1: the times here are not the ABAB measure), then
# the codecs side by side at the same bits a pixel (rdsum.py; W x H the
# frames' size; FLAGS: more of laddercurves' flags, as -codecs or -cblur).
# Size and quality do not depend on the load; ask before running all the
# same (it is a codec comparison).
set -e
cd "$(dirname "$0")/.."
export PATH=/opt/homebrew/bin:$PATH
out=$1 w=$2 h=$3
shift 3
mkdir -p tests/bin/new
go build -o tests/bin/new/laddercurves ./cmd/laddercurves
uptime
tests/bin/new/laddercurves -runs "${RUNS:-1}" $FLAGS "$@" > "$out"
uptime
python3 tests/rdsum.py "$out" "$w" "$h"
