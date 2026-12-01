#!/bin/sh
# Replay a -W recording through aimcam's detector (-P), each frame against the background it was
# recorded with (index.txt). One line per frame on stdout, see aimcam.c replay().
# usage: replay.sh <frames dir> [aimcam options, e.g. -V 1]      (runs on a Pi, needs ./aimcam)
# Then on the PC:  detect_ref.py check <frames dir> <this output> <version>
set -e
here=$(cd "$(dirname "$0")" && pwd)
d=$1; shift
tmp=$(mktemp -d)
cd "$d"
grep -v "^#" index.txt | awk -v t="$tmp" '{print $1 > (t "/" $3)}'
for g in "$tmp"/bg_*; do
    xargs "$here/aimcam" -T -k 5 "$@" -P "$(basename "$g")" < "$g" | grep -v "^#"
done
rm -rf "$tmp"
