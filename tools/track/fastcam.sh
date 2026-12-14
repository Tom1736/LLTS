#!/bin/sh
# Camera B for follow3d_dual.py: runs on the Pi 3B (since 2026-12-08; camera A, acam, runs on the
# Pi 4B under follow3d_dual.py). fastcam: bands of the 640x400 mode at 300 fps (-f, must match
# follow3d_dual.py --fps), phase locked to the pulse; the 5 darkest blobs per frame (-k 5), commands
# on UDP 5006 (-C) and from the UART (-t), frame lines to the Pi 4B over the UART (-t) and UDP (-u,
# backup). Builds fastcam first if it is missing or older than its sources. The log in /tmp (RAM
# disk) keeps every line but the frame lines (300 a second would fill it). -h 64: search bands of 64
# rows (fastcam default 160): on the Pi 3B a 160-row band takes ~6 ms, more than a frame at 300 fps.
# usage: fastcam.sh [seconds] [fastcam options]   (0 or nothing = until stopped: pkill -x fastcam)
cd "$(dirname "$0")" || exit 1
for p in fastcam acam slowcam aimcam_crop aimcam; do          # one camera, one program
    if pgrep -x $p > /dev/null; then echo "$p is already running (pkill -x $p)" >&2; exit 1; fi
done
if [ ! -x fastcam ] || [ fastcam.c -nt fastcam ] || [ det3.h -nt fastcam ] || [ framesync.h -nt fastcam ] || [ spot.h -nt fastcam ]; then
    gcc -O3 -Wall -pthread -o fastcam fastcam.c -lm > /tmp/fastcam_build.log 2>&1 || { cat /tmp/fastcam_build.log >&2; exit 1; }
fi
secs=${1:-0}
[ $# -gt 0 ] && shift
timeout "$secs" ./fastcam -k 5 -f 300 -h 64 -C 5006 -t /dev/ttyAMA0 -u 192.168.1.88:5005 "$@" 2>&1 | grep --line-buffered -v '^[0-9]' > /tmp/fastcam.log
