#!/bin/sh
# Camera A for follow3d_dual.py (the slow camera of the dual-rate pipeline): runs on the Pi 3B.
# slowcam: 1280x800, 10 ms exposure, 50 fps, the 5 darkest blobs per frame (-k 5), commands on UDP
# 5006 (-C) and from the UART (-t), frame lines to the Pi 4B over the UART (-t) and UDP (-u, backup).
# Builds slowcam first if it is missing or older than its sources. The log is in /tmp (RAM disk;
# /dev/shm is emptied when the last SSH session ends).
# usage: slowcam.sh [seconds] [slowcam options]   (0 or nothing = until stopped: pkill -x slowcam)
#   the frame rate (-f, default 50) must match follow3d_dual.py --a-fps
cd "$(dirname "$0")" || exit 1
if pgrep -x slowcam > /dev/null || pgrep -x aimcam_crop > /dev/null || pgrep -x aimcam > /dev/null; then   # one camera, one program
    echo "slowcam, aimcam or aimcam_crop is already running (pkill -x slowcam / aimcam_crop / aimcam)" >&2
    exit 1
fi
if [ ! -x slowcam ] || [ slowcam.c -nt slowcam ] || [ det3.h -nt slowcam ] || [ framesync.h -nt slowcam ] || [ spot.h -nt slowcam ]; then
    gcc -O3 -Wall -pthread -o slowcam slowcam.c -lm > /tmp/slowcam_build.log 2>&1 || { cat /tmp/slowcam_build.log >&2; exit 1; }
fi
secs=${1:-0}
[ $# -gt 0 ] && shift
exec timeout "$secs" ./slowcam -k 5 -C 5006 -t /dev/ttyAMA0 -u 192.168.1.88:5005 "$@" > /tmp/slowcam.log 2>&1
