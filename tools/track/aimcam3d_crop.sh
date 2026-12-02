#!/bin/sh
# Camera A for follow3d_crop.py: runs on the Pi 3B. aimcam_crop (band of rows, 400 fps) with the
# 5 darkest blobs per frame (-k 5), commands on UDP 5006 (-C) and from the UART (-t), frame lines
# to the Pi 4B over the UART (-t) and UDP (-u, backup). The log is in /tmp (a RAM disk on the Pi 3B;
# /dev/shm is emptied when the last SSH session ends). The working version without bands is aimcam3d.sh.
# usage: aimcam3d_crop.sh [seconds] [aimcam_crop options]   (0 or nothing = until stopped: pkill -x aimcam_crop)
#   the frame rate (-f, default 400) must match follow3d_crop.py --fps
if pgrep -x aimcam_crop > /dev/null || pgrep -x aimcam > /dev/null; then   # one camera, one program
    echo "aimcam or aimcam_crop is already running (pkill -x aimcam_crop / aimcam)" >&2
    exit 1
fi
secs=${1:-0}
[ $# -gt 0 ] && shift
cd "$(dirname "$0")" && exec timeout "$secs" ./aimcam_crop -k 5 -C 5006 -t /dev/ttyAMA0 -u 192.168.1.88:5005 \
    "$@" > /tmp/aimcam3d_crop.log 2>&1
