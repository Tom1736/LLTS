#!/bin/sh
# Camera A for follow3d.py: runs on the Pi 3B. track.c's detector (-T), the 5 darkest blobs per
# frame (-k 5), "bg" commands on UDP 5006 (-C), frame lines to the Pi 4B over the UART (-t) and
# UDP (-u, backup), every frame that differs from the background recorded to
# ~/runs/frames_<date>_A (-W) unless the second argument is "norec". The log is in RAM
# (/dev/shm) so the SD card never holds up the frame loop.
# usage: aimcam3d.sh [seconds] [norec]   (0 or nothing = until stopped: pkill -x aimcam)
if pgrep -x aimcam > /dev/null; then   # a second one can't get the camera, and would cut the log
    echo "aimcam is already running (pkill -x aimcam to stop it)" >&2
    exit 1
fi
rec="-W $HOME/runs/frames_$(date +%Y%m%d_%H%M%S)_A"
[ "$2" = norec ] && rec=""
cd "$(dirname "$0")" && exec timeout "${1:-0}" ./aimcam -T -k 5 -C 5006 -t /dev/ttyAMA0 -u 192.168.1.88:5005 \
    $rec > /dev/shm/aimcam3d.log 2>&1
