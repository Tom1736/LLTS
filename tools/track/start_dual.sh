#!/bin/sh
# Start the dual-rate tracker (plan.md: slow full-resolution camera A + fast band camera B) from the
# Mac. Stop it with Ctrl-C. Keep your face out of the beam area; stay out of view until "dual-rate
# tracking". Like start_tracking.sh: every start first stops what is left of an earlier run on both
# Pis (this pipeline's and follow3d_crop's), and both Pis are cleaned up again when this script ends.
# Builds fastcam on the Pi 4B (slowcam.sh builds slowcam on the Pi 3B) when a source is newer.
# usage: tools/track/start_dual.sh [follow3d_dual.py options]
SSH="ssh -o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=2 -o ServerAliveCountMax=5"
PI4="$SSH -o HostName=192.168.1.88 pi4"
PI3="$SSH pi3"

# patterns written [f]ollow3d... so pkill -f doesn't match the remote shell that runs it
STOP4='for p in "[f]ollow3d_dual.py" "[f]ollow3d_crop.py"; do pkill -INT -f "$p"; done
for i in 1 2 3 4 5 6 7 8 9 10; do pgrep -f "[f]ollow3d_(dual|crop).py" > /dev/null || break; sleep 0.5; done
pkill -KILL -f "[f]ollow3d_(dual|crop).py"; pkill -x fastcam; pkill -x aimcam_crop
for i in 1 2 3 4; do pgrep -x fastcam > /dev/null || pgrep -x aimcam_crop > /dev/null || break; sleep 0.5; done
pkill -KILL -x fastcam; pkill -KILL -x aimcam_crop; true'
STOP3='pkill -x slowcam; pkill -x aimcam_crop
for i in 1 2 3 4 5 6; do pgrep -x slowcam > /dev/null || pgrep -x aimcam_crop > /dev/null || break; sleep 0.5; done
pkill -KILL -x slowcam; pkill -KILL -x aimcam_crop; true'
BUILD4='cd ~/llts/tools/track && if [ ! -x fastcam ] || [ fastcam.c -nt fastcam ] || [ det3.h -nt fastcam ] || [ framesync.h -nt fastcam ] || [ spot.h -nt fastcam ]; then gcc -O3 -Wall -pthread -o fastcam fastcam.c -lm; fi'

stop_all() {
    $PI4 "$STOP4" 2> /dev/null
    $PI3 "$STOP3" 2> /dev/null
}
cleanup() {
    trap - EXIT INT TERM HUP
    echo "stopping the cameras on both Pis ..."
    stop_all
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP

for h in "$PI4" "$PI3"; do
    $h true || { echo "can't reach ${h##* } over ssh (Wi-Fi?)" >&2; exit 1; }
done

echo "stopping what is left of an earlier run ..."
stop_all
$PI4 "$BUILD4" || { echo "building fastcam on the Pi 4B failed" >&2; exit 1; }

# sync pulse (needed after every reboot of the Pi 4B; harmless when it already runs)
$PI4 'sudo ~/llts/tools/sync/pulse.sh' > /dev/null || { echo "sync pulse failed" >&2; exit 1; }

# camera A (slow) on the Pi 3B; check that it is up before starting the tracker
$PI3 'nohup ~/llts/tools/track/slowcam.sh 0 > /dev/null 2>&1 < /dev/null &'
ok=
for i in 1 2 3 4 5 6 7 8 9 10 11 12; do
    sleep 0.5
    $PI3 'pgrep -x slowcam > /dev/null' && { ok=1; break; }
done
if [ -z "$ok" ]; then
    echo "camera A (Pi 3B) didn't start; its log:" >&2
    $PI3 'cat /tmp/slowcam_build.log 2>/dev/null; tail -5 /tmp/slowcam.log' >&2
    exit 1
fi

# tracker and camera B (fast) on the Pi 4B (runs until Ctrl-C)
$SSH -t -o HostName=192.168.1.88 pi4 "cd ~/llts && python3 tools/track/follow3d_dual.py $*"
