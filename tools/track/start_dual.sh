#!/bin/sh
# Start the dual-rate tracker (plan.md) from the Mac: camera A (acam: full resolution, band at ~805 fps /
# whole frames at 100 fps) and the tracker (follow3d_dual.py) on the Pi 4B, camera B (fastcam: 640x400
# bands at 300 fps) on the Pi 3B. The laser (GPIO 26 on the Pi 4B) is on only for the start-up galvo
# zero and delay test and while something is tracked; since 2026-12-14 it is on for the whole run by default (--laser-always-on; --laser-switched for the old rule), and both cameras run with -K so the dot stays out of their background. Stop it with Ctrl-C. Keep your face out of the beam area; stay out of
# view until "dual-rate tracking". Like start_tracking.sh: every start first stops what is left of an
# earlier run on both Pis (this pipeline's, its earlier layout's and follow3d_crop's), and both Pis are
# cleaned up again when this script ends. Builds acam on the Pi 4B (fastcam.sh builds fastcam on the
# Pi 3B) when a source is newer. The code must be up to date in ~/llts on both Pis.
# usage: tools/track/start_dual.sh [follow3d_dual.py options] [-- acam options]
# Add --fast-aim for experimental pointing on the first close stereo ball match.
# Terminal (since 2026-12-17): only what matters (calibration, TRACKING, one line per ball tracked with its
# speed, guardrails that acted, warnings) plus one status line that rewrites itself; everything else is in
# ~/runs/follow3d_dual_<time>_console.log on the Pi 4B. --verbose gives the old full console.
# One ssh connection per Pi, shared by every call below (ControlMaster, opened by open_master and
# kept 60 s for the next start): a new connection costs 0.3-1.3 s, a call over the shared one ~50 ms.
SSH="ssh -o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=2 -o ServerAliveCountMax=5
     -o ControlPath=/tmp/llts-ssh-%C -o ControlPersist=60"
H4="-o HostName=192.168.1.88 pi4"
H3="pi3"
PI4="$SSH $H4"
PI3="$SSH $H3"
# the shared connection to a Pi, if there is none yet; its stdio goes to /dev/null (else the master,
# which outlives this script, would keep a pipe this script writes to open, e.g. start_dual.sh | tee)
open_master() {
    $SSH -O check $1 > /dev/null 2>&1 || $SSH -o ControlMaster=yes -fN $1 < /dev/null > /dev/null 2>&1
}

# patterns written [f]ollow3d... so pkill -f doesn't match the remote shell that runs it
CAMS='acam fastcam slowcam aimcam_crop'
# the laser's switch on the Pi 4B (high = on): forced low whenever the Pi 4B's programs are stopped, in
# case the tracker was killed before it could switch the laser off (follow3d_dual.py --laser-gpio)
LASER_GPIO=26
STOP4='for p in "[f]ollow3d_dual.py" "[f]ollow3d_crop.py"; do pkill -INT -f "$p"; done
for i in 1 2 3 4 5 6 7 8 9 10; do pgrep -f "[f]ollow3d_(dual|crop).py" > /dev/null || break; sleep 0.5; done
pkill -KILL -f "[f]ollow3d_(dual|crop).py"
for c in '"$CAMS"'; do pkill -x $c; done
for i in 1 2 3 4; do r=; for c in '"$CAMS"'; do pgrep -x $c > /dev/null && r=1; done; [ -z "$r" ] && break; sleep 0.5; done
for c in '"$CAMS"'; do pkill -KILL -x $c; done
pinctrl set '"$LASER_GPIO"' op dl 2> /dev/null || raspi-gpio set '"$LASER_GPIO"' op dl 2> /dev/null; true'
STOP3='for c in '"$CAMS"'; do pkill -x $c; done
for i in 1 2 3 4 5 6; do r=; for c in '"$CAMS"'; do pgrep -x $c > /dev/null && r=1; done; [ -z "$r" ] && break; sleep 0.5; done
for c in '"$CAMS"'; do pkill -KILL -x $c; done; true'
BUILD4='cd ~/llts/tools/track && if [ ! -x acam ] || [ acam.c -nt acam ] || [ det3.h -nt acam ] || [ framesync.h -nt acam ] || [ spot.h -nt acam ]; then gcc -O3 -Wall -pthread -o acam acam.c -lm; fi'

stop_all() {                          # both Pis at once
    $PI4 "$STOP4" 2> /dev/null &
    $PI3 "$STOP3" 2> /dev/null
    wait
}
cleanup() {
    trap - EXIT INT TERM HUP
    echo "stopping the cameras on both Pis ..."
    stop_all
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP

# Both Pis at once (and each in one call): the Pi 4B stops what is left of an earlier run, builds acam
# and starts the sync pulse (needed after every reboot of the Pi 4B; pulse.sh leaves a running one
# alone); the Pi 3B stops its leftovers.
echo "stopping what is left of an earlier run ..."
open_master "$H4" & open_master "$H3" & wait
$SSH -O check $H4 > /dev/null 2>&1 || { echo "can't reach the Pi 4B over ssh (Wi-Fi?)" >&2; exit 1; }
$SSH -O check $H3 > /dev/null 2>&1 || { echo "can't reach the Pi 3B over ssh (Wi-Fi?)" >&2; exit 1; }
T=$(mktemp -d /tmp/llts-start.XXXXXX)
( $PI4 "$STOP4 2> /dev/null; $BUILD4 || exit 2; sudo ~/llts/tools/sync/pulse.sh > /dev/null || exit 3"; echo $? > $T/4 ) &
( $PI3 "$STOP3 2> /dev/null"; echo $? > $T/3 ) &
wait
r4=$(cat $T/4); r3=$(cat $T/3); rm -rf "$T"
case $r4 in
    0) ;;
    2) echo "building acam on the Pi 4B failed" >&2; exit 1 ;;
    3) echo "sync pulse failed" >&2; exit 1 ;;
    *) echo "can't reach the Pi 4B over ssh (Wi-Fi?)" >&2; exit 1 ;;
esac
[ "$r3" = 0 ] || { echo "can't reach the Pi 3B over ssh (Wi-Fi?)" >&2; exit 1; }

# camera B on the Pi 3B; it must be up before the tracker starts (checked on the Pi 3B itself, every 50 ms, up to 6 s)
ok=
$PI3 'nohup ~/llts/tools/track/fastcam.sh 0 -K > /dev/null 2>&1 < /dev/null &
for i in $(seq 120); do pgrep -x fastcam > /dev/null && exit 0; sleep 0.05; done; exit 1' && ok=1
if [ -z "$ok" ]; then
    echo "camera B (fastcam on the Pi 3B) didn't start; its log:" >&2
    $PI3 'cat /tmp/fastcam_build.log 2>/dev/null; tail -5 /tmp/fastcam.log' >&2
    exit 1
fi

# tracker and camera A on the Pi 4B (runs until Ctrl-C)
$SSH -q -t $H4 "cd ~/llts && python3 tools/track/follow3d_dual.py $*"
