#!/bin/sh
# Start the band tracker from the Mac. Stop it with Ctrl-C.
# Keep your face out of the beam area; stay out of view until "following in 3D".
# Every start first stops whatever is left of an earlier run on both Pis (also after a crash or a
# dropped connection), and both Pis are cleaned up again when this script ends, however it ends.
# usage: tools/track/start_tracking.sh [follow3d_crop.py options]
SSH="ssh -o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=2 -o ServerAliveCountMax=5"
PI4="$SSH -o HostName=192.168.1.88 pi4"
PI3="$SSH pi3"

# The follow3d pattern is written [f]ollow3d so pkill -f doesn't match the remote shell that runs
# it (its command line contains the pattern too; plain -f killed that shell, and the rest of the
# line never ran). SIGINT first, so follow3d_crop parks the galvo and stops its camera itself.
STOP4='pkill -INT -f "[f]ollow3d_crop.py"
for i in 1 2 3 4 5 6 7 8 9 10; do pgrep -f "[f]ollow3d_crop.py" > /dev/null || break; sleep 0.5; done
pkill -KILL -f "[f]ollow3d_crop.py"; pkill -x aimcam_crop
for i in 1 2 3 4; do pgrep -x aimcam_crop > /dev/null || break; sleep 0.5; done
pkill -KILL -x aimcam_crop
pinctrl set 26 op dl 2> /dev/null || raspi-gpio set 26 op dl 2> /dev/null; true'
STOP3='pkill -x aimcam_crop
for i in 1 2 3 4 5 6; do pgrep -x aimcam_crop > /dev/null || break; sleep 0.5; done
pkill -KILL -x aimcam_crop; true'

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

# sync pulse (needed after every reboot of the Pi 4B; harmless when it already runs)
$PI4 'sudo ~/llts/tools/sync/pulse.sh' > /dev/null || { echo "sync pulse failed" >&2; exit 1; }

# camera A on the Pi 3B; check that it is up before starting the tracker
$PI3 'nohup ~/llts/tools/track/aimcam3d_crop.sh 0 > /dev/null 2>&1 < /dev/null &'
ok=
for i in 1 2 3 4 5 6; do
    sleep 0.5
    $PI3 'pgrep -x aimcam_crop > /dev/null' && { ok=1; break; }
done
if [ -z "$ok" ]; then
    echo "camera A (Pi 3B) didn't start; its log:" >&2
    $PI3 'tail -5 /tmp/aimcam3d_crop.log' >&2
    exit 1
fi

# tracker on the Pi 4B (runs until Ctrl-C)
# laser always on for tracking (2026-12-14): GPIO 26 high on the Pi 4B; STOP4 sets it low again at the end
$PI4 'pinctrl set 26 op dh 2> /dev/null || raspi-gpio set 26 op dh' || echo "could not switch the laser on (GPIO 26)" >&2
$SSH -t -o HostName=192.168.1.88 pi4 "cd ~/llts && python3 tools/track/follow3d_crop.py $*"
