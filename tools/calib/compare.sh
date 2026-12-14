#!/bin/sh
# Compare both cameras live: starts the live view (live.py) on both Pis, checks that frames
# arrive, and opens dual.html in the browser. Run from anywhere on the Mac.
# usage: tools/calib/compare.sh          start (stops a running tracker first: the cameras are needed)
#        tools/calib/compare.sh stop     stop the live views again (do this before tracking)
# If a picture freezes ("Bild steht" on the page, dmesg "stream on failed"), reboot that Pi
# (ssh pi3 sudo reboot / ssh pi4 sudo reboot) and run this again.
HERE=$(cd "$(dirname "$0")" && pwd)
SSH="ssh -o BatchMode=yes -o ConnectTimeout=5"
PIS="pi3:192.168.1.94 pi4:192.168.1.88"          # alias:address, camera A first

stop_live() {   # the pattern [l]ive keeps pkill from matching its own shell
    $SSH -o HostName="$2" "$1" 'pkill -f "python3 [l]ive"; pkill -x rpicam-vid; true'
}

if [ "$1" = stop ]; then
    for p in $PIS; do stop_live "${p%%:*}" "${p##*:}"; done
    echo "live views stopped"
    exit 0
fi

for p in $PIS; do
    h=${p%%:*}; ip=${p##*:}
    $SSH -o HostName="$ip" "$h" true 2>/dev/null || { echo "can't reach $h ($ip) over ssh" >&2; exit 1; }
    # the tracker and the live view can't share a camera
    $SSH -o HostName="$ip" "$h" 'pkill -INT -f "[f]ollow3d"; pkill -x aimcam_crop; pkill -x aimcam; true'
    stop_live "$h" "$ip"
    $SSH -o HostName="$ip" "$h" 'mkdir -p ~/llts/tools/calib'
    scp -q -o HostName="$ip" "$HERE/live.py" "$h:llts/tools/calib/live.py"
    $SSH -o HostName="$ip" "$h" 'cd ~/llts/tools/calib && (nohup python3 live.py > /tmp/live.log 2>&1 < /dev/null &)'
done

# wait until both deliver frames that change
for p in $PIS; do
    h=${p%%:*}; ip=${p##*:}; ok=
    for i in 1 2 3 4 5 6 7 8 9 10; do
        sleep 1
        a=$(curl -s --max-time 3 "http://$ip:8000/frame.jpg" | cksum)
        b=$(curl -s --max-time 3 "http://$ip:8000/frame.jpg" | cksum)
        [ -n "$a" ] && [ "$a" != "$b" ] && [ "${a%% *}" != 4294967295 ] && { ok=1; break; }
    done
    if [ -n "$ok" ]; then echo "$h ($ip): camera streaming"
    else echo "$h ($ip): no new frames; if 'dmesg' there shows 'stream on failed', reboot it" >&2; fi
done

open "$HERE/dual.html" 2>/dev/null || echo "open $HERE/dual.html in a browser"
echo "stop with: tools/calib/compare.sh stop"
