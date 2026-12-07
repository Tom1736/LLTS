#!/bin/sh
# Record both cameras while the ball is moved around at different distances (raw 8-bit, the
# tracker's 1 ms exposure, gain ~ register 154), for checking detection at distance offline.
# Start each recording with the ball out of view for ~2 s (background). Frames are zstd-compressed
# onto each Pi's SD card (~/ball_rec) while recording; "fetch" copies everything to the Mac at the end.
# usage: tools/record_ball.sh rec [seconds (60)] [width 640|1280 (640)] [fps (20)]
#        tools/record_ball.sh fetch [out dir (recordings/ball_DATE_TIME)]
set -e
PI3="ssh -o BatchMode=yes pi3"
PI4="ssh -o BatchMode=yes -o HostName=192.168.1.88 pi4"
ROOT=$(cd "$(dirname "$0")/.." && pwd)

if [ "$1" = fetch ]; then
    OUT=${2:-$ROOT/recordings/ball_$(date +%Y%m%d_%H%M%S)}
    mkdir -p "$OUT/A" "$OUT/B"
    echo "copying to $OUT ..."
    $PI3 'cd ~/ball_rec && tar cf - .' | tar xf - -C "$OUT/A" & A=$!
    $PI4 'cd ~/ball_rec && tar cf - .' | tar xf - -C "$OUT/B"
    wait $A
    $PI3 'rm -rf ~/ball_rec'; $PI4 'rm -rf ~/ball_rec'
    ls -R "$OUT"
    exit 0
fi

SECS=${2:-60}; W=${3:-640}; FPS=${4:-20}; H=$((W * 5 / 8))
NAME=${W}_$(date +%H%M%S)
STOP="pkill -INT -f '[f]ollow3d'; sleep 1; pkill -x aimcam_crop; pkill -x aimcam; pkill -x rpicam-raw; true"
REC="mkdir -p ~/ball_rec && cd ~/ball_rec && echo '${W}x$H $FPS fps $SECS s' > $NAME.txt && \
     rpicam-raw -n -t ${SECS}000 --mode $W:$H:8 --width $W --height $H --framerate $FPS --shutter 1000 --gain 9.625 \
     --awbgains 1,1 --flush --save-pts $NAME.pts -o - 2>$NAME.err | zstd -1 -q -f -o $NAME.raw.zst"

$PI3 "$STOP"; $PI4 "$STOP"
echo "recording ${W}x$H at $FPS fps for $SECS s: ball out of view for the first 2 s"
$PI3 "$REC" & A=$!
$PI4 "$REC" & B=$!
wait $A; wait $B
echo "done: A $($PI3 "grep -vc '#' ~/ball_rec/$NAME.pts") frames, B $($PI4 "grep -vc '#' ~/ball_rec/$NAME.pts") frames (kept on the Pis)"
