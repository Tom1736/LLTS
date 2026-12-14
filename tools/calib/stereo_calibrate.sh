#!/usr/bin/env bash
# Stereo step 1 (docs/calibration.md) from the Mac: the tablet board seen by both cameras at once.
#
#   tools/calib/stereo_calibrate.sh <intrinsics A> <intrinsics B> <name> [target pairs (20)]
#   e.g. tools/calib/stereo_calibrate.sh pi3b-2026-12-15 pi4b-2026-12-15 stereo-2026-12-15
#
# A = the stereo calibration's camera A = Pi 3B (ssh alias pi3), B = Pi 4B (pi4). The intrinsics are
# calib/<intrinsics>/calibration.json from calibrate_pi.sh, one per camera.
# 1. starts live.py (1280x800) on both Pis; stops the trackers' camera programs first
# 2. saves board pairs into recordings/<name>/ until Ctrl+C (resumes if pairs are there)
# 3. fits camera B's rotation: calib/<name>/stereo.json (stereo_solve.py)
# Tablet: http://<pi>:8000/board, held where BOTH cameras see the whole board (0.7-2.5 m).
set -euo pipefail
CA=${1:?intrinsics of camera A (Pi 3B)}; CB=${2:?intrinsics of camera B (Pi 4B)}; NAME=${3:?name}; TARGET=${4:-20}
HERE=$(cd "$(dirname "$0")" && pwd); ROOT="$HERE/../.."
PY=${PYTHON:-$(command -v python3 || command -v python)}
"$PY" -c "import cv2, numpy, scipy" 2>/dev/null || { echo "Fehlt: $PY -m pip install -r tools/calib/requirements.txt scipy"; exit 1; }
for c in "$CA" "$CB"; do [ -f "$ROOT/calib/$c/calibration.json" ] || { echo "calib/$c/calibration.json fehlt (erst calibrate_pi.sh)"; exit 1; }; done
IPA=$(ssh -G pi3 | awk '/^hostname /{print $2}'); IPB=$(ssh -G pi4 | awk '/^hostname /{print $2}')

echo "== 1/3 live.py auf beiden Pis"
for h in pi3 pi4; do
  ssh "$h" 'for c in acam fastcam slowcam aimcam_crop aimcam; do pkill -x $c; done; pkill -f "[f]ollow3d"; mkdir -p ~/t' || true
  scp -q "$HERE/live.py" "$h:t/live.py"
  ssh "$h" 'cd ~/t; pkill -f "[l]ive.py"; pkill rpicam-vid; sleep 1
    setsid nohup timeout 10800 python3 live.py 1280 800 10 95 > live.log 2>&1 < /dev/null &
    exit 0'
done
for ip in "$IPA" "$IPB"; do
  for _ in $(seq 30); do curl -s -m 3 -o /dev/null "http://$ip:8000/frame.jpg" && break; sleep 2; done
  curl -s -m 3 -o /dev/null "http://$ip:8000/frame.jpg" || { echo "Kein Bild von $ip:8000 – ~/t/live.log prüfen"; exit 1; }
done

echo "== 2/3 Paare nach recordings/$NAME"
echo "   Tablet:  http://$IPA:8000/board  (antippen = Vollbild)"
echo "   Status:  http://$IPA:8000  und  http://$IPB:8000"
echo "   Strg+C, sobald FERTIG gemeldet wird."
trap 'echo' INT
"$PY" "$HERE/stereo_capture.py" "$IPA" "$IPB" "$ROOT/recordings/$NAME" "$TARGET" || true
trap - INT

echo "== 3/3 Stereo-Fit"
"$PY" "$HERE/stereo_solve.py" "$ROOT/recordings/$NAME" --cal-a "calib/$CA/calibration.json" --cal-b "calib/$CB/calibration.json" --save "$NAME"
echo
echo "live.py läuft weiter (stoppt nach 3 h). Vor dem Tracking/der Laser-Kampagne beenden:"
echo "  for h in pi3 pi4; do ssh \$h 'pkill -f \"[l]ive.py\"; pkill rpicam-vid'; done"
