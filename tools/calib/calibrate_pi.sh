#!/usr/bin/env bash
# Intrinsic calibration of one OV9281 camera, run from the PC (Git Bash).
#
#   tools/calib/calibrate_pi.sh <pi-ip or ssh alias> <name> [target-views]
#   e.g. tools/calib/calibrate_pi.sh 192.168.1.94 pi3b-2026-11-03
#        tools/calib/calibrate_pi.sh pi4 pi4b-2026-12-15      (Mac: the ~/.ssh/config aliases pi3 / pi4)
#
# 1. copies tools/calib/live.py to the Pi (~/t) and starts the live view on port 8000
# 2. runs the auto capture into calib/<name>/ until you press Ctrl+C
#    (resumes if calib/<name>/ already has views)
# 3. calibrates (calib_solve.py) and checks stability (stability.py)
# Env: PI_USER (default tom), PYTHON (default python3, else python; needs tools/calib/requirements.txt)
set -euo pipefail
HOST=${1:?pi ip or ssh alias}; NAME=${2:?name, e.g. pi3b-2026-11-03}; TARGET=${3:-60}
PI_USER=${PI_USER:-tom}
PY=${PYTHON:-$(command -v python3 || command -v python)}
# an ssh alias (pi3, pi4) is used as it is (its key and user); a bare IP as $PI_USER@IP
IP=$(ssh -G "$HOST" 2>/dev/null | awk '/^hostname /{print $2}'); IP=${IP:-$HOST}
if [ "$IP" = "$HOST" ]; then SSHT="$PI_USER@$IP"; else SSHT="$HOST"; fi
HERE=$(cd "$(dirname "$0")" && pwd)
OUT="$HERE/../../calib/$NAME"
export PYTHONIOENCODING=utf-8

"$PY" -c "import cv2, numpy" 2>/dev/null || { echo "Fehlt: $PY -m pip install -r tools/calib/requirements.txt"; exit 1; }

echo "== 1/4 live.py auf $SSHT ($IP) starten"
ssh "$SSHT" 'mkdir -p ~/t'
scp -q "$HERE/live.py" "$SSHT:t/live.py"
ssh "$SSHT" 'cd ~/t; pkill -f "[l]ive.py"; pkill rpicam-vid; sleep 1
  setsid nohup timeout 10800 python3 live.py 1280 800 10 95 > live.log 2>&1 < /dev/null &
  exit 0'
for _ in $(seq 30); do
  curl -s -m 3 -o /dev/null "http://$IP:8000/frame.jpg" && break
  sleep 2
done || true
curl -s -m 3 -o /dev/null "http://$IP:8000/frame.jpg" || { echo "Kein Bild von $IP:8000 – ~/t/live.log auf dem Pi prüfen"; exit 1; }

echo "== 2/4 Aufnahme nach calib/$NAME"
echo "   Livebild:   http://$IP:8000"
echo "   Tablet:     http://$IP:8000/board  (antippen = Vollbild)"
echo "   Strg+C beendet die Aufnahme, sobald die Seite FERTIG meldet."
trap 'echo' INT
"$PY" "$HERE/calib_capture.py" "$IP" "$OUT" "$TARGET" || true
trap - INT

echo "== 3/4 Kalibrierung"
"$PY" "$HERE/calib_solve.py" "$OUT"

echo "== 4/4 Stabilität"
"$PY" "$HERE/stability.py" "$OUT"

echo
echo "Livebild läuft weiter (stoppt nach 3 h). Sofort beenden:"
echo "  ssh $SSHT 'pkill -f \"[l]ive.py\"; pkill rpicam-vid'"
