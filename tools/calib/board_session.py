"""Intrinsics of both rig cameras in one session (calibrate_pi.sh steps 1-4 for each, in parallel).

One person moves the tablet board in front of both cameras; each camera keeps its own views,
grid and fit. What it does:
  1. starts the live view (live.py, port 8000) on each Pi; refuses if a tracker holds a camera
  2. runs calib_capture.py for each camera at the same time; the tablet shows
     http://<either pi>:8000/board, and this script serves one page for the person, with both
     cameras' pictures, 3x3 grids and what each still needs: http://<this pc>:8010
  3. stops a camera's capture once its own status (POST /status on its live view) has at least
     `target` views, every grid cell >= 3 (the page's FERTIG rule) and the four corner cells
     >= `corners` (6): with 3 per corner a synthetic test gave the corner distortion to +-4-5 px,
     the guide asks for < +-2, so a camera can go on past its page's FERTIG. A view whose .json or
     .jpg was cut off by the stop is removed.
  4. fits each finished camera (calib_solve.py) and checks it (stability.py)
If a capture ends by itself (a crash, Ctrl+C), that camera isn't fitted: run the same command
again, the views so far are kept and the capture goes on from them.

If stability.py reports a corner's distortion worse than +-2 px, run the same command with
--corners 10: the views are kept and the capture goes on until each corner has 10.

Checked on 2026-12-15 against stand-in live views (on the PC) that render board_9x6.png through a
known camera (fx 950, cx/cy 640/410, k1 -0.25, k2 0.08): one camera, 267 views: fx 950.4 +- 0.4,
cx/cy 640.1/408.9, k1 -0.2494, k2 0.076; both cameras in parallel: 266 / 351 views, fx 949.4 / 949.7,
cx/cy 639.3/409.6 and 639.6/410.1, k1 -0.248 / -0.250; each stopped by itself at its corner rule.
Survived a live-view restart mid-capture; a resumed run went on from its views. With 6 per corner one
stand-in camera still had +-4-5 px in two corners (its views reached 85 % of the corner radius).

usage: python tools/calib/board_session.py [--cam NAME IP OUTDIR]... [--target 60] [--corners 6]
                                          [--port 8010] [--no-live] [--sensor]
default cameras: A 192.168.1.94 calib/pi3b-<date> (Pi 3B, stereo camera A) and
                 B 192.168.1.88 calib/pi4b-<date> (Pi 4B, stereo camera B)
--no-live: the live views already run (or are stand-ins); --sensor: the page in sensor orientation
(the cameras hang upside down, so by default the page turns pictures and grids by 180 deg, as live.py)
"""
import argparse
import glob
import json
import os
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
ZONES = [["oben-links", "oben", "oben-rechts"], ["links", "NAH (näher, noch scharf)", "rechts"],
         ["unten-links", "unten", "unten-rechts"]]
CORNERS = ((0, 0), (0, 2), (2, 0), (2, 2))
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5"]


class Cam:
    def __init__(self, name, ip, out):
        self.name, self.ip = name, ip
        self.out = out if os.path.isabs(out) else os.path.join(ROOT, out)
        self.proc: subprocess.Popen | None = None
        self.state, self.status = "waiting", {}


def get_status(ip):
    try:
        return json.loads(urllib.request.urlopen(f"http://{ip}:8000/status", timeout=3).read() or b"{}")
    except (OSError, ValueError):
        return {}


def need(s, target, corners):
    """What is still missing, in sensor grid cells: [(gy, gx, have, want)], and whether views are short."""
    g = s.get("grid")
    if not g:
        return [(1, 1, 0, 3)], True
    miss = []
    for gy in range(3):
        for gx in range(3):
            want = corners if (gy, gx) in CORNERS else 3
            if g[gy][gx] < want:
                miss.append((gy, gx, g[gy][gx], want))
    return miss, s.get("n", 0) < target


def clean(out):
    """Remove views the stop may have cut off: a .json that doesn't parse, or one without its .jpg."""
    removed = []
    for js in sorted(glob.glob(os.path.join(out, "img_*.json"))):
        jpg = js[:-5] + ".jpg"
        try:
            json.load(open(js))
            ok = os.path.getsize(jpg) > 0
        except (OSError, ValueError):
            ok = False
        if not ok:
            for f in (js, jpg):
                if os.path.exists(f):
                    os.remove(f)
            removed.append(os.path.basename(js))
    for jpg in sorted(glob.glob(os.path.join(out, "img_*.jpg"))):
        if not os.path.exists(jpg[:-4] + ".json"):
            os.remove(jpg)
            removed.append(os.path.basename(jpg))
    return removed


def n_views(out):
    return len(glob.glob(os.path.join(out, "img_*.json")))


def start_live(cam):
    """live.py on the Pi, as calibrate_pi.sh step 1 (in a subshell: started that way it outlives ssh)."""
    host = f"tom@{cam.ip}"
    busy = subprocess.run(SSH + [host, "pgrep -x 'acam|fastcam|aimcam_crop' || true"], capture_output=True, text=True).stdout.strip()
    if busy:
        sys.exit(f"camera {cam.name} ({cam.ip}): a tracker holds the camera (pids {busy.split()}); stop it first")
    subprocess.run(SSH + [host, "mkdir -p ~/t"], check=True)
    subprocess.run(["scp", "-q", os.path.join(HERE, "live.py"), f"{host}:t/live.py"], check=True)
    # stop and start in two calls: the start's own command line contains "live.py ...", so a pkill
    # -f '[l]ive.py' in the same call kills the shell that runs it (ssh exit 255, nothing started)
    subprocess.run(SSH + [host, "pkill -f '[l]ive.py'; pkill rpicam-vid; sleep 1; true"], check=True)
    subprocess.run(SSH + [host, "cd ~/t && (setsid nohup timeout 10800 python3 live.py 1280 800 10 95 > live.log 2>&1 < /dev/null &)"],
                   check=True)


def wait_live(cam, secs=60):
    t0 = time.time()
    while time.time() - t0 < secs:
        try:
            urllib.request.urlopen(f"http://{cam.ip}:8000/frame.jpg", timeout=3).read()
            return True
        except OSError:
            time.sleep(2)
    return False


PAGE = """<!DOCTYPE html><html lang="de"><head><meta charset="utf-8"><title>Kalibrierung A + B</title>
<style>body{margin:0;background:#111;color:#eee;font:15px system-ui,sans-serif}
#cams{display:flex;gap:10px;padding:8px;flex-wrap:wrap}.cam{flex:1;min-width:420px}
img{width:100%;background:#222}.rot{transform:rotate(180deg)}
h2{margin:4px 0;font-size:18px}.done{color:#2f6}.fail{color:#f66}
table{border-collapse:collapse;margin:6px 0}td{width:58px;height:30px;text-align:center;border:1px solid #555;font-weight:bold}
.msg{min-height:1.3em}.need{color:#fd5;font-size:17px;min-height:1.3em}</style></head><body>
<div style="padding:8px 12px;background:#1b1b1b">Tablet: <b>http://__BOARD__:8000/board</b> &middot; Brett so halten, dass es in
<b>beiden</b> Bildern ganz drin ist, wo möglich; jede Kamera braucht ihre eigenen Ecken. Pro Position ~1 s stillhalten.
__ORIENT__</div><div id="cams"></div>
<script>
const ROT=__ROT__;
async function tick(){
  let st; try{st=await (await fetch('/state.json',{cache:'no-store'})).json();}catch(e){return;}
  const box=document.getElementById('cams');
  st.forEach((c,i)=>{
    let d=document.getElementById('c'+i);
    if(!d){d=document.createElement('div');d.className='cam';d.id='c'+i;
      d.innerHTML=`<h2></h2><img class="${ROT?'rot':''}"><div class=msg></div><div class=need></div><table></table>`;box.appendChild(d);
      const im=d.querySelector('img');const load=()=>{im.src=`http://${c.ip}:8000/frame.jpg?t=${Date.now()}`;};
      im.onload=()=>setTimeout(load,150);im.onerror=()=>setTimeout(load,1000);load();}
    const h=d.querySelector('h2');h.textContent=`Kamera ${c.name} (${c.ip}): ${c.n} Bilder - ${c.label}`;
    h.className=c.state==='done'||c.state==='fitted'?'done':c.state==='failed'?'fail':'';
    d.querySelector('.msg').textContent=c.msg||'';
    d.querySelector('.need').textContent=c.need||'';
    const g=c.grid||[[0,0,0],[0,0,0],[0,0,0]], w=c.want;
    const gr=ROT?g.slice().reverse().map(r=>r.slice().reverse()):g, wr=ROT?w.slice().reverse().map(r=>r.slice().reverse()):w;
    d.querySelector('table').innerHTML=gr.map((r,y)=>'<tr>'+r.map((v,x)=>`<td style="background:${v>=wr[y][x]?'#264':'#622'}">${v}/${wr[y][x]}</td>`).join('')+'</tr>').join('');
  });
}
setInterval(tick,500);tick();
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cam", nargs=3, action="append", metavar=("NAME", "IP", "OUTDIR"))
    ap.add_argument("--target", type=int, default=60)
    ap.add_argument("--corners", type=int, default=6)
    ap.add_argument("--port", type=int, default=8010)
    ap.add_argument("--no-live", action="store_true")
    ap.add_argument("--sensor", action="store_true")
    a = ap.parse_args()
    day = time.strftime("%Y-%m-%d")
    cams = [Cam(*c) for c in (a.cam or [("A", "192.168.1.94", f"calib/pi3b-{day}"), ("B", "192.168.1.88", f"calib/pi4b-{day}")])]
    rot = not a.sensor
    want = [[a.corners if (y, x) in CORNERS else 3 for x in range(3)] for y in range(3)]

    def hint(miss, short):
        if miss:
            gy, gx, have, w = min(miss, key=lambda m: m[2] - m[3])
            if rot:
                gy, gx = 2 - gy, 2 - gx            # name the cell as the turned page shows it
            return f"fehlt: {ZONES[gy][gx]} ({have}/{w}) - Brett GANZ an diesen Rand" if (gy, gx) != (1, 1) else f"fehlt: {ZONES[1][1]} ({have}/{w})"
        return "weiter: verschiedene Stellen, kippen" if short else ""

    def state_json():
        out = []
        for c in cams:
            miss, short = need(c.status, a.target, a.corners)
            label = {"waiting": "startet", "running": "läuft", "done": "FERTIG, Aufnahme beendet", "fitting": "FERTIG, wird berechnet",
                     "fitted": "FERTIG, berechnet", "failed": "Aufnahme abgebrochen"}[c.state]
            msg = (c.status.get("msg") or "").split(" | ")[0]     # the capture's own hint names cells in sensor orientation
            out.append(dict(name=c.name, ip=c.ip, n=c.status.get("n", n_views(c.out)), grid=c.status.get("grid"), want=want,
                            state=c.state, label=label, msg=msg if c.state == "running" else "",
                            need=hint(miss, short) if c.state == "running" else ""))
        return json.dumps(out).encode()

    page = (PAGE.replace("__BOARD__", cams[0].ip).replace("__ROT__", "true" if rot else "false")
            .replace("__ORIENT__", "Bilder um 180° gedreht (wie live.py)." if rot else "Bilder in Sensor-Ausrichtung."))

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):     # noqa: A002 (the base class's name)
            pass

        def do_GET(self):
            body, ctype = (state_json(), "application/json") if self.path.startswith("/state.json") else (page.encode(), "text/html; charset=utf-8")
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    srv = ThreadingHTTPServer(("0.0.0.0", a.port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect((cams[0].ip, 8000))
        me = s.getsockname()[0]
        s.close()
    except OSError:
        me = "localhost"

    if not a.no_live:
        for c in cams:
            print(f"camera {c.name}: starting the live view on {c.ip}", flush=True)
            start_live(c)
    for c in cams:
        if not wait_live(c):
            sys.exit(f"camera {c.name}: no picture from http://{c.ip}:8000 (~/t/live.log on the Pi)")
    print(f"\nPage for the person with the tablet: http://{me}:{a.port}  (or http://localhost:{a.port} here)")
    print(f"Tablet: http://{cams[0].ip}:8000/board  (tap = full screen)\n", flush=True)

    env = dict(os.environ, PYTHONIOENCODING="utf-8")     # the capture prints a check mark; cp1252 can't
    logs = {}
    for c in cams:
        os.makedirs(c.out, exist_ok=True)
        logs[c.name] = open(os.path.join(c.out, "..", f"capture_{os.path.basename(c.out)}.log"), "a", encoding="utf-8")
        c.proc = subprocess.Popen([sys.executable, "-u", os.path.join(HERE, "calib_capture.py"), c.ip, c.out, str(a.target)],
                                  stdout=logs[c.name], stderr=subprocess.STDOUT, env=env)
        c.state = "running"
    t_print = 0
    try:
        while any(c.state == "running" for c in cams):
            time.sleep(1)
            for c in cams:
                if c.state != "running":
                    continue
                c.status = get_status(c.ip) or c.status
                miss, short = need(c.status, a.target, a.corners)
                if c.status.get("grid") and not miss and not short:
                    c.proc.kill()
                    c.proc.wait(10)
                    removed = clean(c.out)
                    c.state = "done"
                    print(f"camera {c.name}: done, {n_views(c.out)} views" + (f" (removed cut-off {removed})" if removed else ""), flush=True)
                elif c.proc.poll() is not None:
                    removed = clean(c.out)
                    c.state = "failed"
                    print(f"camera {c.name}: the capture ended by itself (exit {c.proc.returncode}, log "
                          f"{logs[c.name].name}); {n_views(c.out)} views kept", flush=True)
            if time.time() - t_print > 3:
                t_print = time.time()
                print("  " + "   ".join(f"{c.name}: {c.status.get('n', n_views(c.out))} views, "
                                         f"{c.state if c.state != 'running' else hint(*need(c.status, a.target, a.corners)) or 'ok'}"
                                         for c in cams), flush=True)
    finally:
        for c in cams:
            if c.proc is not None and c.proc.poll() is None:
                c.proc.kill()
                c.proc.wait(10)
                clean(c.out)
                if c.state == "running":
                    c.state = "failed"
    for c in cams:
        if c.state != "done":
            continue
        c.state = "fitting"
        print(f"\n===== camera {c.name}: {c.out}", flush=True)
        for script in ("calib_solve.py", "stability.py"):
            print(f"== {script}", flush=True)
            subprocess.run([sys.executable, os.path.join(HERE, script), c.out], env=env, check=False)
        c.state = "fitted"
    bad = [c.name for c in cams if c.state != "fitted"]
    if bad:
        print(f"\nnot fitted: camera(s) {', '.join(bad)}: run the same command again to go on", flush=True)
    srv.shutdown()
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
