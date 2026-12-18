"""Rover dashboard on http://<pi>:8080/ : five buttons and the live map (map_view on :8081).

  Start scan  - sensors, odometry, SLAM and the map view. Motors OFF, no Nav2, no exploration.
  Stop scan   - stops it.
  Reset scan  - stops and starts the scan again, so the map starts empty.
  Start run   - WITH MOTORS: drive forward, turn toward open space when the lidar sees something ahead
                (forward_avoid). Asks for confirmation in the browser.
  Stop run    - stops everything, then sets both motor pins to neutral and switches the pulses off.

Only one of scan/run can be active. Actions run one at a time in a worker thread, so the page stays
responsive while a stop takes a few seconds. Not a ROS node: it only starts and stops `ros2 launch`.
"""
import json
import os
import signal
import subprocess
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

LAUNCH = ['ros2', 'launch', 'zane_bringup', 'run.launch.py']
MODES = {
    # stm:=true (operator 2026-12-18): the STM32 drives the ESC and owns the IMU; the run moves only while the
    # transmitter's CH6 is at AUTO (the STM32 refuses Pi commands in OFF/MANUAL).
    'scan': LAUNCH + ['motors:=false', 'nav:=false', 'explore:=false', 'stm:=true'],
    # simple run (operator 2026-12-15): forward + lidar avoid, no Nav2/costmaps/exploration
    'run': LAUNCH + ['motors:=true', 'nav:=false', 'explore:=false', 'simple:=true', 'stm:=true'],   # no frames (2026-12-17)
}
# processes of ours that must be gone after a stop. Matched on the PROGRAM being run (first argument, or the
# script after python3/taskset), never on text anywhere in the command line: that once matched an SSH shell
# whose command merely mentioned these paths and killed it (2026-12-15).
OUR_PROGRAM_DIRS = ('/opt/ros/jazzy/lib/', '/home/zane/zane-v2/install/')
OUR_ROS2_VERBS = (('launch', 'zane_bringup'), ('bag', 'record'), ('run', 'zane_'))
OUR_RECORDER = '/home/zane/zane-v2/bench/record_frames.py'   # depth frames, started by run.launch.py frames:=true
LOG = '/tmp/zane_dashboard_launch.log'


def neutral_pins(chip=4, pins=(12, 13), neutral=1500):
    """Both motor channels to neutral, then pulses off. Same as the manual stop used in testing."""
    try:
        import lgpio
    except ImportError:
        return 'lgpio missing'
    h = lgpio.gpiochip_open(chip)
    try:
        for p in pins:
            lgpio.gpio_claim_output(h, p, 0)
            lgpio.tx_servo(h, p, neutral, 50)
        time.sleep(0.3)
        for p in pins:
            lgpio.tx_servo(h, p, 0)
            lgpio.gpio_write(h, p, 0)
    finally:
        lgpio.gpiochip_close(h)
    return 'pins neutral, pulses off'


def is_ours(cmd):
    """True for ROS programs this dashboard starts; False for shells, ssh, editors, the dashboard itself."""
    args = cmd.split()
    while args and os.path.basename(args[0]) in ('taskset', 'chrt', 'python3') or (args and args[0].startswith('-')):
        args = args[1:]
        while args and (args[0].startswith('-') or args[0].replace(',', '').isdigit()):   # taskset -c 0,1 / chrt -f 40
            args = args[1:]
    if not args or 'zane_dashboard' in args[0]:
        return False
    prog = args[0]
    if prog.startswith(OUR_PROGRAM_DIRS) or prog == OUR_RECORDER:
        return True
    if os.path.basename(prog) == 'ros2' and len(args) >= 3:
        return any(args[1] == v and args[2].startswith(p) for v, p in OUR_ROS2_VERBS)
    return False


def leftover_pids(me=None):
    me = me or os.getpid()
    out = subprocess.run(['ps', '-u', str(os.getuid()), '-o', 'pid=,cmd='], capture_output=True, text=True).stdout
    pids = []
    for line in out.splitlines():
        pid, _, cmd = line.strip().partition(' ')
        if pid.isdigit() and int(pid) != me and is_ours(cmd):
            pids.append(int(pid))
    return pids


class Controller:
    def __init__(self):
        self.proc = None
        self.mode = None
        self.since = None
        self.busy = threading.Lock()
        self.message = 'idle'

    def status(self):
        alive = self.proc is not None and self.proc.poll() is None
        tail = ''
        if os.path.exists(LOG):
            with open(LOG, errors='replace') as f:
                lines = [ln for ln in f.read().splitlines()[-400:]
                         if any(k in ln for k in ('MOTORS', 'Managed nodes are active', 'Begin navigating',
                                                  'no valid path', 'died', 'ERROR', 'map view on'))]
                tail = '\n'.join(ln[-160:] for ln in lines[-8:])
        # elapsed is computed here: the Pi's clock and the browser's clock can differ (no internet time)
        return {'mode': self.mode if alive else None, 'since': self.since if alive else None,
                'elapsed': round(time.time() - self.since) if alive and self.since else None,
                'busy': self.busy.locked(), 'message': self.message, 'log': tail}

    def _start(self, mode):
        if self.proc is not None and self.proc.poll() is None:
            self.message = f'{self.mode} is already running: stop it first'
            return
        log = open(LOG, 'w')
        self.proc = subprocess.Popen(MODES[mode], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.mode, self.since = mode, time.time()
        self.message = f'{mode} started'

    def _stop(self):
        if self.proc is not None and self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGINT)   # lets esc_driver send neutral itself
            except ProcessLookupError:
                pass
            try:
                self.proc.wait(15)
            except subprocess.TimeoutExpired:
                pass
        for sig, wait in ((signal.SIGTERM, 3), (signal.SIGKILL, 1)):
            pids = leftover_pids()
            if not pids:
                break
            for p in pids:
                try:
                    os.kill(p, sig)
                except ProcessLookupError:
                    pass
            time.sleep(wait)
        pins = neutral_pins()
        left = leftover_pids()
        self.proc, self.mode, self.since = None, None, None
        self.message = f'stopped ({pins})' + (f'; still running: {left}' if left else '')

    def do(self, action):
        def work():
            with self.busy:
                if action == 'start_scan':
                    self._start('scan')
                elif action == 'stop_scan':
                    if self.mode == 'run':
                        self.message = 'the run is active: use Stop run'
                        return
                    self._stop()
                elif action == 'reset_scan':
                    if self.mode == 'run':
                        self.message = 'the run is active: use Stop run'
                        return
                    self._stop()
                    self._start('scan')
                    self.message = 'scan restarted with an empty map'
                elif action == 'start_run':
                    self._start('run')
                elif action == 'stop_run':
                    self._stop()
        if self.busy.locked():
            self.message = 'busy, try again in a moment'
            return
        threading.Thread(target=work, daemon=True).start()


PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>zane rover</title>
<style>body{font-family:sans-serif;background:#111;color:#eee;margin:16px}
button{font-size:18px;padding:12px 18px;margin:4px;border:0;border-radius:6px;cursor:pointer}
.scan{background:#2d6cdf;color:#fff}.run{background:#1f9d55;color:#fff}.stop{background:#c0392b;color:#fff}
#st{font-size:20px;margin:10px 0}#log{white-space:pre-wrap;font-size:12px;color:#aaa}
</style></head><body>
<h2>zane rover</h2>
<div><button class="scan" onclick="act('start_scan')">Start scan</button>
<button class="stop" onclick="act('stop_scan')">Stop scan</button>
<button class="scan" onclick="act('reset_scan')">Reset scan</button></div>
<div><button class="run" onclick="if(confirm('Start the run WITH MOTORS? Clear area, someone at the E-stop.'))act('start_run')">Start run</button>
<button class="stop" onclick="act('stop_run')">Stop run</button></div>
<div id="st">...</div><div id="msg"></div><div id="log"></div>
<div id="maphint">live map appears here while scan or run is active</div>
<img id="map" style="display:none;border:1px solid #333;margin-top:8px;max-width:100%">
<script>
function act(a){fetch('/api/'+a,{method:'POST'}).then(()=>poll())}
let mapOn=false;
function poll(){fetch('/api/status').then(r=>r.json()).then(s=>{
 let t=s.mode?('ACTIVE: '+s.mode.toUpperCase()+' for '+s.elapsed+' s'):'nothing running';
 if(s.busy)t+=' (working...)';
 document.getElementById('st').textContent=t;
 document.getElementById('msg').textContent=s.message;
 document.getElementById('log').textContent=s.log;
 const m=document.getElementById('map'), h=document.getElementById('maphint');
 mapOn=!!s.mode; if(!mapOn){m.style.display='none';h.style.display='block'}
})}
setInterval(poll,1000);poll();
// the map view serves its latest frame as one JPEG; reload it twice a second while scan/run is active
const mapImg=document.getElementById('map');
mapImg.onload=()=>{mapImg.style.display='block';document.getElementById('maphint').style.display='none'};
setInterval(()=>{if(mapOn)mapImg.src='/map.jpg?'+Date.now()},500);
</script></body></html>"""


def make_handler(ctl):
    class H(BaseHTTPRequestHandler):
        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/api/status':
                self._send(200, json.dumps(ctl.status()).encode(), 'application/json')
            elif self.path.startswith('/map.jpg'):
                # pass map_view's latest frame through this same address (some browsers block other ports)
                try:
                    with urllib.request.urlopen('http://127.0.0.1:8081/latest.jpg', timeout=1.0) as r:
                        self._send(200, r.read(), 'image/jpeg')
                except Exception:
                    self._send(503, b'', 'text/plain')
            else:
                self._send(200, PAGE.encode(), 'text/html; charset=utf-8')

        def do_POST(self):
            action = self.path.rsplit('/', 1)[-1]
            if action not in ('start_scan', 'stop_scan', 'reset_scan', 'start_run', 'stop_run'):
                return self._send(404, b'unknown action', 'text/plain')
            ctl.do(action)
            self._send(200, b'ok', 'text/plain')

        def log_message(self, *a):
            pass
    return H


def main(port=8080):
    ctl = Controller()
    print(f'dashboard on http://0.0.0.0:{port}/', flush=True)
    ThreadingHTTPServer(('0.0.0.0', port), make_handler(ctl)).serve_forever()


if __name__ == '__main__':
    main()
