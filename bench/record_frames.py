"""Record Pi Cam frames during a run for depth training (PLAN_2026-12-17 section D1). Runs no model: recording only.

  python3 record_frames.py SESSION         -> ~/depthdata/SESSION/<unix_time_ns>.jpg + camera.json
Started by run.launch.py (frames:=true) with the same SESSION name as the bag, so frames match /scan_raw by time
(wall clock = ROS time on the Pi). Stamps are arrival time, ~50-100 ms after exposure (plan D1, ignored when straight).
Settings: the 1536x864 crop mode used for all calibration (fx 982, cy 452); 2 fps; short (sport) exposure so motion blur
is small and the spinning lidar dot draws only a short arc; fixed focus so the image scale never changes.
"""
import json
import os
import signal
import subprocess
import sys
import time

CAM = ['rpicam-vid', '-n', '-t', '0', '--codec', 'mjpeg', '--width', '1536', '--height', '864', '--framerate', '2',
       '--exposure', 'sport', '--autofocus-mode', 'manual', '--lens-position', '12', '--flush', '-o', '-']
# sport exposure, not a fixed 4 ms shutter: 4 ms blows out sunlit sand (Fable review); sport keeps shutters short.
# lens-position 12: measured 2026-12-17, only 12-15 is sharp on this module (0.5-8 all blurred, autofocus picks 12).
# --flush: without it the end of each JPEG waits in rpicam's buffer until the next frame, stamping files 0.5 s late.


def split_jpegs(buf):
    """Complete JPEGs in buf (back-to-back, as rpicam-vid writes them) and the unfinished rest."""
    frames = []
    while True:
        a = buf.find(b'\xff\xd8')
        b = buf.find(b'\xff\xd9', a + 2)
        if a < 0 or b < 0:
            return frames, buf
        frames.append(buf[a:b + 2])
        buf = buf[b + 2:]


def main(session):
    out = os.path.expanduser(f'~/depthdata/{session}')
    os.makedirs(out, exist_ok=True)
    json.dump({'cmd': CAM, 'fx': 982.0, 'fy': 982.0, 'cx': 768.0, 'cy': 452.0, 'w': 1536, 'h': 864,
               'cam_pose_base_link': [0.23, 0.0, 0.24, 0.0, 0.0, 0.0], 'stamp': 'arrival time, unix ns'},
              open(os.path.join(out, 'camera.json'), 'w'), indent=1)
    cam = subprocess.Popen(CAM, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    stop = lambda *_: cam.terminate()   # launch stops us with SIGINT/SIGTERM; take the camera down with us
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    buf, n = b'', 0
    while True:
        chunk = cam.stdout.read1(65536)
        if not chunk:
            break
        frames, buf = split_jpegs(buf + chunk)
        for jpg in frames:
            with open(os.path.join(out, f'{time.time_ns()}.jpg'), 'wb') as f:
                f.write(jpg)
            n += 1
            if n % 20 == 0:
                print(f'{n} frames in {out}', flush=True)
    cam.wait()
    print(f'stopped: {n} frames in {out}', flush=True)


if __name__ == '__main__':
    if sys.argv[1:] == ['--selftest']:
        j = lambda x: b'\xff\xd8' + x + b'\xff\xd9'
        f, rest = split_jpegs(j(b'a') + j(b'bb') + b'\xff\xd8cc')
        assert f == [j(b'a'), j(b'bb')] and rest == b'\xff\xd8cc'
        print('selftest ok')
    else:
        main(sys.argv[1])
