"""Live depth demo: Pi Cam -> Depth Anything V2 Small (ONNX) -> browser. Demo only, not rover code.

usage on the Pi (add "metric flip" for a metric model on the upside-down Pi Cam):
  rpicam-vid -n -t 0 --codec mjpeg --width 640 --height 360 --framerate 10 -o - | \
    python3 live_depth.py ~/models/dav2_small_int8.onnx 252
then open http://<pi-ip>:8080/ on the laptop.
Shows camera | relative depth (bright = near) and the FPS. Not metres.
"""
import sys, time, threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2, numpy as np, onnxruntime as ort

model, size = sys.argv[1], int(sys.argv[2])
metric = len(sys.argv) > 3 and sys.argv[3] == 'metric'   # metric model: show metres, fixed colour scale
flip = len(sys.argv) > 4 and sys.argv[4] == 'flip'       # camera mounted upside down
MAX_M = 5.0
# optional lidar calibration "cal=A,B": distance = A * raw + B (bench/depth_vs_lidar.py, PI_SETUP_LOG step 29)
cal = next((tuple(map(float, a[4:].split(','))) for a in sys.argv[3:] if a.startswith('cal=')), None)
# optional per-frame floor calibration "floor=metric" or "floor=relative" (bench/floor_align.py, no lidar needed)
floor_kind = next((a[6:] for a in sys.argv[3:] if a.startswith('floor=')), None)
if floor_kind:
    import os
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from floor_align import FloorAligner
    aligner = FloorAligner(floor_kind)
so = ort.SessionOptions(); so.intra_op_num_threads = 4
so.add_session_config_entry("session.intra_op.allow_spinning", "0")  # no busy-wait between frames (PI_SETUP_LOG step 15)
sess = ort.InferenceSession(model, so, providers=["CPUExecutionProvider"])
inp = sess.get_inputs()[0].name
shape = sess.get_inputs()[0].shape
in_hw = (shape[2], shape[3]) if all(isinstance(v, int) for v in shape[2:]) else (size, size)   # fixed-size models
mean, std = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)
if 'fast_depth' in model:   # FastDepth (PINTO export): plain 0..1 RGB, no ImageNet normalisation
    mean, std = np.zeros(3, np.float32), np.ones(3, np.float32)

latest = {"jpg": None}
newest_frame = {"img": None}

def read_camera():
    # rpicam-vid writes back-to-back JPEGs; split on the start/end markers
    buf = b""
    while True:
        chunk = sys.stdin.buffer.read(65536)
        if not chunk:
            return
        buf += chunk
        while True:
            a = buf.find(b"\xff\xd8"); b = buf.find(b"\xff\xd9", a + 2)
            if a < 0 or b < 0:
                break
            newest_frame["img"] = cv2.imdecode(np.frombuffer(buf[a:b + 2], np.uint8), cv2.IMREAD_COLOR)
            buf = buf[b + 2:]

def infer():
    t_prev = time.time()
    while True:
        img = newest_frame["img"]
        if img is None:
            time.sleep(0.01); continue
        if flip:
            img = img[::-1, ::-1].copy()
        rgb = img[:, :, ::-1].astype(np.float32) / 255.0
        x = ((cv2.resize(rgb, (in_hw[1], in_hw[0])) - mean) / std).transpose(2, 0, 1)[None].astype(np.float32)
        d = sess.run(None, {inp: x})[0].squeeze()
        if cal:
            d = cal[0] * d + cal[1]
        if floor_kind:
            dd = aligner(d)
            if dd is None:
                continue        # no good floor fit yet
            d = dd
        h, w = img.shape[:2]
        if metric:
            dn = 1.0 - np.clip(d / MAX_M, 0, 1)            # fixed scale: bright = near, dark = 5 m or more
        else:
            dn = (d - d.min()) / (d.max() - d.min() + 1e-6)
        dm = cv2.resize(cv2.applyColorMap((dn * 255).astype(np.uint8), cv2.COLORMAP_INFERNO), (w, h))
        if metric:
            H, W = d.shape
            for fy in (0.25, 0.5, 0.75):                    # 3x3 grid of distances in metres
                for fx in (0.2, 0.5, 0.8):
                    v = float(np.median(d[int(H*fy)-3:int(H*fy)+4, int(W*fx)-3:int(W*fx)+4]))
                    px, py = int(w*fx), int(h*fy)
                    cv2.drawMarker(dm, (px, py), (0, 255, 0), cv2.MARKER_CROSS, 14, 2)
                    cv2.putText(dm, f"{v:.2f} m", (px - 34, py - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4)
                    cv2.putText(dm, f"{v:.2f} m", (px - 34, py - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
        now = time.time(); fps = 1.0 / (now - t_prev); t_prev = now
        label = (f"floor-calibrated metres (floor fit {100*aligner.frac:.0f}%)" if floor_kind else
                 "metric depth, lidar-calibrated metres" if cal else "metric depth, model metres (uncalibrated)") if metric else "relative depth (bright = near)"
        cv2.putText(dm, f"{fps:.1f} FPS  {label}", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        latest["jpg"] = cv2.imencode(".jpg", np.hstack([img, dm]), [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()

class Stream(BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f"); self.end_headers()
        try:
            while True:
                if latest["jpg"]:
                    self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\n\r\n" + latest["jpg"] + b"\r\n")
                time.sleep(0.1)
        except (BrokenPipeError, ConnectionResetError):
            pass
    def log_message(self, *a):
        pass

threading.Thread(target=read_camera, daemon=True).start()
threading.Thread(target=infer, daemon=True).start()
ThreadingHTTPServer(("0.0.0.0", 8080), Stream).serve_forever()
