"""Live depth demo: Pi Cam -> Depth Anything V2 Small (ONNX) -> browser. Demo only, not rover code.

usage on the Pi:
  rpicam-vid -n -t 0 --codec mjpeg --width 640 --height 360 --framerate 10 -o - | \
    python3 live_depth.py ~/models/dav2_small_int8.onnx 252
then open http://<pi-ip>:8080/ on the laptop.
Shows camera | relative depth (bright = near) and the FPS. Not metres.
"""
import sys, time, threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2, numpy as np, onnxruntime as ort

model, size = sys.argv[1], int(sys.argv[2])
so = ort.SessionOptions(); so.intra_op_num_threads = 4
so.add_session_config_entry("session.intra_op.allow_spinning", "0")  # no busy-wait between frames (PI_SETUP_LOG step 15)
sess = ort.InferenceSession(model, so, providers=["CPUExecutionProvider"])
inp = sess.get_inputs()[0].name
mean, std = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)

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
        rgb = img[:, :, ::-1].astype(np.float32) / 255.0
        x = ((cv2.resize(rgb, (size, size)) - mean) / std).transpose(2, 0, 1)[None].astype(np.float32)
        d = sess.run(None, {inp: x})[0].squeeze()
        d = (d - d.min()) / (d.max() - d.min() + 1e-6)
        h, w = img.shape[:2]
        dm = cv2.resize(cv2.applyColorMap((d * 255).astype(np.uint8), cv2.COLORMAP_INFERNO), (w, h))
        now = time.time(); fps = 1.0 / (now - t_prev); t_prev = now
        cv2.putText(dm, f"{fps:.1f} FPS  relative depth (bright = near)", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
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
