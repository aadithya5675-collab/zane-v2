"""One measurement: object straight ahead. Lidar distance (converted to the camera) vs metric depth models.
usage: python3 depth_vs_lidar.py LABEL   -> appends a row to ~/depth_vs_lidar.csv"""
import sys, math, subprocess, time, csv, os
import numpy as np, cv2, onnxruntime as ort, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
YAW, LX, LY = 0.264, 0.0, 0.038          # lidar pose (4-face test)
CX, CY = 0.23, 0.0                        # camera pose in base_link
label = sys.argv[1]
rclpy.init(); n = Node("dvl"); S = []
n.create_subscription(LaserScan, "/scan_raw", lambda m: S.append(np.array(m.ranges)), qos_profile_sensor_data)
while len(S) < 15: rclpy.spin_once(n, timeout_sec=0.5)
m_ang = None
R = np.nanmedian(np.where(np.isfinite(np.array(S)), np.array(S), np.nan), 0)
inc = 2 * math.pi / len(R); a = -math.pi + np.arange(len(R)) * inc
x = LX + R * np.cos(a + YAW); y = LY + R * np.sin(a + YAW)
sel = np.isfinite(R) & (np.abs(y - CY) < 0.12) & (x > CX + 0.05)
if sel.any():
    k = np.argmin(np.where(sel, x, np.inf)); hit = (x[k], y[k])
    near = sel & (np.hypot(x - hit[0], y - hit[1]) < 0.08)          # the object surface around the closest point
    ox, oy = float(np.median(x[near])), float(np.median(y[near]))
else:
    ox, oy = float("nan"), 0.0
lidar_cam = ox - CX                                                 # distance from camera front, straight ahead
FX = 768 / math.tan(math.radians(51))                               # ~102 deg horizontal view over 1536 px
u = 0.5 - (FX * (oy - CY) / max(lidar_cam, 0.1)) / 1536             # object column as a fraction of image width
v = 0.5 - (FX * (0.27 - 0.24) / max(lidar_cam, 0.1)) / 864         # lidar plane 3 cm above the lens
subprocess.run(["rpicam-still", "-n", "-t", "1200", "--width", "1536", "--height", "864", "-o", "/tmp/dvl.jpg"], capture_output=True)
img = cv2.imread("/tmp/dvl.jpg")[:, :, ::-1].astype(np.float32) / 255
# camera is upright in the new mount (no flip)
mean, std = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)
row = {"label": label, "lidar_m": round(lidar_cam, 3), "u": round(u, 3), "v": round(v, 3)}
MODELS = [("indoor", "dav2_metric_indoor_small_int8.onnx", True, (252, 448)),
          ("outdoor", "dav2_metric_outdoor_small_int8.onnx", True, (252, 448)),
          ("midas_rel", "midas_v21_small.onnx", True, (256, 256)),          # relative inverse depth, not metres
          ("fastdepth", "fast_depth_256x320.onnx", False, (256, 320))]
for name, fn, imnorm, (h, w) in MODELS:
    s = ort.InferenceSession(os.path.expanduser("~/models/" + fn), providers=["CPUExecutionProvider"])
    z = (cv2.resize(img, (w, h)) - mean) / std if imnorm else cv2.resize(img, (w, h))
    d = s.run(None, {s.get_inputs()[0].name: z.transpose(2, 0, 1)[None].astype(np.float32)})[0].squeeze()
    H, W = d.shape; r0, c0 = int(H * v), int(W * u); hw = max(2, int(W * 0.012)); hh = max(2, int(H * 0.03))
    patch = d[r0 - hh:r0 + hh + 1, c0 - hw:c0 + hw + 1]           # small patch where the lidar says the object is
    row[name] = round(float(np.median(patch)), 3)
cv2.imwrite(os.path.expanduser(f"~/frames/dvl_{label}.jpg"), (img[:, :, ::-1] * 255).astype(np.uint8))
f = os.path.expanduser("~/depth_vs_lidar.csv"); new = not os.path.exists(f)
with open(f, "a", newline="") as fh:
    wr = csv.DictWriter(fh, fieldnames=list(row)); new and wr.writeheader(); wr.writerow(row)
print(row)
