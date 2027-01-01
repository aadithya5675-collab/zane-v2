"""The whole camera program once, with the real network and a picture of the rover, without ROS and camera:  train/.venv/Scripts/python bench/test_camera.py
Starts it with the settings of the arena, all sensors on, so that a setting that is missing or misspelt shows here and not at the start of a run."""
import glob
import io
import sys
import time

import cv2
import numpy as np
import yaml

import cam_map_replay as R

model = R.ROOT / 'train/out/depth_opt/da3s_336x182_half_all12_mm.onnx'
ch = R.stand_ins()
arena = yaml.safe_load(open(R.ROOT / 'packages/zane_drive/config/forward_avoid_arena.yaml', encoding='utf8'))['camera_hazards']['ros__parameters']
R.over.update(arena, model=str(model), bench_dir=str(R.ROOT / 'bench'), tune_file='none', overlay_port=0, luna=True, luna_act=True, fusion=True, tag_cm=18.0)
n = R.node(ch)
assert set(arena) <= set(n.cfg), set(arena) - set(n.cfg)                # a setting of the arena file that the program does not know
R.clock[0] = 1000.0
n.odom.extend((999 + k / 20, 0.0, 0.0, 0.0) for k in range(60))
pics = sorted(glob.glob(str(R.ROOT / 'bags/frames_*/*/*.jpg')))
img = cv2.imread(pics[len(pics) // 2]) if pics else np.full((864, 1536, 3), 120, np.uint8)
jpg = cv2.imencode('.jpg', cv2.resize(img, (1536, 864)))[1].tobytes()
mean, std = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)
done = None
for k in range(3):
    n.frame = jpg, 999.5 + k / 5
    done = n._step(n.cfg, mean, std, done)
n._publish()
n._publish_map()
# a board with its tag 2 m before the lens, straight ahead: number and place go to forward_avoid, and the picture says it
board = np.full((864, 1536), 150, np.uint8)
board[189:369, 678:858] = 235
board[235:323, 724:812] = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 21, 88)
n.frame = cv2.imencode('.jpg', board)[1].tobytes(), 1001.0
n.yaw.extend((1000.5 + k / 20, 0.0) for k in range(20))
R.saving.append(True)
n._measure()
assert np.abs(np.array(R.said['camera/tags']) - (0, 0, 0, 21, 2.22, 0)).max() < .05, R.said['camera/tags']
n.frame = jpg, 1001.2
n._step(n.cfg, mean, std, done)
# the TF-Luna goes over a crater the camera found, and over one that is flat sand
def crater(y):
    n.map.add(1000.0, (0.0, 0.0, 0.0), [(ch.hazard_map.CRATER, np.array([(x / 100, y + z / 100) for x in range(68, 84, 4) for z in range(-6, 7, 4)]), -0.05)] * 3, np.zeros((0, 2)))


def spots(name):
    return np.array(R.said[name]).reshape(-1, 2)


crater(0.15), crater(-0.15)
n._publish()
both = spots('camera/craters')
for k in range(300):                                            # 6 s at 0.25 m/s: over the left one, then back at the start over the right one
    t, side = 1000.0 + k / 50, .15 if k < 150 else -.15
    n.noses.append((t, 0.0))
    n.odom.append((t, k % 150 / 200 - .2, side, 0.0))
    n._on_luna(t, 0.0, 69 if side > 0 and .6 < n.odom[-1][1] + .65 < .9 else 45, 900)
n._publish()
left = spots('camera/craters')
assert (both[:, 1] < -.05).any() and (left[:, 1] > .05).any() and not (left[:, 1] < -.05).any(), left             # one confirmed, one taken away
assert abs(spots('camera/flat')[0] - (.75, -.15)).max() < .06 and len(R.said['luna']) == 40 and 'camera/status' in R.said, list(R.said)
print('camera ok:', R.said['camera/status'], '| pictures:', len(pics))
