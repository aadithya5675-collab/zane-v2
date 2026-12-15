"""Time Depth Anything V2 Small on ncnn (futz12/ncnn_dptv2 export). Benchmark only, not rover code.

usage: python3 ncnn_bench.py MODEL_PREFIX IMAGE SIZE THREADS FP16(0/1) SECONDS [out.jpg]
MODEL_PREFIX = path without .ncnn.param/.ncnn.bin. Pre-processing copied from the repo's main.cpp.
"""
import sys, time
import cv2, numpy as np, ncnn

prefix, image, size, threads, fp16, dur = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), sys.argv[5] == "1", float(sys.argv[6])
net = ncnn.Net()
net.opt.use_vulkan_compute = False
net.opt.num_threads = threads
net.opt.use_fp16_arithmetic = fp16; net.opt.use_fp16_storage = fp16; net.opt.use_fp16_packed = fp16
net.load_param(prefix + ".ncnn.param"); net.load_model(prefix + ".ncnn.bin")

img = cv2.resize(cv2.imread(image), (size, size))
mean, norm = [123.675, 116.28, 103.53], [1 / 58.395, 1 / 57.12, 1 / 57.375]

def run():
    m = ncnn.Mat.from_pixels(img, ncnn.Mat.PixelType.PIXEL_BGR, size, size)
    m.substract_mean_normalize(mean, norm)
    ex = net.create_extractor(); ex.input("in0", m)
    return np.array(ex.extract("out0")[1])

run()
t0, lat = time.time(), []
while time.time() - t0 < dur:
    a = time.perf_counter(); d = run(); lat.append(time.perf_counter() - a)
lat.sort()
print(f"ncnn {size}x{size} threads={threads} fp16={int(fp16)}: {len(lat)/dur:.2f} FPS, median {lat[len(lat)//2]*1000:.0f} ms, p99 {lat[int(len(lat)*.99)]*1000:.0f} ms", flush=True)
if len(sys.argv) > 7:
    d = np.squeeze(d); d = (d - d.min()) / (d.max() - d.min() + 1e-6)
    cv2.imwrite(sys.argv[7], cv2.applyColorMap((d * 255).astype(np.uint8), cv2.COLORMAP_INFERNO))
