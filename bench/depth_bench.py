"""Time monocular depth ONNX models on the Pi CPU. Benchmark only, not rover code.

usage: python3 depth_bench.py IMAGE MODEL.onnx[:input_name] ...
Prints median / p90 ms per frame for each model, input size and thread count.
"""
import sys, time, statistics
import cv2, numpy as np, onnxruntime as ort

img = cv2.imread(sys.argv[1])[:, :, ::-1].astype(np.float32) / 255.0
mean, std = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)

for spec in sys.argv[2:]:
    path = spec.split(":")[0]
    for threads in (4, 2):
        so = ort.SessionOptions(); so.intra_op_num_threads = threads
        s = ort.InferenceSession(path, so, providers=["CPUExecutionProvider"])
        inp = s.get_inputs()[0]
        fixed = [d for d in inp.shape[2:] if isinstance(d, int)]
        sizes = [tuple(fixed)] if fixed else [(518, 518), (364, 364), (252, 252)]
        for h, w in sizes:
            x = ((cv2.resize(img, (w, h)) - mean) / std).transpose(2, 0, 1)[None].astype(np.float32)
            for _ in range(2): s.run(None, {inp.name: x})
            t = []
            for _ in range(10):
                t0 = time.perf_counter(); s.run(None, {inp.name: x}); t.append((time.perf_counter() - t0) * 1000)
            t.sort()
            print(f"{path:32s} {w}x{h} threads={threads}: median {statistics.median(t):6.0f} ms  p90 {t[8]:6.0f} ms  ({1000/statistics.median(t):.1f} FPS)", flush=True)
