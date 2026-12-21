"""Export DAv2 Metric-Outdoor-Small (un-tuned, the deployed recipe) for a W x H input, int8 dynamic (2026-12-22).
    python train/export_crop.py 448x196     -> train/out/depth_opt/dav2_mo_small_448x196_int8.onnx
Used for the sky-cropped inputs: the model sees only the bottom rows of the frame at the full 448x252 (or 392x224) scale."""
import os
import sys

os.environ.setdefault('HF_HUB_OFFLINE', '1')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import finetune as ft  # noqa: E402  (sets the HF cache)
import torch  # noqa: E402
from onnxruntime.quantization import QuantType, quantize_dynamic  # noqa: E402
from transformers import AutoModelForDepthEstimation  # noqa: E402


class Wrap(torch.nn.Module):
    def __init__(self, m):
        super().__init__()
        self.m = m

    def forward(self, pixel_values):
        return self.m(pixel_values=pixel_values).predicted_depth


W, H = map(int, sys.argv[1].split('x'))
assert W % 14 == 0 and H % 14 == 0
stem = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out', 'depth_opt', f'dav2_mo_small_{W}x{H}_')
torch.set_num_threads(3)
torch.onnx.export(Wrap(AutoModelForDepthEstimation.from_pretrained(ft.OUTDOOR).eval()), torch.zeros(1, 3, H, W), stem + 'fp32.onnx',
                  input_names=['pixel_values'], output_names=['predicted_depth'], opset_version=17, dynamo=False)
quantize_dynamic(stem + 'fp32.onnx', stem + 'int8.onnx', weight_type=QuantType.QUInt8)
print(sys.argv[1], round(os.path.getsize(stem + 'int8.onnx') / 1e6, 1), 'MB')
