"""Depth Anything 3 Small as it runs on the rover (export_da3.Lean: 336x182, lens baked in), but for batches and trainable.
  model = load()            the original network          load('train/out/craters/x.pt')   a fine-tuned one
                                                          load('...x_mm.onnx')   the very file the Pi runs (on the processor, one by one)
  z = infer(model, [rgb uint8, ...])                      relative z-depth, float32 (N, 182, 336), pictures of another size are made smaller
Some networks look at the lower rows only (export_da3.SIZES), the others come back as far away. A network that takes a hint: infer(model, imgs, hint) with
those of zane_drive/parallax.py (int8), without them it goes by the picture alone, as on a rover that stands still.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ.setdefault('IMAGEIO_FFMPEG_EXE', 'ffmpeg')       # DA3's package looks for it and gives up when the laptop is busy; not used here
import export_da3 as ex  # noqa: E402  (sets the offline switches first)
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
import torch.nn.functional as F  # noqa: E402

W, H = 336, 182
MEAN, STD = (0.485, 0.456, 0.406), (0.229, 0.224, 0.225)


class LeanBatch(ex.Lean):
    def attention(self, i, x):
        a, (B, n, _) = self.b.blocks[i].attn, x.shape
        q, k, v = a.qkv(x).reshape(B, n, 3, a.num_heads, -1).permute(2, 0, 3, 1, 4).unbind(0)              # each (B, heads, n, 64)
        q, k = a.q_norm(q), a.k_norm(k)
        if i >= self.b.rope_start:
            if i >= self.b.alt_start and i % 2 == 1:
                q, k = self.back(q), self.back(k)
            else:
                q, k = (t * self.rc + t.index_select(-1, self.perm) * self.rs for t in (q, k))
        w = F.scaled_dot_product_attention(q, k, v, scale=a.scale)
        return a.proj(w.transpose(1, 2).reshape(B, n, -1))


class Onnx:
    def __init__(self, path):
        import onnxruntime as ort
        o = ort.SessionOptions()
        o.intra_op_num_threads = 4
        self.s = ort.InferenceSession(path, o, providers=['CPUExecutionProvider'])
        self.dev, self.hint = torch.device('cpu'), len(self.s.get_inputs()) == 2
        h, self.W = self.s.get_inputs()[0].shape[2:]
        self.top, self.H = (int(v) for v in self.s.get_modelmeta().custom_metadata_map.get('top', f'0/{h}').split('/'))

    def __call__(self, *x):
        names = [i.name for i in self.s.get_inputs()]
        return torch.from_numpy(np.concatenate([self.s.run(None, dict(zip(names, (v[None].numpy() for v in one))))[0] for one in zip(*x)]))


def load(ckpt=None, device='cuda', half=False, hint=False, size=None):
    """hint, size (one of export_da3.SIZES): to begin such a network with the weights of another one; else the checkpoint says what it is."""
    if str(ckpt).endswith('.onnx'):
        return Onnx(ckpt)
    sd = torch.load(ckpt, map_location='cpu', weights_only=True) if ckpt and str(ckpt).lower() != 'none' else {}
    size = size or ex.SIZES[sd['pos'].shape[1] if sd else 312]
    hint = hint or 'see.weight' in sd
    m = LeanBatch(ex.load(), size[1], size[0], half or hint, top=size[2], hint=hint)
    if sd:
        miss = m.load_state_dict({k: v for k, v in sd.items() if k not in ex.FIXED}, strict=False)
        assert set(miss.missing_keys) <= {*ex.FIXED, 'see.weight', 'near.weight'} and not miss.unexpected_keys, miss
    return m.eval().to(device)


def norm(rgb):
    """uint8 or float 0..255 (N, H, W, 3) on any device -> network input."""
    x = rgb.permute(0, 3, 1, 2).float() / 255
    return (x - x.new_tensor(MEAN)[:, None, None]) / x.new_tensor(STD)[:, None, None]


@torch.no_grad()
def infer(m, imgs, hint=None, bs=32):
    dev, two = (m.dev, m.hint) if isinstance(m, Onnx) else (next(m.parameters()).device, hasattr(m, 'see'))
    out, W, H, h = [], m.W, m.H, m.H - m.top
    for i in range(0, len(imgs), bs):
        part = np.stack([im if im.shape[:2] == (H, W) else cv2.resize(im, (W, H), interpolation=cv2.INTER_AREA) for im in imgs[i:i + bs]])[:, H - h:]
        x = [norm(torch.as_tensor(part).to(dev))]
        if two:
            x.append(x[0].new_zeros(len(part), ex.HINT, h // 2, W // 2) if hint is None else torch.as_tensor(np.stack(hint[i:i + bs])).to(dev).float() / 127)
        with torch.autocast(dev.type, torch.bfloat16, enabled=dev.type == 'cuda'):
            z = m(*x)
        if z.shape[1:] != (h, W):                   # half-size output: 1/z is enlarged, as on the rover
            z = 1 / F.interpolate(1 / z[:, None], (h, W), mode='bilinear', align_corners=False)[:, 0]
        out.append(F.pad(z, (0, 0, H - h, 0), value=1e6).cpu().numpy())
    return np.concatenate(out) if out else np.zeros((0, H, W), np.float32)


if __name__ == '__main__':                          # self-check: batch = one by one = the export's network
    torch.manual_seed(0)
    net = ex.load()
    one, many = ex.Lean(net, H, W).eval(), LeanBatch(net, H, W).eval()
    x = torch.randn(3, 3, H, W)
    with torch.no_grad():
        a, b = torch.cat([one(x[i:i + 1]) for i in range(3)]), many(x)
    d = float(((a - b) / a).abs().max())
    print(f'batched against exported network: largest relative difference {d:.1e}')
    assert d < 1e-3
    # the lower rows alone, with a hint: before any training the hint changes nothing
    W, H, top = ex.SIZES[288]
    one = LeanBatch(net, H, W, True, top=top, hint=True).eval()
    x = torch.randn(1, 3, H - top, W)
    with torch.no_grad():
        assert torch.equal(one(x), one(x, torch.randn(1, ex.HINT, *one.out)))
