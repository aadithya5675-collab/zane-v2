"""Depth Anything 3 Small as it runs on the rover (export_da3.Lean: 336x182, lens baked in), but for batches and trainable.
  model = load()            the original network          load('train/out/craters/x.pt')   a fine-tuned one
                                                          load('...x_mm.onnx')   the very file the Pi runs (on the processor, one by one)
  z = infer(model, [rgb uint8 182x336x3, ...])            relative z-depth, float32 (N, 182, 336)
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ.setdefault('IMAGEIO_FFMPEG_EXE', 'ffmpeg')       # DA3's package looks for it and gives up when the laptop is busy; not used here
import export_da3 as ex  # noqa: E402  (sets the offline switches first)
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
                q, k = (torch.cat((t[:, :, :1] * self.gc + t[:, :, :1].index_select(-1, self.perm) * self.gs, t[:, :, 1:]), 2) for t in (q, k))
            else:
                q, k = (t * self.rc + t.index_select(-1, self.perm) * self.rs for t in (q, k))
        w = F.scaled_dot_product_attention(q, k, v, scale=a.scale)
        return a.proj(w.transpose(1, 2).reshape(B, n, -1))

    def forward(self, image):
        b, h, B = self.b, self.h, len(image)
        x = b.patch_embed.proj(image).flatten(2).transpose(1, 2) + self.pos
        x = torch.cat((self.cls0.expand(B, -1, -1), x), 1)
        feats, local = [], None
        for i, blk in enumerate(b.blocks):
            if i == b.alt_start:
                x = torch.cat((self.cam.expand(B, -1, -1), x[:, 1:]), 1)
            x = x + blk.ls1(self.attention(i, blk.norm1(x)))
            x = x + blk.ls2(blk.mlp(blk.norm2(x)))
            if not (i >= b.alt_start and i % 2 == 1):
                local = x
            if i in ex.OUT_LAYERS:
                feats.append(torch.cat((local, b.norm(x)), -1)[:, 1:])
        r = [h.resize_layers[i](h.projects[i](h.norm(f).transpose(1, 2).reshape(B, -1, self.ph, self.pw)) + getattr(self, f'uv{i}'))
             for i, f in enumerate(feats)]
        s = h.scratch
        l1, l2, l3, l4 = s.layer1_rn(r[0]), s.layer2_rn(r[1]), s.layer3_rn(r[2]), s.layer4_rn(r[3])
        o = s.refinenet4(l4, size=l3.shape[2:])
        o = s.refinenet3(o, l3, size=l2.shape[2:])
        o = s.refinenet2(o, l2, size=l1.shape[2:])
        o = s.output_conv1(s.refinenet1(o, l1))
        o = F.interpolate(o, self.out, mode='bilinear', align_corners=True) + self.uvo
        return self.depth(F.relu(s.output_conv2[0](o)))[:, 0].float().clamp(-12, 12).exp()


class Onnx:
    def __init__(self, path):
        import onnxruntime as ort
        o = ort.SessionOptions()
        o.intra_op_num_threads = 4
        self.s = ort.InferenceSession(path, o, providers=['CPUExecutionProvider'])
        self.dev = torch.device('cpu')

    def __call__(self, x):
        return torch.from_numpy(np.concatenate([self.s.run(None, {self.s.get_inputs()[0].name: v[None].numpy()})[0] for v in x]))


def load(ckpt=None, device='cuda', half=False):
    if str(ckpt).endswith('.onnx'):
        return Onnx(ckpt)
    m = LeanBatch(ex.load(), H, W, half)
    if ckpt and str(ckpt).lower() != 'none':
        sd = torch.load(ckpt, map_location='cpu', weights_only=True)
        miss = m.load_state_dict({k: v for k, v in sd.items() if k != 'uvo'}, strict=False)      # uvo: a fixed table of the output size
        assert all(k == 'uvo' for k in miss.missing_keys) and not miss.unexpected_keys, miss
    return m.eval().to(device)


def norm(rgb):
    """uint8 or float 0..255 (N, H, W, 3) on any device -> network input."""
    x = rgb.permute(0, 3, 1, 2).float() / 255
    return (x - x.new_tensor(MEAN)[:, None, None]) / x.new_tensor(STD)[:, None, None]


@torch.no_grad()
def infer(m, imgs, bs=32):
    dev = m.dev if isinstance(m, Onnx) else next(m.parameters()).device
    out = []
    for i in range(0, len(imgs), bs):
        x = norm(torch.as_tensor(np.stack(imgs[i:i + bs])).to(dev))
        with torch.autocast(dev.type, torch.bfloat16, enabled=dev.type == 'cuda'):
            z = m(x)
        if z.shape[1:] != (H, W):                   # half-size output: 1/z is enlarged, as on the rover
            z = 1 / F.interpolate(1 / z[:, None], (H, W), mode='bilinear', align_corners=False)[:, 0]
        out.append(z.cpu().numpy())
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
