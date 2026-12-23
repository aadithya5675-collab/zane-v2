"""Depth Anything 3 SMALL made lean for the rover: same weights, same result, no training (operator 2026-12-22: "optimizing and calibrating it").
    python train/export_da3.py 336x182 [half]     -> train/out/depth_opt/da3s_336x182.onnx (float) and da3s_336x182_mm.onnx (Pi)
    python train/export_da3.py 336x182 half train/out/craters/x.pt      a fine-tuned one (train/ft_craters.py), as ..._half_x_mm.onnx (marked 'tuned')

What changes against the package's network, for ONE picture from ONE fixed camera:
 - the camera token is computed once from the true lens (cam_enc: field of view, no pose) and baked in. Without it DA3 guesses a lens 1.1-1.9x too long
   and its ground tilts; with it 1.03-1.16x. It does not depend on the input size.
 - position embeddings, RoPE tables and the head's UV embeddings are constants; no view dimension; the ray branch, camera decoder and confidence are gone.
 - in the 'global' blocks every patch has the same RoPE position, so rotating the class token back is the same as rotating all patches.
Then onnxruntime's transformer fusions and MatMul-only dynamic int8 (convolutions stay float: faster on the A76 and nearer to the float result).
'half': the last convolution runs at half the output size."""
import os
import sys

os.environ.setdefault('HF_HUB_OFFLINE', '1')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import finetune as ft  # noqa: E402  (HF cache)
import torch  # noqa: E402
import torch.nn.functional as F  # noqa: E402

FX, FY, FULL_W, FULL_H = 982.0, 982.0, 1536, 864           # bench/collect.py CALIB


class Lean(torch.nn.Module):
    def __init__(self, net, H, W, half=False, fov=(FX / FULL_W, FY / FULL_H)):
        super().__init__()
        from depth_anything_3.model.utils.head_utils import create_uv_grid, position_grid_to_embed
        b = net.backbone.pretrained
        self.b, self.h, self.half = b, net.head, half
        self.ph, self.pw, n = H // 14, W // 14, (H // 14) * (W // 14)
        with torch.no_grad():
            pos = b.interpolate_pos_encoding(torch.zeros(1, n + 1, b.embed_dim), H, W)
            self.register_buffer('cls0', b.cls_token.reshape(1, 1, -1) + pos[:, :1])
            self.register_buffer('pos', pos[:, 1:].clone())
            K = torch.tensor([[fov[0] * W, 0, W / 2], [0, fov[1] * H, H / 2], [0, 0, 1]])
            self.register_buffer('cam', net.cam_enc(torch.eye(4)[None, None], K[None, None], (H, W)).reshape(1, 1, -1).clone())
            d = b.embed_dim // b.blocks[0].attn.num_heads       # 64: 32 for y, 32 for x, each as (cos half, sin half)
            inv = 1.0 / (b.rope.base_frequency ** (torch.arange(0, d // 2, 2).float() / (d // 2)))
            yy, xx = torch.meshgrid(torch.arange(self.ph), torch.arange(self.pw), indexing='ij')
            p = torch.cat((torch.zeros(1, 2), torch.stack((yy, xx), -1).reshape(-1, 2) + 1.0))
            ang = torch.cat([torch.cat([p[:, i:i + 1] * inv] * 2, -1) for i in (0, 1)], -1)                # (n + 1, 64)
            sign = torch.cat([torch.cat((-torch.ones(d // 4), torch.ones(d // 4)))] * 2)
            self.register_buffer('rc', ang.cos()), self.register_buffer('rs', ang.sin() * sign)
            one = torch.cat([torch.cat([inv] * 2)] * 2)[None]                                               # position (1, 1)
            self.register_buffer('gc', one.cos()), self.register_buffer('gs', -one.sin() * sign)          # turned the other way
            q = d // 4
            self.register_buffer('perm', torch.cat([torch.arange(q, 2 * q), torch.arange(q), torch.arange(3 * q, 4 * q), torch.arange(2 * q, 3 * q)]))

            def uv(w, h, c):
                return (position_grid_to_embed(create_uv_grid(w, h, aspect_ratio=W / H), c) * 0.1).permute(2, 0, 1)[None].float().clone()
            oc = [m.out_channels for m in self.h.projects]
            for i, c in enumerate(oc):
                self.register_buffer(f'uv{i}', uv(self.pw, self.ph, c))
            self.out = (H // 2, W // 2) if half else (H, W)
            self.register_buffer('uvo', uv(self.out[1], self.out[0], self.h.scratch.output_conv1.out_channels))
            last = self.h.scratch.output_conv2[2]               # 32 -> (depth, confidence): keep the depth
            self.depth = torch.nn.Conv2d(last.in_channels, 1, 1)
            self.depth.weight.copy_(last.weight[:1]), self.depth.bias.copy_(last.bias[:1])

    def attention(self, i, x):
        a, n = self.b.blocks[i].attn, x.shape[1]
        q, k, v = a.qkv(x).reshape(n, 3, a.num_heads, -1).permute(1, 2, 0, 3).unbind(0)                    # each (heads, n, 64)
        q, k = a.q_norm(q), a.k_norm(k)
        if i >= self.b.rope_start:
            if i >= self.b.alt_start and i % 2 == 1:                                                        # 'global': only the class token
                q, k = (torch.cat((t[:, :1] * self.gc + t[:, :1].index_select(-1, self.perm) * self.gs, t[:, 1:]), 1) for t in (q, k))
            else:
                q, k = (t * self.rc + t.index_select(-1, self.perm) * self.rs for t in (q, k))
        w = torch.softmax(torch.matmul(q, k.transpose(-2, -1)) * a.scale, -1)
        return a.proj(torch.matmul(w, v).transpose(0, 1).reshape(1, n, -1))

    def forward(self, image):
        b, h = self.b, self.h
        x = b.patch_embed.proj(image).flatten(2).transpose(1, 2) + self.pos
        x = torch.cat((self.cls0, x), 1)
        feats, local = [], None
        for i, blk in enumerate(b.blocks):
            if i == b.alt_start:
                x = torch.cat((self.cam, x[:, 1:]), 1)
            x = x + blk.ls1(self.attention(i, blk.norm1(x)))
            x = x + blk.ls2(blk.mlp(blk.norm2(x)))
            if not (i >= b.alt_start and i % 2 == 1):
                local = x
            if i in OUT_LAYERS:
                feats.append(torch.cat((local, b.norm(x)), -1)[:, 1:])
        r = []
        for i, f in enumerate(feats):
            f = h.projects[i](h.norm(f).transpose(1, 2).reshape(1, -1, self.ph, self.pw)) + getattr(self, f'uv{i}')
            r.append(h.resize_layers[i](f))
        s = h.scratch
        l1, l2, l3, l4 = s.layer1_rn(r[0]), s.layer2_rn(r[1]), s.layer3_rn(r[2]), s.layer4_rn(r[3])
        o = s.refinenet4(l4, size=l3.shape[2:])
        o = s.refinenet3(o, l3, size=l2.shape[2:])
        o = s.refinenet2(o, l2, size=l1.shape[2:])
        o = s.output_conv1(s.refinenet1(o, l1))
        o = F.interpolate(o, self.out, mode='bilinear', align_corners=True) + self.uvo
        return torch.exp(self.depth(F.relu(s.output_conv2[0](o))))[:, 0]


OUT_LAYERS = (5, 7, 9, 11)


def load():
    from depth_anything_3.api import DepthAnything3
    return DepthAnything3.from_pretrained('depth-anything/DA3-SMALL').model.eval().float()


def main(size, half, ckpt=None):
    import onnx
    from onnxruntime.quantization import QuantType, quantize_dynamic
    from onnxruntime.transformers import optimizer
    W, H = map(int, size.split('x'))
    torch.set_num_threads(3)
    net = load()
    m = Lean(net, H, W, half).eval()
    x = torch.randn(1, 3, H, W)
    with torch.no_grad():
        K = torch.tensor([[FX / FULL_W * W, 0, W / 2], [0, FY / FULL_H * H, H / 2], [0, 0, 1]])[None, None]
        ref = net(x[None], extrinsics=torch.eye(4)[None, None], intrinsics=K)['depth'].squeeze()
        out = m(x)[0]
    if ckpt:
        m.load_state_dict({k: v for k, v in torch.load(ckpt, map_location='cpu', weights_only=True).items() if k != 'uvo'} | {'uvo': m.uvo})
    elif not half:
        print(f'{size}: lean against the original network: largest relative difference {float(((out - ref) / ref).abs().max()):.1e}')
    stem = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out', 'depth_opt', f'da3s_{size}' + ('_half' if half else '')
                        + ('_' + os.path.splitext(os.path.basename(ckpt))[0] if ckpt else ''))
    torch.onnx.export(m, x, stem + '_raw.onnx', input_names=['pixel_values'], output_names=['predicted_depth'], opset_version=17, dynamo=False)
    o = optimizer.optimize_model(stem + '_raw.onnx', model_type='vit', num_heads=6, hidden_size=384, opt_level=0)
    o.save_model_to_file(stem + '.onnx')
    os.remove(stem + '_raw.onnx')
    quantize_dynamic(stem + '.onnx', stem + '_mm.onnx', weight_type=QuantType.QUInt8, op_types_to_quantize=['MatMul'],
                     extra_options={'DefaultTensorType': onnx.TensorProto.FLOAT, 'MatMulConstBOnly': True})
    if ckpt:                                                    # camera_hazards maps craters only with such a file
        net = onnx.load(stem + '_mm.onnx')
        net.metadata_props.add(key='tuned', value=os.path.basename(ckpt))
        onnx.save(net, stem + '_mm.onnx')
    import collections
    print(stem.split(os.sep)[-1], dict(collections.Counter(n.op_type for n in onnx.load(stem + '.onnx').graph.node).most_common(14)))


if __name__ == '__main__':
    main(sys.argv[1], 'half' in sys.argv[2:], next((a for a in sys.argv[2:] if a.endswith('.pt')), None))
