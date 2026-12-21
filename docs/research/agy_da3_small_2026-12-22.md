### 1. Calibration (`cam_enc`) & Bias Correction
- **Yes, pass true intrinsics + identity extrinsics for 1 view.** In [da3.py](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/da3/da3.py#L127-L130), `cam_enc(extrinsics, intrinsics, x.shape[-2:])` is called when `extrinsics is not None`.
- **Exact inputs** ([cam_enc.py](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/da3/cam_enc.py#L64-L79), [transform.py](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/da3/transform.py#L20-L38)):
  - `extrinsics`: **w2c** `(1, 1, 4, 4)` (`cam_enc` calls `affine_inverse(ext)` to get `c2w`), so `torch.eye(4)` is exact for 1 view.
  - `intrinsics`: `(1, 1, 3, 3)` in **resized network pixel units**: `fx_net = fx * W / 1536`, `fy_net = fy * H / 864`.
  - **Pitfall**: `extri_intri_to_pose_encoding` only uses `fx`, `fy`, `W`, `H` (`fov_h`, `fov_w`); **`cx` and `cy` are ignored** by `cam_enc`.
  - Because your camera and `(H, W)` are fixed, **precompute `cam_token` once** and freeze it as a constant.
- **If bias remains**: Since [ground_align.py](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/ground_align.py#L112-L120) (`fit_level`) already solves scale per frame, a fixed **per-row disparity/depth curve** or **constant focal/pitch offset** measured once on a bare level floor is the most robust fix.

---

### 2. Speed Without Quality Loss (ONNX + ORT on Pi 5)
- **Strip**: `cam_dec`, `gs_head`/`gs_adapter`, `conf` channel, and the entire **`ray` auxiliary branch** in [dualdpt.py](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/da3/dualdpt.py#L250-L310) (`refinenet*_aux`, `output_conv*_aux`, and `_add_pos_embed` UV grid on `last_aux`).
- **Fold / precompute**: `cam_token` (constant), `PositionGetter` + `RotaryPositionEmbedding2D` sin/cos tables ([rope.py](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/da3/rope.py#L50-L90)) for fixed `(H, W)`, and remove `(B, N)` view-dimension reshapes (`N=1`).
- **ORT fusions & quantisation**:
  - Export with `opset>=17`, `torch.onnx.export(..., do_constant_folding=True)`, and run `ORT_ENABLE_ALL` ([ORT ARM64/KleidiAI](https://huggingface.co/blog/kleidiai-onnxruntime)). `LayerNorm` and `GELU` fusions will apply; `Attention` fusion will **not** fuse blocks with `qk_norm` (`qknorm_start=4`) and 2D RoPE.
  - Quantise **MatMul-only dynamic int8** (`op_types_to_quantize=['MatMul']`), leaving `Conv`/`Resize` in FP32.
- **Expected Pi 5 latency (2 threads)**: **~660–730 ms** at 448×252 and **~470–520 ms** at 392×224 (slightly slower than DA-V2-S's 631 / 450 ms due to `qk_norm` + RoPE).

---

### 3. Input Size & Aspect
- **392×224** (`28×16` patches of 14, aspect `1.75` vs `16:9 = 1.78`): keeps 51/52 obstacle recall while cutting compute ~23% vs 448×252.

---

### 4. Craters (1/11 at 448, 0/11 at 392)
- Check **raw `1/depth` residuals** against the fitted plane on the 11 crater frames first. `fit_level` uses `row_lo=0.58` and `tol=0.08`, which can treat a wide shallow pit as ground or smooth it out; if raw residuals are flat, DA3-S itself lacks local contrast on shallow depressions at low resolution.

---

### 5. Two Checks Before Replacing DA-V2-S
1. **Level-floor pitch check**: Verify precomputed `cam_token` eliminates the `-18°` to `-22.6°` pitch error on a flat floor.
2. **Live-rover benchmark**: Measure end-to-end latency (with the +27% rover overhead) and crater/false-alarm rates on the 107-frame set at **392×224**.
