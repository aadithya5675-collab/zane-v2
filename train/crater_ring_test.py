"""Does a depth network see REAL craters as hollows? Photos that are never trained on, unknown lens and height, so no camera pose is
used: a plane is fitted to 1/z on a ring round each labelled crater; inside, a hollow has a smaller 1/z than that plane. Same-size
control ellipses on bare ground of the same picture show how often plain sand would pass for a crater.
  luna   phone photos near the ground: rocks only, no crater (the 88 orbital and pothole pictures of that set are left out).
         IMG_474x-496x, LOCKED: looked at for the final number only, never to choose a network or a threshold
  choose the same set, IMG_430x-467x, holes dug in sand: to choose between networks
  egcg1  sandbox with moulded craters, many from above      rlxrd  Moon rover pictures, faint craters
None of these photos is in any training.
  python train/crater_ring_test.py --ckpt none train/out/craters/x.pt --set egcg1 [--sheet out.jpg]
  --low  cut so that the craters lie in the lower 40 % of the picture, and only those that do count: all a fine network looks at
         (export_da3.SIZES). For comparing it with the others; the picture has its 504x280 then, they get it smaller"""
import argparse
import glob
import os
import re
import zlib
import cv2
import numpy as np
from da3_batch import infer, load

DATASETS = {
    "luna": ("C:/Users/Aadithya/zane_ml/datasets/lunabotics-computer-vision-vjhkj", {0: "rock", 1: "crater"}),
    "choose": ("C:/Users/Aadithya/zane_ml/datasets/lunabotics-computer-vision-vjhkj", {0: "rock", 1: "crater"}),
    "egcg1": ("C:/Users/Aadithya/zane_ml/datasets/crater-detection-egcg1", {0: "crater"}),
    "rlxrd": ("C:/Users/Aadithya/zane_ml/datasets/craters-rlxrd", {0: "crater", 1: "rock"}),
}


def picture(w, h, top, mid):
    """Size of the pictures, first row that counts, row the craters are cut to: top and mid as shares of the height."""
    global W_OUT, H_OUT, TOP, MID, UU, VV
    W_OUT, H_OUT, TOP, MID = w, h, top * h, mid
    UU, VV = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))


picture(336, 182, 0, 0.5)


def session(path):
    m = re.match(r"IMG_(\d+)", os.path.basename(path))
    return int(m.group(1)) if m else -1


def parse_labels(lbl_path, w_img, h_img):
    boxes = []
    if not os.path.exists(lbl_path):
        return boxes
    with open(lbl_path, "r") as f:
        for line in f:
            p = line.strip().split()
            if len(p) < 5:
                continue
            cls = int(float(p[0]))
            vals = [float(x) for x in p[1:]]
            if len(vals) == 4:
                cx, cy, bw, bh = vals
            else:
                xs, ys = vals[0::2], vals[1::2]
                cx, cy = (min(xs) + max(xs)) * 0.5, (min(ys) + max(ys)) * 0.5
                bw, bh = max(xs) - min(xs), max(ys) - min(ys)
            boxes.append((cls, cx * w_img, cy * h_img, bw * w_img, bh * h_img))
    return boxes


def crop_and_transform(img, boxes):
    h, w = img.shape[:2]
    mcx = np.mean([b[1] for b in boxes])
    mcy = np.mean([b[2] for b in boxes])
    if w / h <= 16.0 / 9.0:
        cw, ch = w, min(h, int(round(w * 9.0 / 16.0)))
        x0, y0 = 0, int(np.clip(round(mcy - ch * MID), 0, h - ch))
    else:
        ch, cw = h, min(w, int(round(h * 16.0 / 9.0)))
        x0, y0 = int(np.clip(round(mcx - cw * 0.5), 0, w - cw)), 0
    crop = cv2.resize(img[y0 : y0 + ch, x0 : x0 + cw], (W_OUT, H_OUT), interpolation=cv2.INTER_AREA)
    sx, sy = W_OUT / cw, H_OUT / ch
    tboxes = [(c, (x - x0) * sx, (y - y0) * sy, bw * sx, bh * sy) for c, x, y, bw, bh in boxes]
    return crop, tboxes


def inside_frac(bx, by, bw, bh):
    x1, x2 = max(0.0, bx - bw * 0.5), min(float(W_OUT), bx + bw * 0.5)
    y1, y2 = max(float(TOP), by - bh * 0.5), min(float(H_OUT), by + bh * 0.5)
    return max(0.0, x2 - x1) * max(0.0, y2 - y1) / max(bw * bh, 1e-6)


def sample_controls(bx, by, bw, bh, all_boxes, rng):
    ctrls = []
    y_lo, y_hi = max(TOP + bh * 0.5, by - 0.15 * H_OUT), min(H_OUT - bh * 0.5, by + 0.15 * H_OUT)
    x_lo, x_hi = bw * 0.5, W_OUT - bw * 0.5
    if x_lo >= x_hi or y_lo >= y_hi:
        return ctrls
    for _ in range(120):
        if len(ctrls) == 3:
            break
        cx, cy = rng.uniform(x_lo, x_hi), rng.uniform(y_lo, y_hi)
        if any(abs(cx - ox) < (bw + ow * 1.3) * 0.5 and abs(cy - oy) < (bh + oh * 1.3) * 0.5 for _, ox, oy, ow, oh in all_boxes):
            continue
        ctrls.append((cx, cy, bw, bh))
    return ctrls


def eval_ellipse(q, bx, by, bw, bh, all_boxes, is_rock):
    d2 = ((UU - bx) / (bw * 0.5)) ** 2 + ((VV - by) / (bh * 0.5)) ** 2
    ring = (d2 >= 1.44) & (d2 <= 4.0) & (VV >= max(TOP, 0.12 * H_OUT))
    for _, ox, oy, ow, oh in all_boxes:
        if abs(ox - bx) < 1e-3 and abs(oy - by) < 1e-3:
            continue
        ring &= ~((np.abs(UU - ox) <= ow * 0.5) & (np.abs(VV - oy) <= oh * 0.5))
    if np.sum(ring) < 60:
        return None
    u_r, v_r, q_r = UU[ring], VV[ring], q[ring]
    mask = np.ones(len(u_r), dtype=bool)
    coef = None
    for rnd in range(3):
        if np.sum(mask) < 60:
            return None
        A = np.column_stack([u_r[mask], v_r[mask], np.ones(np.sum(mask), dtype=np.float32)])
        coef, _, _, _ = np.linalg.lstsq(A, q_r[mask], rcond=None)
        if rnd < 2:
            res = q_r - (coef[0] * u_r + coef[1] * v_r + coef[2])
            mad = np.median(np.abs(res[mask] - np.median(res[mask])))
            if mad < 1e-9:
                break
            mask = np.abs(res) <= 2.5 * mad
    inner = d2 <= 0.81
    if not np.any(inner):
        return None
    plane = coef[0] * UU[inner] + coef[1] * VV[inner] + coef[2]
    if np.any(plane <= 0):
        return None
    e = (q[inner] - plane) / plane
    s1 = float(np.percentile(e, 80 if is_rock else 20))
    s2 = float(np.mean(e))
    med = float(np.median(e))
    res_map = np.zeros((H_OUT, W_OUT), dtype=np.float32)
    full_p = coef[0] * UU + coef[1] * VV + coef[2]
    valid = full_p > 0
    res_map[valid] = (q[valid] - full_p[valid]) / full_p[valid]
    return (s1 if is_rock else -s1), (s2 if is_rock else -s2), med, res_map


def auc_score(pos, neg):
    if not pos or not neg:
        return float("nan")
    p, n = np.asarray(pos)[:, None], np.asarray(neg)[None, :]
    return float(np.mean((p > n) + 0.5 * (p == n)))


def tpr_at_fpr(pos, neg, fpr):
    if not pos or not neg:
        return float("nan")
    thr = np.percentile(neg, 100.0 * (1.0 - fpr))
    return float(np.mean(np.asarray(pos) >= thr))


def load_dataset(name, max_imgs):
    root, cls_map = DATASETS[name]
    items = []
    for split in ("train", "valid", "test"):
        for p in sorted(glob.glob(os.path.join(root, split, "images", "*"))):
            if name in ("luna", "choose") and not (4740 <= session(p) if name == "luna" else 4300 <= session(p) < 4740):
                continue
            if p.lower().endswith((".jpg", ".jpeg", ".png")):
                lbl = os.path.join(root, split, "labels", os.path.splitext(os.path.basename(p))[0] + ".txt")
                items.append((p, lbl))
    if max_imgs and len(items) > max_imgs:
        items = [items[i] for i in sorted(np.random.default_rng(0).permutation(len(items))[:max_imgs])]
    records = []
    for p, lbl in items:
        bgr = cv2.imread(p)
        if bgr is None:
            continue
        boxes = parse_labels(lbl, bgr.shape[1], bgr.shape[0])
        if not boxes:
            continue
        crop, tboxes = crop_and_transform(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), boxes)
        rng = np.random.default_rng(zlib.crc32(p.encode("utf-8")))
        targets = []
        for c, bx, by, bw, bh in tboxes:
            if c in cls_map and bw >= W_OUT / 14 and bh >= W_OUT / 42 and inside_frac(bx, by, bw, bh) >= 0.85:
                ctrls = sample_controls(bx, by, bw, bh, tboxes, rng)
                targets.append((cls_map[c], bx, by, bw, bh, ctrls))
        if targets:
            records.append((crop, tboxes, targets))
    return records


def save_sheet(examples, out_path):
    rows = []
    for rgb, z, rmap, bx, by, bw, bh in examples[:24]:
        vis = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        cv2.ellipse(vis, (int(bx), int(by)), (int(bw * 0.45), int(bh * 0.45)), 0, 0, 360, (0, 255, 0), 1)
        zn = cv2.normalize(z, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        zc = cv2.applyColorMap(zn, cv2.COLORMAP_INFERNO)
        rn = np.clip((rmap + 0.3) / 0.6 * 255.0, 0, 255).astype(np.uint8)
        rc = cv2.applyColorMap(rn, cv2.COLORMAP_JET)
        rows.append(np.hstack([vis, zc, rc]))
    if rows:
        cv2.imwrite(out_path, np.vstack(rows))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", nargs="+", default=["none"])
    ap.add_argument("--set", default="dev", choices=["dev", "luna", "choose", "egcg1", "rlxrd"])
    ap.add_argument("--max", type=int, default=400)
    ap.add_argument("--sheet", default=None)
    ap.add_argument("--low", action="store_true")
    args = ap.parse_args()
    if args.low:
        picture(504, 280, 0.6, 0.8)

    sets = ["egcg1", "rlxrd"] if args.set == "dev" else [args.set]
    data = {s: load_dataset(s, args.max) for s in sets}
    sheet_ex = []

    for ckpt in args.ckpt:
        model = load(None if ckpt.lower() == "none" else ckpt, half=True)
        for s in sets:
            recs = data[s]
            imgs = [r[0] for r in recs]
            zs = infer(model, imgs)
            stats = {c: {"ps1": [], "ps2": [], "pmed": [], "ns1": [], "ns2": [], "nmed": []} for c in ("crater", "rock")}
            for idx in np.random.default_rng(1).permutation(len(recs)):      # mixed, so that the sheet shows all kinds
                rgb, tboxes, targets = recs[idx]
                z = zs[idx]
                q = cv2.resize(1.0 / np.maximum(z, 1e-6), (W_OUT, H_OUT))
                for cls_name, bx, by, bw, bh, ctrls in targets:
                    is_rock = cls_name == "rock"
                    res = eval_ellipse(q, bx, by, bw, bh, tboxes, is_rock)
                    if res is None:
                        continue
                    c_res = [eval_ellipse(q, cx, cy, cw, ch, tboxes, is_rock) for cx, cy, cw, ch in ctrls]
                    c_res = [r for r in c_res if r is not None]
                    if not c_res:
                        continue
                    st = stats[cls_name]
                    st["ps1"].append(res[0]); st["ps2"].append(res[1]); st["pmed"].append(res[2])
                    for r in c_res:
                        st["ns1"].append(r[0]); st["ns2"].append(r[1]); st["nmed"].append(r[2])
                    if args.sheet and len(sheet_ex) < 24 and ckpt == args.ckpt[0]:
                        sheet_ex.append((rgb, 1.0 / q, res[3], bx, by, bw, bh))

            for cls_name, st in stats.items():
                if not st["ps1"]:
                    continue
                print(
                    f"ckpt={os.path.basename(ckpt)} set={s} cls={cls_name} "
                    f"n_pos={len(st['ps1'])} n_ctrl={len(st['ns1'])} "
                    f"AUC_s1={auc_score(st['ps1'], st['ns1']):.3f} AUC_s2={auc_score(st['ps2'], st['ns2']):.3f} "
                    f"TPR@1%={tpr_at_fpr(st['ps1'], st['ns1'], 0.01):.3f} TPR@5%={tpr_at_fpr(st['ps1'], st['ns1'], 0.05):.3f} "
                    f"med_pos={np.median(st['pmed']):+.4f} med_ctrl={np.median(st['nmed']):+.4f}"
                )
    if args.sheet and sheet_ex:
        save_sheet(sheet_ex, args.sheet)


if __name__ == "__main__":
    main()
