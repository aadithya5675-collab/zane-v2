"""Low rocks and craters from one aligned depth frame (camera plan 2026-12-22; design from GPT-6.3 + agy,
docs/research/*camera_hazards_2026-12-22*). Pure numpy + OpenCV, no ROS: tested on the laptop.

Input: Z = optical-axis depth (m) from bench/ground_align.py ('affine' mode at the known pitch), the BGR frame resized to
the same size. Output: hazard points in base_link (x ahead, y left; m), each tagged rock | crater, plus a status dict.

Steps (all thresholds in CFG, tuned run by run like the lidar was):
 1. Geometry: each pixel's ray, where it would meet flat ground (Zground, Xground) at camera height h, pitch p down.
 2. Row profile: the model's floor reads progressively short with distance (measured), so divide Z by the median
    Z/Zground of each row (over 9 sectors, smoothed). Gates reject frames where the ground itself looks wrong.
 3. Height above ground H = h - Z*down; local height = H minus the row-sector median (the ground beside it).
 4. Rocks: local height >= rock_h, components, followed down to their foot (= their distance); real if the face is steep
    (slope >= face_slope) or the depth leaps by top_jump just above the top (the camera sees past it; sand bumps don't).
 5. Craters: local height <= -crater_h, components, confirmed by a depth jump or a dark interior; placed as a no-go
    patch from the near rim -0.15 m to +0.55 m, width +-0.10 m (the bottom is often hidden).
"""
import json

import cv2
import numpy as np

CFG = {
    'seen_pitch': None,                                  # DA3: pitch its ground plane shows on level ground (None = the node's table)
    'h': 0.24, 'pitch_deg': 14.0, 'cam_x': 0.23,         # camera in base_link: x, height; pitch nose DOWN (+)
    'fx': 982.0, 'cx': 768.0, 'cy': 452.0, 'full_w': 1536, 'full_h': 864,
    # row profile + frame gates
    'prof_x': (0.35, 1.8), 'sectors': 9, 'strip_px': 16, 'side_strips': (2, 12), 'prof_smooth': 15, 'prof_lo_x': (0.6, 1.1, 1.8), 'prof_lo': (0.92, 0.84, 0.62), 'prof_hi': (1.10, 1.18, 1.35), 'side_max': 0.03, 'min_sectors': 5,
    'near_x': (0.35, 0.8), 'near_ratio_ok': (0.80, 1.20), 'near_mad_h': 0.02, 'near_plain': 0.25,   # GPT-6.3 review gates
    # rocks
    'rock_h': 0.045, 'rock_x': (0.30, 1.6), 'rock_area': 35, 'rock_wh': 5, 'rock_p90': 0.06,
    'nearest': 0.15, 'rock_p90_jump': 0.05, 'foot_h': 0.012, 'foot_rows': 30, 'face_dh': 0.04, 'face_slope': 0.5, 'face_cols': 4, 'face_share': 0.25,
    'jump_rows': 5, 'top_jump': 0.15, 'flat_h': 0.02,
    # craters
    'crater_h': 0.04, 'crater_x': (0.35, 1.3), 'crater_area': 45, 'crater_w_px': 12, 'crater_deep_px': 10,
    'crater_deep_h': 0.06, 'crater_w_m': (0.15, 0.85), 'jump_m': 0.12, 'jump_cols': 6,
    'dark_rel': 0.18, 'dark_abs': 0.055, 'dark_support': 0.2,
    'crater_near': 0.15, 'crater_far': 0.55, 'crater_side': 0.10, 'step': 0.05,
}


def load_cfg(path, base=CFG):
    """CFG with the values in a small JSON file on top ({"rock_h": 0.06}); field tuning without touching code."""
    cfg = dict(base)
    try:
        with open(path) as f:
            over = json.load(f)
    except FileNotFoundError:
        return cfg, {}
    unknown = set(over) - set(cfg)
    if unknown:
        raise ValueError(f'{path}: unknown {sorted(unknown)}')       # a typo must not look like 'no effect'
    cfg.update({k: tuple(v) if isinstance(v, list) else v for k, v in over.items()})
    return cfg, over


class Geometry:
    """Per-pixel ray maps for an HxW map of the full frame."""
    def __init__(self, H, W, cfg=CFG):
        sx, sy = W / cfg['full_w'], H / cfg['full_h']
        u = (np.arange(W) + 0.5) / sx
        v = (np.arange(H) + 0.5) / sy
        a = (u - cfg['cx']) / cfg['fx']
        b = (v - cfg['cy']) / cfg['fx']
        A, B = np.meshgrid(a, b)
        p = np.radians(cfg['pitch_deg'])
        self.a = A.astype(np.float32)
        self.forward = (np.cos(p) - B * np.sin(p)).astype(np.float32)
        self.down = (np.sin(p) + B * np.cos(p)).astype(np.float32)
        with np.errstate(divide='ignore'):
            zg = np.where(self.down > 1e-3, cfg['h'] / np.maximum(self.down, 1e-3), np.inf)
        self.Zg = zg.astype(np.float32)
        self.Xg = (zg * self.forward).astype(np.float32)          # ahead of the camera
        self.H, self.W = H, W


def row_profile(Z, g, cfg=CFG, trusted=False):
    """Median Z/Zground per row (median over sectors), smoothed; None rows filled by interpolation. Also gate stats."""
    H, W = Z.shape
    lo, hi = cfg['prof_x']
    e = int(W * 0.05)
    edges = np.linspace(e, W - e, cfg['sectors'] + 1).astype(int)
    ratio = Z / g.Zg
    rows = np.where((g.Xg[:, W // 2] >= lo) & (g.Xg[:, W // 2] <= hi))[0]
    prof = np.full(H, np.nan, np.float32)
    med = np.stack([np.median(ratio[rows, edges[k]:edges[k + 1]], axis=1) for k in range(cfg['sectors'])], axis=1)
    med[~(np.isfinite(med) & (med > 0))] = np.nan
    enough = np.isfinite(med).sum(axis=1) >= cfg['min_sectors']
    if enough.any():
        prof[rows[enough]] = np.nanmedian(med[enough], axis=1)
    ok_rows = np.isfinite(prof)
    if ok_rows.sum() < 10:
        return None, {'reason': 'no ground rows'}, None
    idx = np.arange(H)
    prof = np.interp(idx, idx[ok_rows], prof[ok_rows]).astype(np.float32)
    k = cfg['prof_smooth']
    prof = np.convolve(np.pad(prof, k // 2, mode='edge'), np.ones(k) / k, 'valid')[:H].astype(np.float32)
    # The correction may only bend as far as real floors do (>= 0.94 at 1.1 m, >= 0.74 at 1.8 m, less a margin). Lower means
    # something wide stands there: with the limit it comes out raised, i.e. as an obstacle, not as unreadable ground
    # (live 2026-12-22: a cabinet over half the view at 0.5 m made every frame invalid and would have frozen the rover).
    lo = np.interp(g.Xg[:, W // 2], cfg['prof_lo_x'], cfg['prof_lo'])
    wide = [r for r in rows[::-1] if prof[r] < lo[r]]
    wide_rows = prof < lo
    hi = np.interp(g.Xg[:, W // 2], cfg['prof_lo_x'], cfg['prof_hi'])        # higher = the ground falls away over most of the
    prof = np.clip(prof, lo, hi).astype(np.float32)                         # view: a wide hole, it must come out depressed
    used = prof[rows]
    nlo, nhi = cfg['near_x']
    near = rows[(g.Xg[rows, W // 2] >= nlo) & (g.Xg[rows, W // 2] <= nhi)]
    near_ratio = float(np.median(ratio[near][:, e:W - e])) if len(near) else float('nan')
    st = {'ratio_min': float(used.min()), 'ratio_max': float(used.max()), 'near_ratio': near_ratio,
          'wide_at': float(g.Xg[wide[0], W // 2]) if wide else None}
    if not trusted and not (cfg['near_ratio_ok'][0] <= near_ratio <= cfg['near_ratio_ok'][1]):
        st['reason'] = 'near ground scale wrong'
        return None, st, None
    return prof, st, wide_rows


def _side_ground(Hm, valid, cfg):
    """Ground height beside each pixel: per row, the median of the strips left and right of its own
    (16 px strips, 2-12 away: wider than a 45 cm crater at 1 m), so a hazard never sets its own reference (GPT-6.3: side strips, excluding the candidate)."""
    H, W = Hm.shape
    sw = cfg['strip_px']
    n = W // sw
    out = np.zeros_like(Hm)
    good = valid.all(axis=1)                                # rows that look at the ground everywhere; others stay 0
    med = np.median(Hm[good, :n * sw].reshape(-1, n, sw), axis=2)     # strip medians
    for k in range(n):
        lo, hi = cfg['side_strips']
        side = [j for j in list(range(k - hi, k - lo + 1)) + list(range(k + lo, k + hi + 1)) if 0 <= j < n]
        # beside a wide object the strips are the object: ground cannot be side_max above / below the plane
        out[good, k * sw:(k + 1) * sw] = np.clip(np.median(med[:, side], axis=1), -cfg['side_max'], cfg['side_max'])[:, None]
    out[:, n * sw:] = out[:, n * sw - 1:n * sw]
    return out


def level(Z, bgr, g, roll_deg, cfg=CFG):
    """Turn depth map and picture about the lens axis until the ground is level across the picture (roll_deg from the ground
    fit). Without it 2 deg of sideways tilt raises one side of the ground by 3 cm at 1 m and sinks the other: a false rock on
    the left and a false crater on the right (old-rover frames 2026-12-22). -> (Z, bgr, inside mask)"""
    M = cv2.getRotationMatrix2D((cfg['cx'] * g.W / cfg['full_w'], cfg['cy'] * g.H / cfg['full_h']), -roll_deg, 1.0)
    q = cv2.warpAffine(1.0 / np.maximum(Z, 1e-3), M, (g.W, g.H))
    inside = cv2.warpAffine(np.ones((g.H, g.W), np.float32), M, (g.W, g.H)) > 0.999
    Z = np.where(inside, 1.0 / np.maximum(q, 1e-3), np.minimum(g.Zg, 20.0)).astype(np.float32)
    return Z, cv2.warpAffine(bgr, M, (g.W, g.H), borderMode=cv2.BORDER_REPLICATE), inside


def detect(Z, bgr, g, cfg=CFG, roll_deg=0.0, trusted=False):
    """-> (points Nx2 base_link, kinds list, status dict, debug dict). status['ok'] False = do not trust this frame.
    roll_deg: sideways tilt from the ground fit (ground_align.fit()['roll']). trusted: the scale was checked against the camera's
    known one (fit with a prior), so whatever fills the near view is a hazard and not a bad frame."""
    inside = np.ones(Z.shape, bool)
    if abs(roll_deg) > 0.3:
        Z, bgr, inside = level(Z, bgr, g, roll_deg, cfg)
    prof, st, wide_rows = row_profile(Z, g, cfg, trusted)
    if prof is None:
        return np.zeros((0, 2)), [], dict(st, ok=False), {}
    Zc = Z / prof[:, None]
    X = Zc * g.forward
    Hm = cfg['h'] - Zc * g.down
    Hm = cv2.medianBlur(Hm.astype(np.float32), 3)
    valid = np.isfinite(Zc) & (g.down > 1e-3)
    Hm[~inside] = 0.0                                        # corners turned in from outside the picture: plain ground
    side = _side_ground(Hm, valid, cfg)
    valid &= inside
    side[wide_rows] = np.minimum(side[wide_rows], 0.0)       # the object spans these rows: nothing beside it is ground
    Hl = Hm - side
    W = Z.shape[1]
    # the near ground must be flat, apart from what stands on it or falls away (a hole right in front is a hazard to turn away
    # from, not a reason to throw the frame out and freeze)
    near = np.zeros(Z.shape, bool)
    near[(g.Xg[:, W // 2] >= cfg['near_x'][0]) & (g.Xg[:, W // 2] <= cfg['near_x'][1])] = True
    plain = near & inside & (Hl < cfg['rock_h']) & (Hl > -cfg['crater_h'])
    st['near_plain'] = float(plain.sum() / max((near & inside).sum(), 1))
    mad = float(np.median(np.abs(Hl[plain]))) if plain.any() else 1.0
    st['near_mad_h'] = mad
    if mad > cfg['near_mad_h'] and not (trusted and st['near_plain'] < 0.6) or (not trusted and st['near_plain'] < cfg['near_plain']):
        return np.zeros((0, 2)), [], dict(st, ok=False, reason='near ground not flat'), {}
    pts, kinds = [], []
    k3 = np.ones((3, 3), np.uint8)
    # ---- rocks
    pos = (Hl >= cfg['rock_h']) & (X >= cfg['rock_x'][0]) & (X <= cfg['rock_x'][1]) & valid
    pos = cv2.morphologyEx(cv2.morphologyEx(pos.astype(np.uint8), cv2.MORPH_OPEN, k3), cv2.MORPH_CLOSE,
                           np.ones((3, 5), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(pos, connectivity=8)
    rocks = 0
    for i in range(1, n):
        x0, y0, w, h, area = stats[i]
        if area < cfg['rock_area'] or w < cfg['rock_wh'] or h < cfg['rock_wh']:
            continue
        m = lab == i
        peak = float(np.percentile(Hl[m], 90))
        sub = m[y0:y0 + h, x0:x0 + w]
        us = np.where(sub.any(axis=0))[0]                       # its columns, all handled at once (a cabinet has 250)
        top = y0 + sub[:, us].argmax(axis=0)
        low = y0 + h - 1 - sub[::-1, us].argmax(axis=0)
        us = us + x0
        # down to where it stands on the ground: its real distance
        rows = np.minimum(low + np.arange(cfg['foot_rows'] + 1)[:, None], g.H - 1)
        down = Hl[rows, us] <= cfg['foot_h']
        foot = np.where(down.any(axis=0), rows[down.argmax(axis=0), np.arange(len(us))], rows[-1])
        r = np.arange(g.H)[:, None]
        hi = np.where((r >= top) & (r <= foot), Hl[:, us], -np.inf).argmax(axis=0)
        rise = Hl[hi, us] - Hl[foot, us]
        steep = int(np.sum((rise >= cfg['face_dh']) & (rise >= cfg['face_slope'] * (X[hi, us] - X[foot, us]))))
        up = np.maximum(top - cfg['jump_rows'], 0)              # the camera sees past its top: the depth leaps
        jump = int(np.sum((X[up, us] - X[top, us]) - (np.minimum(g.Xg[up, us], 9.0) - g.Xg[top, us]) >= cfg['top_jump']))
        cols = list(zip(us.tolist(), foot.tolist()))
        need = max(cfg['face_cols'], cfg['face_share'] * len(cols))
        if not ((peak >= cfg['rock_p90'] and steep >= need) or (peak >= cfg['rock_p90_jump'] and jump >= need)):
            continue
        rocks += 1
        x_depth = float(np.percentile(X[m], 15))
        if wide_rows[y0:y0 + h].mean() > 0.3:               # spans the view: the row correction pushed it away, use the raw
            x_depth = min(x_depth, float(np.percentile((Z * g.forward)[m], 15)))      # depth (reads short = safe side)
        for u, vb in cols:
            xc = max(min(float(g.Xg[vb, u]), x_depth), cfg['nearest'])       # never under the rover: it would be ignored there
            pts.append((xc + cfg['cam_x'], -g.a[vb, u] * xc / max(float(g.forward[vb, u]), 1e-3)))
            kinds.append('rock')
    # ---- craters
    neg = (Hl <= -cfg['crater_h']) & (g.Xg >= cfg['crater_x'][0]) & (g.Xg <= cfg['crater_x'][1]) & valid
    neg = cv2.morphologyEx(cv2.morphologyEx(neg.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 5), np.uint8)),
                           cv2.MORPH_OPEN, k3)
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32) / 255.0
    bg = cv2.GaussianBlur(gray, (0, 0), 18)
    dark = ((bg - gray) / (bg + 0.05) > cfg['dark_rel']) & ((bg - gray) > cfg['dark_abs'])
    E = Zc - g.Zg
    n, lab, stats, _ = cv2.connectedComponentsWithStats(neg, connectivity=8)
    craters = 0
    for i in range(1, n):
        x0, y0, w, h, area = stats[i]
        if area < cfg['crater_area'] or w < cfg['crater_w_px']:
            continue
        m = lab == i
        if (Hl[m] <= -cfg['crater_deep_h']).sum() < cfg['crater_deep_px']:
            continue
        cols = [u for u in range(x0, x0 + w) if m[:, u].any()]
        near_rows = {u: int(np.where(m[:, u])[0].max()) for u in cols}
        xr = np.array([g.Xg[near_rows[u], u] for u in cols])
        yr = np.array([-g.a[near_rows[u], u] * g.Xg[near_rows[u], u] / max(float(g.forward[near_rows[u], u]), 1e-3)
                       for u in cols])
        width = float(yr.max() - yr.min())
        if not (cfg['crater_w_m'][0] <= width <= cfg['crater_w_m'][1]):
            continue
        jumps = sum(1 for u in cols if near_rows[u] - 4 >= 0 and
                    E[near_rows[u] - 4, u] - E[min(near_rows[u] + 2, g.H - 1), u] >= cfg['jump_m'])
        dark_frac = float(dark[m].mean())
        if jumps < cfg['jump_cols'] and dark_frac < cfg['dark_support']:
            continue                                         # a negative residual alone: not trusted (furrows)
        craters += 1
        rim = float(np.min(xr))
        for xx in np.arange(rim - cfg['crater_near'], rim + cfg['crater_far'] + 1e-6, cfg['step']):
            for yy in np.arange(yr.min() - cfg['crater_side'], yr.max() + cfg['crater_side'] + 1e-6, cfg['step']):
                pts.append((xx + cfg['cam_x'], yy))
                kinds.append('crater')
    st.update(ok=True, rocks=rocks, craters=craters)
    return (np.asarray(pts, np.float64).reshape(-1, 2), kinds, st,
            {'bgr': bgr, 'inside': inside, 'Hl': Hl, 'pos': pos, 'neg': neg, 'dark': dark})


def remember(mem, prev, pts_odom, kinds, ahead, t, cell=0.05, tol=2, near=0.75):
    """Add one frame's points to the hazard memory {(i, j, kind): (t, confirmed, misses)}; returns this frame's cells (next prev).
    A cell counts only once the frame before saw the same kind within tol cells (yard 2026-12-22: 73 % of rock, 43 % of crater
    detections had been there one frame earlier), or at once when nearer than `near` m ahead of base_link."""
    seen = {}
    for (px, py), kind, x in zip(pts_odom, kinds, ahead):
        i, j = int(round(px / cell)), int(round(py / cell))
        seen.setdefault(kind, set()).add((i, j))
        ok = x < near or mem.get((i, j, kind), (0.0, False, 0))[1] or any(
            (i + a, j + b) in prev.get(kind, ()) for a in range(-tol, tol + 1) for b in range(-tol, tol + 1))
        mem[(i, j, kind)] = (t, ok, 0)
    return seen


def forget_flat(mem, Hl, g, pose, t, cfg=CFG, cell=0.05, misses=2, inside=None):
    """Drop remembered rocks where this frame (taken at `pose`, time t) looks straight at flat ground, after `misses` frames in
    a row (idea: Nav2's costmap clearing). Craters are kept: their floor is hidden, so 'flat' there proves nothing."""
    x0, y0, th = pose
    ct, sn = np.cos(th), np.sin(th)
    col = g.Xg[:, g.W // 2]
    for key, (t0, ok, n) in list(mem.items()):
        if key[2] != 'rock' or t0 >= t:
            continue
        dx, dy = key[0] * cell - x0, key[1] * cell - y0
        x, y = ct * dx + sn * dy - cfg['cam_x'], -sn * dx + ct * dy
        if not cfg['rock_x'][0] + 0.1 <= x <= cfg['rock_x'][1] - 0.2:
            continue                                        # not in the well-seen range now
        r = int(np.argmin(np.abs(col - x)))
        u = int(round((-y * float(g.forward[r, g.W // 2]) / x * cfg['fx'] + cfg['cx']) * g.W / cfg['full_w']))
        if not 8 <= u < g.W - 8 or (inside is not None and not inside[max(r - 10, 0):r + 3, u - 4:u + 5].all()):
            continue                                        # outside the picture (or a corner filled in by level()): not seen
        flat = Hl[max(r - 10, 0):r + 3, u - 4:u + 5].max() < cfg['flat_h']      # the spot and what would stand on it
        if flat and n + 1 >= misses:
            del mem[key]
        else:
            mem[key] = (t0, ok, n + 1 if flat else 0)


def overlay(bgr, dbg, st):
    """Debug picture: red = rock candidates, blue = depression candidates, yellow = dark, status text."""
    img = (dbg['bgr'] if dbg else bgr).copy()
    if st.get('blocked'):
        cv2.putText(img, 'BLOCKED: no ground in view', (4, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    if dbg:
        img[dbg['dark'].astype(bool)] = (0.5 * img[dbg['dark'].astype(bool)] + (0, 110, 110)).astype(np.uint8)
        img[dbg['neg'].astype(bool)] = (255, 80, 0)
        img[dbg['pos'].astype(bool)] = (0, 0, 255)
    txt = (f"ok rocks {st.get('rocks', 0)} craters {st.get('craters', 0)} near {st.get('near_ratio', 0):.2f} "
           f"mad {st.get('near_mad_h', 0) * 100:.1f}cm" + (f" wide {st['wide_at']:.1f}m" if st.get('wide_at') else '')) if st.get('ok') else f"INVALID: {st.get('reason')}"
    cv2.putText(img, txt, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 3)
    cv2.putText(img, txt, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
    return img
