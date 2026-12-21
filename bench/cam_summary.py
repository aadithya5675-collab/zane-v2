"""Per-run summary of the saved camera frames: usable share, reasons, frame period and age, sample detections.
    python3 bench/cam_summary.py [~/bags/run_X/camera]   (default: newest run)"""
import glob, json, os, sys, collections, numpy as np
d = sys.argv[1] if len(sys.argv) > 1 else sorted(glob.glob(os.path.expanduser('~/bags/run_*/camera')))[-1]
R = [json.load(open(f)) for f in sorted(glob.glob(d + '/*.json'))]
print(d, len(R), 'frames')
if R:
    t = np.array([r['t_cap'] for r in R]); a = np.array([r['age'] for r in R])
    print(f"period median {np.median(np.diff(t)):.2f} max {np.diff(t).max():.2f} s; age median {np.median(a):.2f} p95 {np.percentile(a,95):.2f} s")
    print(collections.Counter('ok' if r['status']['ok'] else r['status'].get('reason','?').split(' (')[0] for r in R))
    for r in R[::max(1, len(R)//8)]:
        s = r['status']; p = np.array(r['pts']).reshape(-1, 2)
        print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in s.items()}, 'fit', {k: (round(v, 2) if isinstance(v, float) else v) for k, v in r['fit'].items()}, 'nearest', p[:, 0].min().round(2) if len(p) else None)
