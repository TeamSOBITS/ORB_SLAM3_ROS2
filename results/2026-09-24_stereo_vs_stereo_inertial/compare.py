import csv, sys, math
import numpy as np
for name, path in [('stereo', sys.argv[1]), ('stereo-inertial', sys.argv[2])]:
    rows = list(csv.DictReader(open(path)))
    segs = {}
    for r in rows: segs.setdefault(int(r['segment']), []).append(r)
    main = max(segs, key=lambda s: len(segs[s]))
    R = segs[main]
    t = np.array([float(r['stamp']) for r in R])
    et = np.array([float(r['err_trans_m']) for r in R])
    er = np.array([float(r['err_rot_deg']) for r in R])
    gt = np.array([[float(r['gt_x']), float(r['gt_y']), float(r['gt_z'])] for r in R])
    plen = np.sum(np.linalg.norm(np.diff(gt, axis=0), axis=1))
    dt = np.diff(t); gaps = dt[dt > 0.5]
    dur = t[-1] - t[0]
    print(f"== {name}: segments {len(segs)} (sizes {[len(v) for v in segs.values()]}), main seg {main}")
    print(f"   duration {dur:.1f} s, poses {len(R)} ({len(R)/dur:.1f}/s), GT path length {plen:.2f} m, max disp {max(float(r['gt_dist_from_start_m']) for r in R):.2f} m")
    print(f"   trans err: RMSE {math.sqrt(np.mean(et**2))*1000:.1f} mm, mean {et.mean()*1000:.1f} mm, max {et.max()*1000:.1f} mm, final {et[-1]*1000:.1f} mm, drift {et.max()/plen*100:.2f} %% of path".replace('%%','%'))
    print(f"   rot err  : mean {er.mean():.2f} deg, max {er.max():.2f} deg, final {er[-1]:.2f} deg")
    print(f"   gaps >0.5 s: {len(gaps)}, total {gaps.sum():.1f} s, longest {gaps.max() if len(gaps) else 0:.1f} s")
